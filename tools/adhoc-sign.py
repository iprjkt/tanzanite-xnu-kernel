#!/usr/bin/env python3
"""Minimal ad-hoc Mach-O code signer with XML + DER entitlements (ldid -S<ent> FILE compatible).

Used on Linux hosts where neither macOS codesign nor ldid is installed, so our
helper tools (e.g. import-photo) carry valid Apple CoreEntitlements DER + XML
entitlements accepted by iOS 16 XNU and TCC.
"""
import hashlib
import os
import plistlib
import struct
import sys

MH_MAGIC_64 = 0xFEEDFACF
LC_SEGMENT_64 = 0x19
LC_CODE_SIGNATURE = 0x1D

CS_MAGIC_EMBEDDED_SIGNATURE = 0xFADE0CC0
CS_MAGIC_CODEDIRECTORY = 0xFADE0C02
CS_MAGIC_REQUIREMENTS = 0xFADE0C01
CS_MAGIC_EMBEDDED_ENTITLEMENTS = 0xFADE7171
CS_MAGIC_EMBEDDED_DER_ENTITLEMENTS = 0xFADE7172

CSSLOT_CODEDIRECTORY = 0
CSSLOT_REQUIREMENTS = 2
CSSLOT_ENTITLEMENTS = 5
CSSLOT_DER_ENTITLEMENTS = 7

CS_ADHOC = 0x00000002
CS_EXECSEG_MAIN_BINARY = 0x1


def der_len(n: int) -> bytes:
    if n < 0x80:
        return bytes([n])
    b = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(b)]) + b


def der_tlv(tag: int, body: bytes) -> bytes:
    return bytes([tag]) + der_len(len(body)) + body


def der_encode_val(v) -> bytes:
    if isinstance(v, bool):
        return der_tlv(0x01, b"\xff" if v else b"\x00")
    if isinstance(v, int):
        if v == 0:
            return der_tlv(0x02, b"\x00")
        nbytes = (v.bit_length() + 8) // 8
        return der_tlv(0x02, v.to_bytes(nbytes, "big", signed=True))
    if isinstance(v, str):
        return der_tlv(0x0C, v.encode("utf-8"))
    if isinstance(v, list):
        return der_tlv(0x30, b"".join(der_encode_val(x) for x in v))
    if isinstance(v, dict):
        items = []
        for k in sorted(v.keys()):
            items.append(der_tlv(0x30, der_tlv(0x0C, k.encode("utf-8")) + der_encode_val(v[k])))
        return der_tlv(0xB0, b"".join(items))
    raise TypeError(f"unsupported entitlement type: {type(v)}")


def der_encode_entitlements(plist_bytes: bytes) -> bytes:
    obj = plistlib.loads(plist_bytes)
    if not isinstance(obj, dict):
        raise ValueError("entitlements plist must be a dictionary")
    return der_tlv(0x70, der_tlv(0x02, b"\x01") + der_encode_val(obj))


def align_up(val: int, align: int) -> int:
    return (val + align - 1) & ~(align - 1)


def sign_macho(path: str, ent_path: str | None) -> None:
    raw = bytearray(open(path, "rb").read())
    if len(raw) < 32:
        raise ValueError("file too small")
    magic, cputype, cpusubtype, filetype, ncmds, sizeofcmds, flags, _res = struct.unpack_from("<IIIIIIII", raw, 0)
    if magic != MH_MAGIC_64:
        raise ValueError(f"not 64-bit Mach-O: {hex(magic)}")

    off = 32
    linkedit_off = None
    text_seg = None
    cs_cmd_off = None
    min_sect_off = len(raw)

    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from("<II", raw, off)
        if cmd == LC_SEGMENT_64:
            segname = raw[off + 8 : off + 24].split(b"\x00", 1)[0].decode("ascii", "ignore")
            vmaddr, vmsize, fileoff, filesize, maxprot, initprot, nsects, segflags = struct.unpack_from(
                "<QQQQIIII", raw, off + 24
            )
            if segname == "__LINKEDIT":
                linkedit_off = off
            elif segname == "__TEXT":
                text_seg = (fileoff, filesize)
            for s in range(nsects):
                soff = off + 72 + s * 80
                sect_off = struct.unpack_from("<I", raw, soff + 48)[0]
                if sect_off and sect_off < min_sect_off:
                    min_sect_off = sect_off
        elif cmd == LC_CODE_SIGNATURE:
            cs_cmd_off = off
        off += cmdsize

    if linkedit_off is None:
        raise ValueError("no __LINKEDIT segment")

    if cs_cmd_off is not None:
        old_cs_off, _old_cs_sz = struct.unpack_from("<II", raw, cs_cmd_off + 8)
        code_limit = old_cs_off
        del raw[code_limit:]
    else:
        if 32 + sizeofcmds + 16 > min_sect_off:
            raise ValueError("not enough Mach-O header padding for LC_CODE_SIGNATURE")
        cs_cmd_off = 32 + sizeofcmds
        ncmds += 1
        sizeofcmds += 16
        struct.pack_into("<II", raw, 16, ncmds, sizeofcmds)
        code_limit = align_up(len(raw), 16)
        raw.extend(b"\x00" * (code_limit - len(raw)))

    # Build optional entitlement blobs
    ent_xml_blob = None
    ent_der_blob = None
    if ent_path:
        xml_bytes = open(ent_path, "rb").read()
        ent_xml_blob = struct.pack(">II", CS_MAGIC_EMBEDDED_ENTITLEMENTS, 8 + len(xml_bytes)) + xml_bytes
        der_bytes = der_encode_entitlements(xml_bytes)
        ent_der_blob = struct.pack(">II", CS_MAGIC_EMBEDDED_DER_ENTITLEMENTS, 8 + len(der_bytes)) + der_bytes

    req_blob = struct.pack(">III", CS_MAGIC_REQUIREMENTS, 12, 0)

    ident = os.path.basename(path).encode("utf-8") + b"\x00"
    page_shift = 12
    page_size = 1 << page_shift
    n_code_slots = (code_limit + page_size - 1) // page_size
    n_special_slots = 7 if ent_der_blob is not None else 2
    hash_size = 32

    cd_hdr_size = 88  # CodeDirectory v0x20400 (with execSegBase/Limit/Flags)
    ident_off = cd_hdr_size
    special_off = ident_off + len(ident)
    hash_off = special_off + n_special_slots * hash_size
    cd_size = hash_off + n_code_slots * hash_size

    blobs = [(CSSLOT_CODEDIRECTORY, cd_size), (CSSLOT_REQUIREMENTS, len(req_blob))]
    if ent_xml_blob is not None:
        blobs.append((CSSLOT_ENTITLEMENTS, len(ent_xml_blob)))
    if ent_der_blob is not None:
        blobs.append((CSSLOT_DER_ENTITLEMENTS, len(ent_der_blob)))

    sb_hdr_size = 12 + 8 * len(blobs)
    total_cs_size = sb_hdr_size + sum(sz for _, sz in blobs)

    # Patch LC_CODE_SIGNATURE and __LINKEDIT before hashing pages!
    struct.pack_into("<IIII", raw, cs_cmd_off, LC_CODE_SIGNATURE, 16, code_limit, total_cs_size)
    le_vmaddr, le_vmsize, le_fileoff, le_filesize = struct.unpack_from("<QQQQ", raw, linkedit_off + 24)
    new_le_filesize = (code_limit + total_cs_size) - le_fileoff
    new_le_vmsize = align_up(new_le_filesize, 0x4000)
    struct.pack_into("<QQ", raw, linkedit_off + 32, new_le_vmsize, le_fileoff)
    struct.pack_into("<Q", raw, linkedit_off + 48, new_le_filesize)

    # Compute special slot hashes (-n_special_slots .. -1)
    special_map = {
        2: hashlib.sha256(req_blob).digest(),
    }
    if ent_xml_blob is not None:
        special_map[5] = hashlib.sha256(ent_xml_blob).digest()
    if ent_der_blob is not None:
        special_map[7] = hashlib.sha256(ent_der_blob).digest()

    special_hashes = bytearray()
    for slot_idx in range(n_special_slots, 0, -1):
        special_hashes.extend(special_map.get(slot_idx, b"\x00" * hash_size))

    code_hashes = bytearray()
    for p in range(n_code_slots):
        start = p * page_size
        end = min(start + page_size, code_limit)
        code_hashes.extend(hashlib.sha256(raw[start:end]).digest())

    exec_base = text_seg[0] if text_seg else 0
    exec_limit = text_seg[1] if text_seg else 0
    exec_flags = CS_EXECSEG_MAIN_BINARY if filetype == 2 else 0

    cd = struct.pack(
        ">IIIIIIIII4BIIIIQQQQ",
        CS_MAGIC_CODEDIRECTORY,
        cd_size,
        0x20400,
        CS_ADHOC,
        hash_off,
        ident_off,
        n_special_slots,
        n_code_slots,
        code_limit,
        hash_size,
        2,  # CS_HASHTYPE_SHA256
        0,  # platform
        page_shift,
        0,  # spare2
        0,  # scatterOffset
        0,  # teamOffset
        0,  # spare3
        0,  # codeLimit64
        exec_base,
        exec_limit,
        exec_flags,
    )
    assert len(cd) == cd_hdr_size
    cd_blob = cd + ident + bytes(special_hashes) + bytes(code_hashes)
    assert len(cd_blob) == cd_size

    sb = bytearray(struct.pack(">III", CS_MAGIC_EMBEDDED_SIGNATURE, total_cs_size, len(blobs)))
    cur = sb_hdr_size
    payloads = [cd_blob, req_blob]
    if ent_xml_blob is not None:
        payloads.append(ent_xml_blob)
    if ent_der_blob is not None:
        payloads.append(ent_der_blob)
    for (slot_type, _sz), blob in zip(blobs, payloads):
        sb.extend(struct.pack(">II", slot_type, cur))
        cur += len(blob)
    for blob in payloads:
        sb.extend(blob)
    assert len(sb) == total_cs_size

    raw.extend(sb)
    with open(path, "wb") as f:
        f.write(raw)


def main() -> int:
    ent_path = None
    target = None
    for arg in sys.argv[1:]:
        if arg.startswith("-S"):
            ent_path = arg[2:] or None
        else:
            target = arg
    if not target:
        print("usage: adhoc-sign.py [-S<entitlements.plist>] <mach-o>", file=sys.stderr)
        return 2
    sign_macho(target, ent_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
