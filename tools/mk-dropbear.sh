#!/bin/bash
# Cross-compile Dropbear SSH (multi-call: dropbear, dbclient, dropbearkey, scp),
# dash (/hakios/bin/sh), and toybox (Darwin/POSIX coreutils) for iOS 16.5 arm64
# into userland/obj/ so userland/build.sh can pack them into root.apfs.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck source=../kernel/env.sh
source "$ROOT/kernel/env.sh"

TC="$THEOS/toolchain/linux/iphone/bin"
SDK="$THEOS/sdks/iPhoneOS16.5.sdk"
SRC="$ROOT/build/src"
OBJ="$ROOT/userland/obj"

DROPBEAR_VER="2025.88"
DASH_VER="0.5.12"
TOYBOX_VER="0.8.11"

mkdir -p "$SRC" "$OBJ"

# 1. Dropbear multi-call binary (bundled libtomcrypt + libtommath -> only libSystem.B.dylib)
if [ ! -d "$SRC/dropbear-$DROPBEAR_VER" ]; then
	curl -fsSL -o "$SRC/dropbear.tar.bz2" \
		"https://matt.ucc.asn.au/dropbear/releases/dropbear-$DROPBEAR_VER.tar.bz2"
	tar -xjf "$SRC/dropbear.tar.bz2" -C "$SRC"
fi

DB="$SRC/dropbear-$DROPBEAR_VER"
cat > "$DB/localoptions.h" <<'EOF'
#ifndef DROPBEAR_LOCALOPTIONS_H
#define DROPBEAR_LOCALOPTIONS_H

#define DEFAULT_PATH "/hakios/bin:/usr/bin:/bin:/usr/sbin:/sbin"
#define DEFAULT_ROOT_PATH "/hakios/bin:/usr/sbin:/usr/bin:/sbin:/bin"
#define DROPBEAR_PATH_SSH_PROGRAM "/hakios/bin/dbclient"
#define DROPBEAR_DEFPORT "22"

#define DSS_PRIV_FILENAME "/private/var/root/.ssh/dropbear_dss_host_key"
#define RSA_PRIV_FILENAME "/private/var/root/.ssh/dropbear_rsa_host_key"
#define ECDSA_PRIV_FILENAME "/private/var/root/.ssh/dropbear_ecdsa_host_key"
#define ED25519_PRIV_FILENAME "/private/var/root/.ssh/dropbear_ed25519_host_key"

#define DROPBEAR_SVR_PASSWORD_AUTH 1
#define DROPBEAR_SVR_PUBKEY_AUTH 1
#define DROPBEAR_ED25519 1
#define DROPBEAR_ECDSA 1
#define DROPBEAR_RSA 1
#define DROPBEAR_DH_GROUP14_SHA256 1
#define DROPBEAR_CURVE25519 1

#endif /* DROPBEAR_LOCALOPTIONS_H */
EOF

python3 - "$DB" <<'PY'
import pathlib, sys
db = pathlib.Path(sys.argv[1])

p = db / "src/common-session.c"
t = p.read_text()
if '"/hakios/bin/sh"' not in t:
    old = """\tpw = getpwnam(username);
\tif (!pw) {
\t\treturn;
\t}
\tses.authstate.pw_uid = pw->pw_uid;
\tses.authstate.pw_gid = pw->pw_gid;
\tses.authstate.pw_name = m_strdup(pw->pw_name);
\tses.authstate.pw_dir = m_strdup(pw->pw_dir);
\tses.authstate.pw_shell = m_strdup(pw->pw_shell);"""
    new = """\tpw = getpwnam(username);
\tif (!pw) {
\t\tif (strcmp(username, "root") == 0) {
\t\t\tses.authstate.pw_uid = 0;
\t\t\tses.authstate.pw_gid = 0;
\t\t\tses.authstate.pw_name = m_strdup("root");
\t\t\tses.authstate.pw_dir = m_strdup("/private/var/root");
\t\t\tses.authstate.pw_shell = m_strdup("/hakios/bin/sh");
\t\t\tses.authstate.pw_passwd = m_strdup("/smx7MYTQIi2M");
\t\t}
\t\treturn;
\t}
\tses.authstate.pw_uid = pw->pw_uid;
\tses.authstate.pw_gid = pw->pw_gid;
\tses.authstate.pw_name = m_strdup(pw->pw_name);
\tses.authstate.pw_dir = m_strdup(pw->pw_dir);
\tif (pw->pw_shell && pw->pw_shell[0] != '\\0' && access(pw->pw_shell, X_OK) == 0) {
\t\tses.authstate.pw_shell = m_strdup(pw->pw_shell);
\t} else {
\t\tses.authstate.pw_shell = m_strdup("/hakios/bin/sh");
\t}"""
    assert old in t, "common-session.c patch target not found"
    p.write_text(t.replace(old, new, 1))

p = db / "src/svr-auth.c"
t = p.read_text()
if '"/hakios/bin/sh"' not in t:
    old = """\tif (usershell[0] == '\\0') {
\t\t/* empty shell in /etc/passwd means /bin/sh according to passwd(5) */
\t\tusershell = "/bin/sh";
\t}"""
    new = old + """
\tif (strcmp(usershell, "/hakios/bin/sh") == 0) {
\t\tgoto goodshell;
\t}"""
    assert old in t, "svr-auth.c patch target not found"
    p.write_text(t.replace(old, new, 1))

p = db / "src/svr-chansession.c"
t = p.read_text()
if "fallback_pw" not in t:
    old = """\tpw = getpwnam(ses.authstate.pw_name);
\tif (!pw)
\t\tdropbear_exit("getpwnam failed after succeeding previously");
\tpty_setowner(pw, chansess->tty);"""
    new = """\tpw = getpwnam(ses.authstate.pw_name);
\tif (pw) {
\t\tpty_setowner(pw, chansess->tty);
\t} else {
\t\tstruct passwd fallback_pw;
\t\tmemset(&fallback_pw, 0, sizeof(fallback_pw));
\t\tfallback_pw.pw_uid = ses.authstate.pw_uid;
\t\tfallback_pw.pw_gid = ses.authstate.pw_gid;
\t\tpty_setowner(&fallback_pw, chansess->tty);
\t}"""
    assert old in t, "svr-chansession.c patch target not found"
    p.write_text(t.replace(old, new, 1))
PY

(
	cd "$DB"
	[ -f Makefile ] || ./configure \
		--host=aarch64-apple-darwin \
		--disable-utmp --disable-utmpx --disable-wtmp --disable-wtmpx --disable-lastlog \
		--disable-zlib --disable-pam --disable-loginfunc --enable-bundled-libtom \
		CC="xnu-clang -arch arm64 -isysroot $SDK" \
		AR=llvm-ar RANLIB=llvm-ranlib STRIP="$TC/strip" \
		CFLAGS="-Os -Wno-deprecated-declarations" \
		LDFLAGS="-Wl,-dead_strip"
	make -j"$(nproc)" AR=llvm-ar RANLIB=llvm-ranlib PROGRAMS="dropbear dbclient dropbearkey scp" MULTI=1
	"$TC/strip" -x dropbearmulti
	install -m 0755 dropbearmulti "$OBJ/dropbearmulti"
)

# 2. dash POSIX shell (/hakios/bin/sh)
if [ ! -d "$SRC/dash-$DASH_VER" ]; then
	curl -fsSL -o "$SRC/dash.tar.gz" \
		"https://git.kernel.org/pub/scm/utils/dash/dash.git/snapshot/dash-$DASH_VER.tar.gz"
	tar -xzf "$SRC/dash.tar.gz" -C "$SRC"
fi

(
	cd "$SRC/dash-$DASH_VER"
	[ -f configure ] || ./autogen.sh
	[ -f Makefile ] || ./configure \
		--host=aarch64-apple-darwin \
		CC="xnu-clang -arch arm64 -isysroot $SDK" \
		CC_FOR_BUILD="cc" \
		CFLAGS="-std=gnu89 -Os -Wno-deprecated-declarations -Wno-implicit-function-declaration" \
		LDFLAGS="-Wl,-dead_strip"
	make -j"$(nproc)" CFLAGS="-std=gnu89 -Os -Wno-deprecated-declarations -Wno-implicit-function-declaration"
	"$TC/strip" -x src/dash
	install -m 0755 src/dash "$OBJ/dash"
)

# 3. toybox Darwin/POSIX utilities (/hakios/bin/toybox)
if [ ! -d "$SRC/toybox-$TOYBOX_VER" ]; then
	curl -fsSL -o "$SRC/toybox.tar.gz" \
		"https://landley.net/toybox/downloads/toybox-$TOYBOX_VER.tar.gz"
	tar -xzf "$SRC/toybox.tar.gz" -C "$SRC"
fi

TB="$SRC/toybox-$TOYBOX_VER"
python3 - "$TB/lib/portability.c" <<'PY'
import pathlib, sys
p = pathlib.Path(sys.argv[1])
t = p.read_text()
if "#include <sys/disk.h>" in t:
    old = """#if defined(__APPLE__)
#include <sys/disk.h>
int get_block_device_size(int fd, unsigned long long* size)
{
  unsigned long block_size, block_count;

  if (!ioctl(fd, DKIOCGETBLOCKSIZE, &block_size) &&
      !ioctl(fd, DKIOCGETBLOCKCOUNT, &block_count)) {
    *size = block_count * block_size;
    return 1;
  }
  return 0;
}"""
    new = """#if defined(__APPLE__)
#ifndef DKIOCGETBLOCKSIZE
#define DKIOCGETBLOCKSIZE _IOR('d', 24, uint32_t)
#define DKIOCGETBLOCKCOUNT _IOR('d', 25, uint64_t)
#endif
int get_block_device_size(int fd, unsigned long long* size)
{
  uint32_t block_size;
  uint64_t block_count;

  if (!ioctl(fd, DKIOCGETBLOCKSIZE, &block_size) &&
      !ioctl(fd, DKIOCGETBLOCKCOUNT, &block_count)) {
    *size = (unsigned long long)block_count * (unsigned long long)block_size;
    return 1;
  }
  return 0;
}"""
    assert old in t, "toybox portability.c patch target not found"
    p.write_text(t.replace(old, new, 1))
PY

cat > "$SRC/ios-cc.sh" <<EOF
#!/bin/bash
args=()
for a in "\$@"; do
	case "\$a" in
		-Wl,--gc-sections) args+=(-Wl,-dead_strip) ;;
		-Wl,--as-needed|-Wl,--no-as-needed|-Wl,--build-id=*) ;;
		*) args+=("\$a") ;;
	esac
done
exec xnu-clang -arch arm64 -isysroot "$SDK" -Os -Wno-deprecated-declarations -Wno-implicit-function-declaration "\${args[@]}"
EOF
chmod +x "$SRC/ios-cc.sh"

(
	cd "$TB"
	[ -f .config ] || make macos_defconfig
	HOSTCC=cc CC="$SRC/ios-cc.sh" make -j"$(nproc)" toybox || [ -f toybox ]
	chmod +w toybox
	"$TC/strip" -x toybox
	install -m 0755 toybox "$OBJ/toybox"
)

ls -lh "$OBJ/dropbearmulti" "$OBJ/dash" "$OBJ/toybox"
