# tanzanite-xnu-kernel

Experimental **HakiOS (Apple XNU `xnu-8796.121.2` + Darwin userland)** device & patch repository for the **Xiaomi Redmi Note 14 4G (`tanzanite`, `24117RN76O`)** powered by the **MediaTek Helio G99-Ultra (`MT6789`)**.

Built on top of [`oosexgang/xnu-kernel-mtk-helio`](https://github.com/oosexgang/xnu-kernel-mtk-helio) (bare-metal `mtkloader` chained in front of Android's kernel in `boot_a`, no UEFI).

## Safety Rules (Read First)

- **NEVER switch active slot to `b` (`fastboot set_active b`) and NEVER write any `*_b` partition.** Switching to slot `b` will brick this device (and SP Flash Tool only targets slot `a`).
- **ONLY ever flash `boot_a`** (and later the dedicated `xnusys` partition). Always verify `current-slot == a` before flashing.
- Keep a verified backup of your rooted `boot_a` image before every test.
- Never commit phone dumps, boot images, device trees (`*.dtb`), firmware blobs (`fw-*/`), Apple IPSW/SDK binaries, or device serial numbers.

## Target Hardware (`tanzanite` / MT6789)

All addresses were read directly from the device's live `/sys/firmware/fdt` and `/proc/iomem`:

| Subsystem | Hardware / Address |
| --- | --- |
| SoC | MediaTek MT6789 (Helio G99-Ultra), 6× Cortex-A55 + 2× Cortex-A76, ARMv8.2-A |
| Interrupts / PSCI | GICv3 (`GICD 0x0c000000`, `GICR 0x0c040000`), PSCI 1.0 (`smc`) |
| RAM | 8 GiB (`0x40000000` base), 3 GiB contiguous free window at `0x140000000` |
| Boot Image | Android Boot Header **v4**, `boot_a` = 64 MiB, LK load address `0x40000000` (`text_offset = 0x0`) |
| Ramoops / pstore | Region `0x48090000 + 0xe0000`: console `0x4811f000` (`0x40000`), ftrace `0x4815f000`, pmsg `0x48160000` (`0x10000`) |
| Storage | UFS (`11270000.ufshci`), `userdata` unencrypted `ext4` |
| Display | 1080×2400 32bpp AMOLED (`o7_38_0c_0a_dsc_vdo`, video mode), LK FB `0xfe0d0000` (`0x1f2f0000` / pitch `4352`), active LK layer **`disp_ovl0_2l` `0x14006000`** |
| GPU | Mali-G57 MC2 (`r0p1`, `0x9093`, Valhall Gen 1 / arch v9 Job Manager), `0x13000000`, `mfgcfg` `0x13fbf000` |
| Touch | FocalTech FT3519T (`focaltech,fts`) on I2C `0x11e00000`, slave `0x38` |
| PMIC / Keys | MT6366 / MT6358 via `pwrap@10026000`, keypad `0x10010000` |
| Wi-Fi / BT | CONNSYS `connac1x` (`wifi@18000000`, `consys@18002000`, `btif@1100c000`, `soc2_2`) |

## Repository Layout

```text
.
├── soc/mt6789.toml                              # MT6789 SoC peripheral & platform map
├── devices/tanzanite/board.toml                 # Redmi Note 14 4G board configuration
├── patches/
│   └── 0001-mt6789-header-v4-and-0x40000000-loader.patch
└── scripts/
    ├── apply.sh                                 # Apply soc/, devices/, and patches/ into xnu-kernel-mtk-helio/
    └── export.sh                                # Export changes from xnu-kernel-mtk-helio/ back here
```

## Status

- [x] Stage 0: Host toolchain check, FDT/iomem dump, `soc/mt6789.toml`, `devices/tanzanite/board.toml`, `boards.py check` & `make check`
- [x] Stage 1: `fbdiag` verified on device (`EL1`, `MPIDR=0x81000000`, `CNTFRQ=13MHz`, ramoops `0x4811f000`/`0x4815f000` survives reset, 1080×2400 ARGB video-mode FB live at `0xfe0d0000` pitch `4352`)
- [x] Stage 2a: `mtkloader` verified on device — active LK layer `disp_ovl0_2l` (`0x14006000`, `L0_CON=0x21ff`, `L0_PITCH=0x1100`), GICv3 `EOImode=1 -> 0` + PPI 27 & PPI 30 IRQs 2/2, UFSHCI `0x11270000` live (`HCE=1`, `HCS=0x10f`, `CAP=0x3587071f`, `UTRLRSR=1`)
- [x] Stage 2b: First native **Darwin Kernel Version 22.5.0 (`xnu-8796.121.2`)** boot (`cpus=1`, `rd=md0`) — reached `pmap_startup` (191324 free 16K pages / 3 GiB), GICv3 PPI 27, `OVL0_2L` alpha-off (`0x21ff -> 0x20ff`), `MiniIOMobileFramebuffer`, BSD + APFS mount, `board: tanzanite (mt6789)`, and `load_init_program: /sbin/launchd` in 0.19s; clean log return to Android (`37,953` bytes)
- [ ] Stage 2c: Multi-core (`cpus=4`) + PID 1 userland test + hybrid Halium kernel chainboot
- [ ] Stage 3: UFS (`0x11270000`) read in `mtkloader`, `xnusys` (4 GiB ext4 shrink), iOS 16.5 SpringBoard, FocalTech FT3519T touch, Mali-G57 Valhall JM, CONNSYS `connac1x`

## Usage

```sh
git clone --depth 1 https://github.com/oosexgang/xnu-kernel-mtk-helio.git
./scripts/apply.sh
cd xnu-kernel-mtk-helio
make check
HAKIOS_BOARD=tanzanite ./loader/build_fbdiag.sh
```

## License & Legal

Nothing of Apple's and no vendor firmware/binaries/device-trees are included in this repository. Follow upstream HakiOS licensing (`APSL-2.0` for XNU-derived kernel code, `MIT` for loader/board/tools).
