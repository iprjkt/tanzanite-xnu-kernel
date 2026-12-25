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
| PMIC / Keys / RTC | MT6366 / MT6358 via `pwrap@10026000`, keypad `0x10010000`, MT6366 hardware RTC |
| Audio | MT6789 AFE DL1 (`0x11210000`) + MT6366 PMIC DAC + dual SIPA SmartPA on I2C6 (`0x58` & `0x29`) |
| Wi-Fi / BT | CONNSYS `connac1x` (`wifi@18000000`, `consys@18002000`, `btif@1100c000`, `soc2_2`, 6 MiB DMA window) |
| USB Gadget | MediaTek `musb-hdrc` (`usb0@11200000`, `generic-tphy-v2` PHY `0x11f40000`, GICv3 SPI `160`), USB 2.0 HS Composite (CDC-ECM `en1` + CDC-ACM `/dev/ttyACM0`) |
| Flashlight | SouthChip `SC6601` / `SC6601A` sub-PMIC LED1 torch on I2C5 (`0x11017000`, `imp_iic_wrap_c` bit 1, GPIO140/141) @ `0x61` (`/dev/hakios-torch`) |

## Repository Layout

```text
.
├── soc/mt6789.toml                              # MT6789 SoC peripheral & platform map
├── devices/tanzanite/board.toml                 # Redmi Note 14 4G board configuration
├── loader/ufs.h                                 # Read-only bare-metal UFSHCI HS-G3 driver for MT6789
├── kernel/overlay/bsd/dev/mtk_fts.c             # FocalTech FT3519T touch driver (I2C0 + APDMA + EINT9)
├── kernel/overlay/bsd/dev/mtk_ufs.c             # UFSHCI HS-G3 kernel block driver (RO system.apfs + RW xnusys data tail)
├── kernel/overlay/bsd/dev/mtk_audio.c           # MT6789 AFE DL1 + MT6366 DAC + dual SIPA SmartPA stereo audio driver
├── kernel/overlay/bsd/dev/mtk_torch.c           # SouthChip SC6601 sub-PMIC hardware flashlight (/dev/hakios-torch) on I2C5 @ 0x61
├── kernel/overlay/bsd/dev/mtk_usb.c             # MT6789 MUSB-HDRC USB 2.0 HS Composite Gadget (CDC-ECM en1 + CDC-ACM console)
├── userland/com.hakios.dropbear.plist           # LaunchDaemon for Dropbear SSH server in root.apfs
├── tools/mk-dropbear.sh                         # Cross-compile Dropbear + dash + toybox for iOS 16.5 arm64
├── patches/
│   └── 0001-mt6789-header-v4-and-0x40000000-loader.patch
└── scripts/
    ├── apply.sh                                 # Apply soc/, devices/, loader/, kernel/, and patches/ into xnu-kernel-mtk-helio/
    └── export.sh                                # Export changes from xnu-kernel-mtk-helio/ back here
```

## Status

- [x] Stage 0: Host toolchain check, FDT/iomem dump, `soc/mt6789.toml`, `devices/tanzanite/board.toml`, `boards.py check` & `make check`
- [x] Stage 1: `fbdiag` verified on device (`EL1`, `MPIDR=0x81000000`, `CNTFRQ=13MHz`, ramoops `0x4811f000`/`0x4815f000` survives reset, 1080×2400 ARGB video-mode FB live at `0xfe0d0000` pitch `4352`)
- [x] Stage 2a: `mtkloader` verified on device — active LK layer `disp_ovl0_2l` (`0x14006000`, `L0_CON=0x21ff`, `L0_PITCH=0x1100`), GICv3 `EOImode=1 -> 0` + PPI 27 & PPI 30 IRQs 2/2, UFSHCI `0x11270000` live (`HCE=1`, `HCS=0x10f`, `CAP=0x3587071f`, `UTRLRSR=1`)
- [x] Stage 2b: First native **Darwin Kernel Version 22.5.0 (`xnu-8796.121.2`)** boot (`cpus=1`, `rd=md0`) — reached `pmap_startup` (191324 free 16K pages / 3 GiB), GICv3 PPI 27, `OVL0_2L` alpha-off (`0x21ff -> 0x20ff`), `MiniIOMobileFramebuffer`, BSD + APFS mount, `board: tanzanite (mt6789)`, and `load_init_program: /sbin/launchd` in 0.19s; clean log return to Android (`37,953` bytes)
- [x] Stage 2c: Multi-core (`cpus=4`, `cpu0` A55 + both Cortex-A76 big cores online) + PID 1 `/sbin/launchd` (HakiOS `init` + `devfs` + `ramfs` + clean shutdown) + Hybrid Android+Halium kernel chainboot verified (`44,712` bytes log)
- [x] Stage 3a: Bare-metal read-only UFS driver ([`loader/ufs.h`](loader/ufs.h)) verified on `11270000.ufshci` — MediaTek TFA SiP SMC `0xC2000276` wake, UniPro `DME_RESET -> DME_ENABLE -> DME_LINK_STARTUP`, `NOP OUT` + `fDeviceInit`, **HS-G3 2-lane** (`gear=3/3`, `lanes=2/2`, `upmcrs=1`), GPT `"EFI PART"` (`boot_a` + `userdata`) read on LUN 2, and **8 MiB zero-copy `READ(10)` of `boot_a` (`"ANDROID!"`) in 9 ms (872 MiB/s)**
- [x] Stage 3b: Full **iOS 16.5 (`20F66`) SpringBoard Home Screen** booted on `tanzanite`! Non-destructive 4 GiB `xnusys` partition carved off unencrypted `ext4` `userdata`, `system.apfs` (2.31 GiB) loaded from UFS HS-G3 into RAM (`0x140000000+0xc7000000`), Darwin 22.5.0 + `backboardd` + `SpringBoard` (`RC_JOBS=rc.jobs.unlock`) rendered iOS 16.5 Home Screen on the 1080×2400 AMOLED panel and returned cleanly to Hybrid Android+Halium!
- [x] Stage 3c: Interactive hardware drivers verified live on iOS 16.5 — **FocalTech FT3519T touch** ([`kernel/overlay/bsd/dev/mtk_fts.c`](kernel/overlay/bsd/dev/mtk_fts.c), `IC 0x5452` `FW 0x2d` on `I2C0 0x11e00000 @ 0x38`, `mt6983_compat` 62-byte APDMA `0x10217080` + falling-edge `EINT9 0x1000b000`, 0 errors — Lock Screen unlock, Control Center, App Switcher, Settings, 5-finger exit to Android), **physical keys** (`MT6366 PWRKEY` / `HOMEKEY` VolUp via `pwrap@10026000` + `KP_MEM1` VolDown), and **battery** (`MT6366` fuel gauge & BATADC, `5350 mAh`)
- [x] Stage 3d (Phase 1 & 2 — GPU + Panfrost + Metal): **Mali-G57 MC2 (`r0p1`, `0x90930010`, Valhall `v9` JM)** fully accelerating iOS 16.5! Kernel driver ([`mtk_mali.c`](patches/0001-mt6789-header-v4-and-0x40000000-loader.patch), `gpu-mali-g57`, `mali=1`, batched Valhall AS0 TLB flush) + **Mesa 25.0.7 Panfrost Valhall `v9`** (`panfrost-darwin.patch`: `['7', '9']` + `panfrost_cmdstream_screen_init_v9` + 16 MiB wired `tiler_heap`) + `HakiosMetal.bundle` (`metal=1`) — verified live at **51 FPS** with **103,037 GPU job chains (`0 failed`, `0 errors`)** and crisp 1080×2400 rendering
- [x] Stage 3d (Phase 3 — Read-only UFS Kernel Block Driver): [`kernel/overlay/bsd/dev/mtk_ufs.c`](kernel/overlay/bsd/dev/mtk_ufs.c) (`ufs-ufshci`, `emmc_root=1`) mounts `xnusys` (`system.apfs`) directly from UFS HS-G3 2-lane without copying 2.36 GiB into RAM — verified live at **674 MB/s** (`4 MB in 5 ms`, **`0 errors`**), cutting wired RAM from 2,891 MB to **388–567 MB**, boosting available RAM to **2,149–2,501 MB**, eliminating Jetsam kills/resprings (`0` kills), and running **109,849+ Mali-G57 GPU job chains (`0 failed`)**
- [x] Stage 3d (Phase 4 — CONNSYS `soc2_2` + `MT6631` Wi-Fi & Bluetooth + UI/Safari/About + GRUB Triple-Boot):
  - **CONNSYS MCU + WMT + STP + RF Cal** (`mtk_connsys.c`, `connsys-mt6631`): MT6789 `infracfg_ao+0xc14=0` and `conn_hif_on+0x1c |= 0x80` (`0x1800701c`) post-TOPRGU bring-up -> `MCU+0x600 0x1d1e`, `WMT reset (soc2_2)`, `STP full mode`, `A-die 0x6631`, RF calibration pass.
  - **Wi-Fi** (`mtk_wifi.c`): MT6789 `soc2_1x1` 20-byte `INIT_RXD_SIZE` (`WIFI_RAM_CODE_soc2_2_1d_1.bin` loaded in 48 ms, `HT 1 VHT 1 5 GHz 1`, 41-channel scan, **WPA2 4-way handshake** in 102–170 ms, DHCP + DNS + real TLS/HTTPS browsing with `0` dropped frames).
  - **Bluetooth** (`mtk_connsys.c` `bt_quirks()`): MT6789 BT 5.3 HCI quirks (`Write_Default_Erroneous_Data_Reporting` bit + clearing Extended/Periodic Advertising bits to avoid `LE_Set_Scan_Parameters` `0x0c` loop) -> `bluetoothd` Stack Did Start, 0 restarts, active BLE scan, blue BT toggle in Control Center.
  - **Display, Safari & Settings**: `/chosen/display-scale = 3` (`360×800 pt` @3x symmetrical UI/keyboard/status bar/Control Center), `inject.c` `disable_metal_in_process()` for `WebKit.GPU` / `WebKit.WebContent` / `MobileSafari` / `Preferences` under `metal=1` (fixing Safari infinite loading & `ogl-metal.mm:3308` aborts), on-demand Safari & About daemons (`medialibraryd`, `assetsd`, `nehelper-embedded`, Safari Cryptex daemons — fixing Settings → General → About force-close with 0 aborts/corpses), and instant `mtkloader` passthrough to GNU GRUB triple-boot (`Ubuntu Touch` / `Android` / `iOS 16.5`).
- [x] Stage 3d (Phase 5 — CPUfreq-HW, Mali-G57 880 MHz, Hardware RTC, Native Stereo Audio, Wi-Fi 802.11n HT + 128-slot DMA):
  - **CPUfreq-HW & Mali-G57 Clock Scaling** (`mtk_cpufreq=2`, `mali_mhz=880`): Cortex-A76 scaled to **2,099 MHz** and Cortex-A55 to **1,899 MHz** via MT6789 CPUfreq-HW, plus Mali-G57 MC2 boosted to **880 MHz** for smooth SpringBoard/UI responsiveness.
  - **MT6366 Hardware RTC** (`mtk_keys.c` + `mtkloader.c`): Reads live calendar time from MT6366 PMIC RTC over `pwrap` and passes epoch into XNU so system clock no longer resets to 1970-01-01 (fixing TLS/HTTPS certificate validation in Safari).
  - **Native Stereo Speaker Audio** ([`kernel/overlay/bsd/dev/mtk_audio.c`](kernel/overlay/bsd/dev/mtk_audio.c), `audio-mt6789`, `mtk_audio=1`): MT6789 AFE DL1 + MT6366 PMIC DAC + dual SIPA SmartPA on I2C6 (`0x58` & `0x29`) with `hakios_guard_process()` safety limiter, stream-start PA wake + 100 ms cold-wake silence pre-roll (preserving short 20–130 ms UI/lock clicks like `lock.caf`), and 5 s idle auto-shutdown — verified clear and loud stereo output live on device.
  - **Wi-Fi Throughput & Link Quality** (`mtk_wifi.c`, `hakios_net.c`, `hakios_apple80211.c`): Expanded WPDMA rings from 32 → **128 slots** (using 2.56 MiB of the 6 MiB DMA window), yielded `wf_lock` during TX0 wait to eliminate RX starvation, enabled **802.11n HT** (`MCS 0..7`, `aucRxMcsBitmask`, fixed `u2HwDefaultFixedRateCode`), added live RSSI EWMA + `NOISE`/`RATE`/`PHY_MODE` Apple80211 reporting, and throttled off-channel scans while linked — verified live at **14 Mbps** (4× faster than 3.47 Mbps) with instant WPA2 handshake.
  - **Tear-Free 60 Hz Display Presentation** (`MiniIOMobileFramebuffer.cpp`): Added hardware VSync synchronization via MT6789 `OVL0_2L` `INTSTA` bit 1 (`FRAME_COMPLETE_INT`, measured **16,622–16,660 µs / 60.1 Hz**) with strict fresh-edge VBLANK waiting and phase-locked CoreAnimation VSync notifications (`armVSync()`), replaced static strip splits with dynamic 16-row work-stealing (`OSAddAtomic`) so Cortex-A76 cores never stall on Cortex-A55, added a branchless multiply-free 64-bit SWAR `avg2()` vertical + exact 25→24 (`1125→1080`) horizontal bilinear scaler, and introduced a 10 MiB cached shadow back-buffer (`IOBufferMemoryDescriptor`) with early swap-queue/IOSurface release (before VBLANK wait) and parallel 32-row VBLANK top-to-bottom burst blit (`memcpy`) into `0xfe0d0000` — cutting driver presentation overhead from 22.5 ms down to **3.1–3.4 ms scaling + 1.5 ms VBLANK blit** with **0 swapchain stalls (`0 swaps waited`)**, eliminating frame skips and screen tearing without touching `OVL_L0_ADDR` (avoiding DSC line-sync distortion).
  - **Clean `'LA08'` Glyph Rendering on Mali-G57 Valhall `v9`** (`eagl.c`, `MiniIOSurface.cpp`): Expanded 2-byte `GL_LUMINANCE_ALPHA` (`0x190a`) and `GL_RG` (`0x8227`) IOSurface uploads to tightly packed `GL_RGBA` in `surface_to_texture()`, registered `'LA08'` (2 BPE) in `defaultBytesPerElement()`, and limited 64-byte row-stride rounding (`gRowAlignAsked`) to 4-byte GPU-importable surfaces — fixing corrupted icons in Control Center (Airplane, Cellular, Calculator, Camera, Flashlight) and Lock Screen shortcuts.
  - **UFS Write Support & Persistent `/private/var`** ([`kernel/overlay/bsd/dev/mtk_ufs.c`](kernel/overlay/bsd/dev/mtk_ufs.c), `var_store.c`, `hakios_input.c`, `loader_return.c`, `ufs_write=1 var_store=1`): Added SCSI `WRITE(10)` (`UTRD_DD_OUT`, ARM64 D-cache flush, 4 KiB read-modify-write for sub-4K writes, up to 256 KiB/cmd aligned writes), SCSI `SYNCHRONIZE CACHE(10)` (`DKIOCSYNCHRONIZECACHE` + auto-sync on close/shutdown), and PAN-safe `uiomove()` char-device I/O. Keeps minor `0` (`/dev/ufs0`, `system.apfs`) permanently read-only while exposing the unused **1,733 MiB** tail inside `xnusys` (1 MiB past `system.apfs`, hard-fenced to LUN 2 `[ufs_data_lba4k .. ufs_part_last_4k]`) as writable minor `1` (`/dev/ufs0s1`, `/dev/rufs0s1`, `/dev/rufs_darwin`). Verified live at **287 MB/s** (`4 MB` in `13 ms`, bit-exact sync + readback + restore) and end-to-end `/private/var` persistence across reboots (`87.8 MB` / `12,144` entries saved via `var_store` on 5-finger exit, Wi-Fi passwords & user data preserved).
  - **USB 2.0 High-Speed Composite Gadget (CDC-ECM + CDC-ACM)** ([`kernel/overlay/bsd/dev/mtk_usb.c`](kernel/overlay/bsd/dev/mtk_usb.c), `hakios_net.{c,h}`, `usb-musb`, `mtk_usb=1`): Native MT6789 `musb-hdrc` (`0x11200000`, `generic-tphy-v2` PHY `0x11f40000`, GICv3 SPI `160` level-high, W1C interrupt clearing, dynamic 8 KiB FIFO allocation) enumerating cleanly at **480 Mbps High-Speed** (`1d6b:0104 HakiOS Composite USB (ECM+ACM)`) with zero host driver setup:
    - **CDC-ECM USB Ethernet (`en1` ↔ host `usb0`/`enx021122334455`)**: Multi-unit `hakios_net.c` attaches `en1` alongside Wi-Fi `en0` (auto-configured UP with IPv4 `192.168.7.2/24` without overriding Wi-Fi's default route + IPv6 EUI-64 link-local `fe80::11:22ff:fe33:4456`). Verified live with bidirectional `ping6` at **0.23–0.60 ms RTT** and **0% packet loss** across standard, 1400 B multi-packet (3×512 B), and exact 1024 B ZLP boundary frames.
    - **CDC-ACM USB Serial (`/dev/ttyACM0` ↔ `/dev/hakios-usb-tty`)**: Interactive kernel console (`help`, `ping`, `status`, `net`, `reboot` with clean `var_store` save & return to HyperOS) plus userspace char device `/dev/hakios-usb-tty` and `kern.hakios.usb` sysctl.
  - **Dropbear SSH Server + Shell & Coreutils in `root.apfs`** ([`tools/mk-dropbear.sh`](tools/mk-dropbear.sh), [`userland/com.hakios.dropbear.plist`](userland/com.hakios.dropbear.plist)): Standalone cross-compiled **Dropbear 2025.88** multi-call (`343 KB`: `dropbear`, `dbclient`/`ssh`, `dropbearkey`, `scp`, bundled `libtomcrypt`/`libtommath`, only `libSystem.B.dylib`) + **`dash` 0.5.12** (`144 KB`, `/hakios/bin/sh`) + **`toybox` 0.8.11** (`350 KB`, ~120 POSIX utilities) packed into `root.apfs` (`7.3 MB`) and auto-started on port `22` via `launchd` (`-R` auto-generated persistent ED25519 host key in `/private/var/root/.ssh`). Verified live over USB Ethernet `en1` (`fe80::11:22ff:fe33:4456` / `192.168.7.2`) with ED25519 public-key auth, `root`/`alpine` password auth, interactive PTY (`/dev/ttys000`), and `scp`.
  - **Live Wallpaper, Lock Screen Poster Switcher & Mali-G57 GPU Stability** (`mtk_mali.c`, `HakiosMali.cpp`, `inject.c`, `inject_sb.c`, `userland/build.sh`):
    - **Live Wallpaper & Changing Wallpapers**: Enabled `com.apple.PosterBoard`, `com.apple.PaperBoard`, and `com.apple.photos.ImageConversionService` LaunchAngels/daemons by default in `userland/build.sh`, hooked `-[NSUserDefaults wk_ignoreLogicalScreenClassForWallpaperBundle]` (including via `_dyld_register_func_for_add_image()` for lazily loaded `WallpaperKit` in `PosterBoard`/`PaperBoard`/poster extensions/`Preferences`), and disabled Metal inside `PosterBoard`/`PaperBoard` when `camtl=1` is unset (preventing `ogl-metal.mm:3308` aborts).
    - **Mali-G57 Valhall `v9` GPU Throttling & Artifact Fix**: Replaced bump-only `next_address` allocation in `mtk_mali.c` (which crossed 4 GiB under wallpaper churn and truncated Valhall `v9` VAs) with a coalescing free-list strictly bounded to `[0x01000000 .. 0xf0000000)`, added instant MMU-fault abort (`MMU_INT_RAWSTAT` `0x2000`) in `wait_job()` and 64-bit `fault_address` reporting, and added buffer refcounting + unlocked wait in `HakiosMali.cpp` `kDrmGemClose` — verified live at **108,476–201,733+ Mali job chains (`0 failed`)** and **0 framebuffer timeouts (`0 gave up`)**.
    - **Lock Screen Long-Press Poster Switcher & Editor**: Enabled Lock Screen long-press poster switcher by default (`poster_switcher=0` opt-out) and fixed the black-screen overlay caused by `SBMainDisplayRootWindowScenePresentationBinder` stacking a non-hosting opaque black `_UIScenePresentationView` (`level 1.0`) over `com.apple.springboard` (`level 0.0`) inside `SBRootSceneWindow` — checking `[view hostContainerView] == NULL` (avoiding UIKit's `_setActivePrioritizedPresenter:` ordering where `[presenter isHosting]` still returns `YES` during `setHostContainerView:nil`). Verified live end-to-end on device: Lock Screen long-press → Poster Switcher → **Customize Wallpaper** → **Lock Screen Editor** → Home Screen.
  - **Hardware Flashlight (`AVFlashlight`, Control Center & Lock Screen)** ([`kernel/overlay/bsd/dev/mtk_torch.c`](kernel/overlay/bsd/dev/mtk_torch.c), `mtkloader.c`, `soc/mt6789.toml`, `torch-sc6601`, `torch=3`): Native **SouthChip SC6601** sub-PMIC LED1 torch driver on MT6789 **I2C5 (`0x11017000`) @ `0x61`** (`reg 0x80` bit 5 enable, `reg 0x84` `25 mA + reg × 12.5 mA` brightness mapped safely across `25..200 mA`, 180 s thermal safety auto-off, clean shutdown hook in `loader_return.c`) exposing `/dev/hakios-torch` alongside `/product/camera { flash = 1 }` in the Apple DeviceTree. Verified live end-to-end via `torch_test` (`AVFlashlight hasFlashlight YES`, `25%` `69 mA` → `100%` `200 mA` → `off`) with native interactive Flashlight buttons in both **Control Center** and the **Lock Screen** bottom-left shortcut.
  - **Interrupt-Driven GPU & Display Pipeline + Stock `opp00` GPU Clock (`1000 MHz`) for Smooth UI / Control Center** (`mtk_mali.c`, `HakiosMali.cpp`, `mtk_keys.c`, `MiniIOMobileFramebuffer.cpp`, `devices/tanzanite/board.toml`):
    - **Mali-G57 GICv3 `JOB_IRQ` (`430`) & `MMU_IRQ` (`429`)** (`mtk_mali.c`): Attached Mali-G57's hardware GICv3 SPIs (`0x18e`/`0x18d`) with race-free `assert_wait_deadline` wakeups (eliminating the 200 µs blind timer sleeps and 200 µs CPU busy-spins on every fragment pass; verified **13,597+ hardware `JOB_IRQ`s, `0` MMU/job faults**), and expanded `MALI_QUEUE` from `64` → **`512`** so Control Center's ~85 jobs/frame never stall `kPanfrostSubmit` (`0x40` dropped **4–6×** from `78 µs` → `13–19 µs`).
    - **Condition-Variable Surface Sync & Widget-Friendly BO/Surface Pipeline** (`HakiosMali.cpp`, `mtk_mali.c`, `MiniIOSurface.cpp`): Replaced `MiniIOSurfaceDrawn()`'s `delay(200)` spin with `IOLockSleepDeadline` woken by `kHakiosSurfaceSeq`; added batched contiguous-segment GPU mapping (`mtk_mali_map_range()` with 1× `FlushPoC_DcacheRegion` per L3 span) and deferred non-blocking `mtk_mali_unmap()` (draining `mali_pending_free[256]` after `as0_update()` in `mtk_mali_submit()`), moved `createBO` memory allocation and `kDrmGemClose` teardown outside `gMaliLock`, and widened `MiniIOSurface`'s pre-zeroed memory cache (`SURFACE_KEEP_FROM` `512 KiB`, `SURFACE_KEPT` `12` slots) so Home Screen widgets (`1–5 MiB`) reuse wired RAM without evicting full-screen framebuffers — cutting `kDrmGemClose` (`0x9`) **15–20×** (`1,011–2,550 µs` → `73–141 µs`) and `kPanfrostCreateBO` (`0x42`) **2.2×** (`460 µs` → `202 µs`).
    - **Stock MT6789 `opp00` GPU Clock (`mali_mhz=1000`)** (`mtk_keys.c`): Extended `mt6789_gpu_raise()` cleanly up to `1003 MHz` using `posdiv=1 (/2)` above `948 MHz` (`VCO 2000 MHz`, matching MT6789 stock `opp00 = 1003 MHz @ 731.25 mV` with 119 mV headroom on the preloader's `850 mV` `VGPU`).
    - **Interrupt-Driven `disp_ovl0_2l` Hardware VBLANK (`OVL_IRQ` `320`)** (`MiniIOMobileFramebuffer.cpp`): Attached MT6789 `disp_ovl0_2l@14006000` GICv3 SPI `0x120` (`INTID 320`, `OVL_INTEN` bit 1 `FRAME_COMPLETE_INT`) for 0% CPU-spin VBLANK presentation (`ovl_irq=1`) and hardware-locked `armVSync()` phase tracking.
    - **Live Verified Benchmarks**: Control Center pull-down/close improved from `42%` within 18 ms (median `34 ms`, p95 `50 ms`, `7.5 ms` GPU wait) to **`73–83%` within 18 ms (median `17 ms`, p95 `34 ms`, `3.4 ms` GPU wait)**; Home Screen swipes hit **`92.5–95.3%` within 18 ms (`0.4–0.9 ms` GPU wait, `0 swaps waited`)**, visually verified spotless via `fbgrab` with zero artifacts and zero tearing.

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
