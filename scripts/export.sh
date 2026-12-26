#!/bin/bash
# Export tanzanite SoC/board configs and upstream diff from ./xnu-kernel-mtk-helio back into this repo
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UPSTREAM="${UPSTREAM:-$ROOT/xnu-kernel-mtk-helio}"
PATCH="$ROOT/patches/0001-mt6789-header-v4-and-0x40000000-loader.patch"

mkdir -p "$ROOT/soc" "$ROOT/devices/tanzanite" "$ROOT/loader" "$ROOT/kernel/overlay/bsd/dev" "$ROOT/userland/src" "$ROOT/tools" "$ROOT/patches"
cp -f "$UPSTREAM/soc/mt6789.toml" "$ROOT/soc/mt6789.toml"
cp -f "$UPSTREAM/devices/tanzanite/board.toml" "$ROOT/devices/tanzanite/board.toml"
cp -f "$UPSTREAM/loader/ufs.h" "$ROOT/loader/ufs.h"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_fts.c" "$ROOT/kernel/overlay/bsd/dev/mtk_fts.c"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_ufs.c" "$ROOT/kernel/overlay/bsd/dev/mtk_ufs.c"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_audio.c" "$ROOT/kernel/overlay/bsd/dev/mtk_audio.c"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_torch.c" "$ROOT/kernel/overlay/bsd/dev/mtk_torch.c"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_haptic.c" "$ROOT/kernel/overlay/bsd/dev/mtk_haptic.c"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_backlight.c" "$ROOT/kernel/overlay/bsd/dev/mtk_backlight.c"
cp -f "$UPSTREAM/kernel/overlay/bsd/dev/mtk_usb.c" "$ROOT/kernel/overlay/bsd/dev/mtk_usb.c"
[ -f "$UPSTREAM/userland/com.hakios.dropbear.plist" ] && cp -f "$UPSTREAM/userland/com.hakios.dropbear.plist" "$ROOT/userland/com.hakios.dropbear.plist"
[ -f "$UPSTREAM/userland/com.hakios.jbprep.plist" ] && cp -f "$UPSTREAM/userland/com.hakios.jbprep.plist" "$ROOT/userland/com.hakios.jbprep.plist"
[ -f "$UPSTREAM/userland/HakiosFreePlace.plist" ] && cp -f "$UPSTREAM/userland/HakiosFreePlace.plist" "$ROOT/userland/HakiosFreePlace.plist"
[ -f "$UPSTREAM/userland/src/tweak_freeplace.m" ] && cp -f "$UPSTREAM/userland/src/tweak_freeplace.m" "$ROOT/userland/src/tweak_freeplace.m"
[ -f "$UPSTREAM/tools/mk-dropbear.sh" ] && cp -f "$UPSTREAM/tools/mk-dropbear.sh" "$ROOT/tools/mk-dropbear.sh"
git -C "$UPSTREAM" diff > "$PATCH"

echo "exported soc/mt6789.toml, devices/tanzanite/board.toml, loader/ufs.h, mtk_fts.c, mtk_ufs.c, mtk_audio.c, mtk_usb.c, dropbear files, and $(basename "$PATCH") ($(wc -l < "$PATCH") lines)"
