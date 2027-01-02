#!/bin/bash
# Apply tanzanite SoC/board configs and upstream patches into ./xnu-kernel-mtk-helio
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UPSTREAM="${UPSTREAM:-$ROOT/xnu-kernel-mtk-helio}"

if [ ! -d "$UPSTREAM/.git" ]; then
    echo "error: upstream repo not found at $UPSTREAM" >&2
    echo "run: git clone --depth 1 -b mtk https://github.com/oosexgang/hxnu-mainline-kernel.git \"$UPSTREAM\"" >&2
    exit 1
fi

mkdir -p "$UPSTREAM/soc" "$UPSTREAM/devices/tanzanite" "$UPSTREAM/loader" "$UPSTREAM/kernel/overlay/bsd/dev" "$UPSTREAM/kernel/overlay/bsd/miscfs/ext2" "$UPSTREAM/userland/src" "$UPSTREAM/tools" "$UPSTREAM/tests"
cp -f "$ROOT/soc/mt6789.toml" "$UPSTREAM/soc/mt6789.toml"
cp -f "$ROOT/devices/tanzanite/board.toml" "$UPSTREAM/devices/tanzanite/board.toml"
[ -f "$ROOT/loader/ufs.h" ] && cp -f "$ROOT/loader/ufs.h" "$UPSTREAM/loader/ufs.h"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_fts.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_fts.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_fts.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_ufs.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_ufs.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_ufs.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_audio.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_audio.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_audio.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_torch.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_torch.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_torch.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_haptic.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_haptic.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_haptic.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_backlight.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_backlight.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_backlight.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_cam_tanzanite.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_cam_tanzanite.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_cam_tanzanite.c"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_cam_tanzanite_tables.h" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_cam_tanzanite_tables.h" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_cam_tanzanite_tables.h"
[ -f "$ROOT/kernel/overlay/bsd/dev/mtk_usb.c" ] && cp -f "$ROOT/kernel/overlay/bsd/dev/mtk_usb.c" "$UPSTREAM/kernel/overlay/bsd/dev/mtk_usb.c"
if [ -d "$ROOT/kernel/overlay/bsd/miscfs/ext2" ]; then
    cp -f "$ROOT/kernel/overlay/bsd/miscfs/ext2/"*.[ch] "$UPSTREAM/kernel/overlay/bsd/miscfs/ext2/"
fi
[ -f "$ROOT/tests/ext2_driver_test.c" ] && cp -f "$ROOT/tests/ext2_driver_test.c" "$UPSTREAM/tests/ext2_driver_test.c"
[ -f "$ROOT/tests/cam_probe_test.c" ] && cp -f "$ROOT/tests/cam_probe_test.c" "$UPSTREAM/tests/cam_probe_test.c"
[ -f "$ROOT/userland/com.hakios.dropbear.plist" ] && cp -f "$ROOT/userland/com.hakios.dropbear.plist" "$UPSTREAM/userland/com.hakios.dropbear.plist"
[ -f "$ROOT/userland/com.hakios.jbprep.plist" ] && cp -f "$ROOT/userland/com.hakios.jbprep.plist" "$UPSTREAM/userland/com.hakios.jbprep.plist"
[ -f "$ROOT/userland/HakiosFreePlace.plist" ] && cp -f "$ROOT/userland/HakiosFreePlace.plist" "$UPSTREAM/userland/HakiosFreePlace.plist"
[ -f "$ROOT/userland/src/tweak_freeplace.m" ] && cp -f "$ROOT/userland/src/tweak_freeplace.m" "$UPSTREAM/userland/src/tweak_freeplace.m"
[ -f "$ROOT/userland/HakiosCCFix.plist" ] && cp -f "$ROOT/userland/HakiosCCFix.plist" "$UPSTREAM/userland/HakiosCCFix.plist"
[ -f "$ROOT/userland/src/tweak_ccfix.m" ] && cp -f "$ROOT/userland/src/tweak_ccfix.m" "$UPSTREAM/userland/src/tweak_ccfix.m"
[ -f "$ROOT/userland/src/import_photo.m" ] && cp -f "$ROOT/userland/src/import_photo.m" "$UPSTREAM/userland/src/import_photo.m"
[ -f "$ROOT/userland/src/import_photo.entitlements" ] && cp -f "$ROOT/userland/src/import_photo.entitlements" "$UPSTREAM/userland/src/import_photo.entitlements"
[ -f "$ROOT/tools/mk-dropbear.sh" ] && cp -f "$ROOT/tools/mk-dropbear.sh" "$UPSTREAM/tools/mk-dropbear.sh" && chmod +x "$UPSTREAM/tools/mk-dropbear.sh"
[ -f "$ROOT/tools/adhoc-sign.py" ] && cp -f "$ROOT/tools/adhoc-sign.py" "$UPSTREAM/tools/adhoc-sign.py" && chmod +x "$UPSTREAM/tools/adhoc-sign.py"

for p in "$ROOT"/patches/*.patch; do
    [ -f "$p" ] || continue
    if git -C "$UPSTREAM" apply --reverse --check "$p" 2>/dev/null; then
        echo "already applied: $(basename "$p")"
    else
        git -C "$UPSTREAM" apply --check "$p"
        git -C "$UPSTREAM" apply "$p"
        echo "applied: $(basename "$p")"
    fi
done

echo "sync complete -> $UPSTREAM"
