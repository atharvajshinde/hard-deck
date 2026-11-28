#!/usr/bin/env bash
# Build Hard Deck-x86_64.AppImage. Run from anywhere; output lands in packaging/appimage/out/.
# Requires: cmake, ninja, a C++20 compiler, SDL3 + libepoxy + Qt6 dev packages, and either
# linuxdeploy + linuxdeploy-plugin-qt on PATH (or LINUXDEPLOY=/path/to/linuxdeploy-x86_64.AppImage,
# with the qt plugin AppImage beside it). Tools are downloaded if missing and curl is available.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$ROOT/packaging/appimage/out"
BUILD="$OUT/build"
APPDIR="$OUT/AppDir"
TOOLS="$OUT/tools"
mkdir -p "$TOOLS"

cmake -S "$ROOT" -B "$BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/usr -DHARDDECK_BUILD_TESTS=OFF
cmake --build "$BUILD"
rm -rf "$APPDIR"
DESTDIR="$APPDIR" cmake --install "$BUILD"

# AppRun: the data lookup is exe-relative (../share/harddeck/data), so no env is needed.
cat > "$APPDIR/AppRun" <<'RUN'
#!/bin/sh
HERE="$(dirname "$(readlink -f "$0")")"
export PATH="$HERE/usr/bin:$PATH"
exec "$HERE/usr/bin/harddeck_launcher" "$@"
RUN
chmod +x "$APPDIR/AppRun"

fetch() { # url dest
    [ -x "$2" ] || { curl -fL "$1" -o "$2" && chmod +x "$2"; }
}
LD="${LINUXDEPLOY:-$TOOLS/linuxdeploy-x86_64.AppImage}"
if [ -z "${LINUXDEPLOY:-}" ]; then
    fetch https://github.com/linuxdeploy/linuxdeploy/releases/download/continuous/linuxdeploy-x86_64.AppImage "$LD"
    fetch https://github.com/linuxdeploy/linuxdeploy-plugin-qt/releases/download/continuous/linuxdeploy-plugin-qt-x86_64.AppImage \
          "$TOOLS/linuxdeploy-plugin-qt-x86_64.AppImage"
fi

export PATH="$(dirname "$LD"):$PATH"
export APPIMAGE_EXTRACT_AND_RUN=1 OUTPUT="$OUT/Hard_Deck-x86_64.AppImage"
cd "$OUT"
"$LD" --appdir "$APPDIR" \
      --desktop-file "$APPDIR/usr/share/applications/harddeck.desktop" \
      --icon-file "$ROOT/packaging/harddeck.svg" \
      --executable "$APPDIR/usr/bin/harddeck" \
      --executable "$APPDIR/usr/bin/harddeck_launcher" \
      --plugin qt --output appimage
echo "Built $OUTPUT"
