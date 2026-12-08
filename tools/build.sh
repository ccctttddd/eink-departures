#!/bin/sh
# Builds the firmware and writes a release folder:
#   firmware.bin                 app image, installed over the air
#   version.json                 what boards check for updates
#   bootloader.bin, partitions.bin, boot_app0.bin, manifest.json
#                                the rest of a full install, for the USB web installer
# Usage: tools/build.sh [out-dir]   (default build/release). Used by CI and for local USB flashing.
set -eu
cd "$(dirname "$0")/.."

OUT=${1:-build/release}
FQBN=esp32:esp32:XIAO_ESP32S3_Plus
SKETCH=departure_board
if [ -z "${ARDUINO_CLI:-}" ]; then
  ARDUINO_CLI=$(command -v arduino-cli || echo "/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli")
fi

VERSION=$(sed -n 's/^const int *FW_VERSION *= *\([0-9][0-9]*\);.*/\1/p' "$SKETCH/$SKETCH.ino")
[ -n "$VERSION" ] || { echo "FW_VERSION not found in $SKETCH/$SKETCH.ino"; exit 1; }
[ -f "$SKETCH/secrets.h" ] || echo "warning: $SKETCH/secrets.h missing, building without heartbeat"

# Rewrite build paths embedded by assert()/__FILE__ so the public binary doesn't contain $HOME.
STRIP="-ffile-prefix-map=$HOME=~"
rm -rf build/compile "$OUT"
mkdir -p "$OUT"
"$ARDUINO_CLI" compile --clean --fqbn "$FQBN" --output-dir build/compile \
  --build-property "compiler.c.extra_flags=$STRIP" \
  --build-property "compiler.cpp.extra_flags=$STRIP" \
  "$SKETCH"

PLATFORM=$("$ARDUINO_CLI" compile --fqbn "$FQBN" --show-properties "$SKETCH" | sed -n 's/^runtime.platform.path=//p')
cp "build/compile/$SKETCH.ino.bin" "$OUT/firmware.bin"
cp "build/compile/$SKETCH.ino.bootloader.bin" "$OUT/bootloader.bin"
cp "build/compile/$SKETCH.ino.partitions.bin" "$OUT/partitions.bin"
cp "$PLATFORM/tools/partitions/boot_app0.bin" "$OUT/boot_app0.bin"

MD5=$( (md5sum "$OUT/firmware.bin" 2>/dev/null || md5 -r "$OUT/firmware.bin") | cut -d' ' -f1)
SIZE=$(wc -c < "$OUT/firmware.bin" | tr -d ' ')
printf '{"version": %s, "bin": "firmware.bin", "md5": "%s", "size": %s}\n' "$VERSION" "$MD5" "$SIZE" > "$OUT/version.json"
cat > "$OUT/manifest.json" <<EOF
{
  "name": "Departure board",
  "version": "$VERSION",
  "new_install_prompt_erase": true,
  "builds": [
    { "chipFamily": "ESP32-S3", "parts": [
      { "path": "bootloader.bin", "offset": 0 },
      { "path": "partitions.bin", "offset": 32768 },
      { "path": "boot_app0.bin", "offset": 57344 },
      { "path": "firmware.bin", "offset": 65536 }
    ] }
  ]
}
EOF
echo "Built v$VERSION ($SIZE bytes) into $OUT"
