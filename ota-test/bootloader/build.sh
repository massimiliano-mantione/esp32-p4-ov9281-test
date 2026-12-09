#!/bin/bash
# Build the ESP-IDF 2nd-stage bootloaders with app rollback enabled, for the ESP32-C3 and the
# ESP32-P4 rev < v3, into bootloader-<chip>.bin. Uses the ESP-IDF v6.1 install of
# ../../with-esp-idf (its .embuild), or $IDF_ROOT (the folder holding esp-idf/, tools/, python_env/).
set -euo pipefail
cd "$(dirname "$0")"
HERE=$(pwd)
E=${IDF_ROOT:-$HERE/../../with-esp-idf/.embuild/espressif}
export IDF_PATH=$E/esp-idf/v6.1
export IDF_TOOLS_PATH=$E
export ESP_IDF_VERSION=6.1
export ESP_ROM_ELF_DIR=$(ls -d "$E"/tools/esp-rom-elfs/*/ | head -1)
export IDF_PYTHON_ENV_PATH=$(ls -d "$E"/python_env/idf6.1_py*_env | head -1)
for t in "$E"/tools/*/*/; do
  for b in "$t"bin "$t"*/bin; do [ -d "$b" ] && PATH=$b:$PATH; done
done
export PATH=$IDF_PYTHON_ENV_PATH/bin:$PATH

for chip in esp32c3 esp32p4; do
  build=$HERE/build-$chip
  rm -f idf-project/sdkconfig
  python "$IDF_PATH/tools/idf.py" -C idf-project -B "$build" \
    -D SDKCONFIG="$build/sdkconfig" set-target "$chip" >/dev/null
  python "$IDF_PATH/tools/idf.py" -C idf-project -B "$build" \
    -D SDKCONFIG="$build/sdkconfig" bootloader
  cp "$build/bootloader/bootloader.bin" "bootloader-$chip.bin"
  grep -q '^CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y' "$build/sdkconfig"
  echo "bootloader-$chip.bin: built (rollback enabled)"
done
