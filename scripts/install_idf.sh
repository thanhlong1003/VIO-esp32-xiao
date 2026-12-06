#!/usr/bin/env bash
# Installs ESP-IDF v5.3.2 for the ESP32-S3 into ~/esp/esp-idf (tools in ~/.espressif).
# macOS and Linux. Afterwards, in every new terminal:  . ~/esp/esp-idf/export.sh
set -euo pipefail
IDF_VERSION=v5.3.2
IDF_DIR="${IDF_PATH:-$HOME/esp/esp-idf}"

if [[ "$(uname)" == "Darwin" ]]; then
    command -v git >/dev/null || { echo "install Xcode command line tools: xcode-select --install"; exit 1; }
else
    echo "Linux: make sure these are installed (Debian/Ubuntu):"
    echo "  sudo apt-get install git wget flex bison gperf python3 python3-pip python3-venv cmake ninja-build ccache libffi-dev libssl-dev dfu-util libusb-1.0-0"
fi

if [[ -d "$IDF_DIR/.git" ]]; then
    echo "ESP-IDF already in $IDF_DIR ($(git -C "$IDF_DIR" describe --tags 2>/dev/null || echo unknown))"
else
    mkdir -p "$(dirname "$IDF_DIR")"
    git clone -b "$IDF_VERSION" --recursive --depth 1 --shallow-submodules https://github.com/espressif/esp-idf.git "$IDF_DIR"
fi

"$IDF_DIR/install.sh" esp32s3

cat <<MSG

Done. In every new terminal run:
    . $IDF_DIR/export.sh
then, from this repository:
    idf.py build flash monitor

If export.sh reports missing Python packages on an old Python (3.9), see docs/debugging.md.
On Linux, add yourself to the dialout group for the serial port:  sudo usermod -aG dialout \$USER
MSG
