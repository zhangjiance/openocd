#!/bin/bash
# One-click build: AM62x PRU SWD + DMEM driver only
# Usage: ./build.sh

set -e
cd "$(dirname "$0")"

echo "=== autoreconf ==="
autoreconf -i

echo "=== configure ==="
./configure \
    --enable-am62x-pru-swd \
    --enable-dmem \
    --host=aarch64-linux-gnu \
    --disable-werror \
    --prefix="$(pwd)/install"

echo "=== build ==="
make -j$(nproc)

echo "=== done ==="
echo "Binary: $(pwd)/src/openocd"
echo "Install: make install  # → $(pwd)/install"