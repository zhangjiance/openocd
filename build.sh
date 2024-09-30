#rep https://github.com/nmenon/openocd
mkdir -p ./install
CC=/home/zhangjiance/ti/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-gcc
./configure  --prefix=/home/zhangjiance/openocd/install --enable-dmem --host=aarch64-linux-gnu --with-sysroot=/home/zhangjiance/ti-processor-sdk-rtos-j784s4-evm-09_01_00_06/targetfs
make -j8
sudo make install