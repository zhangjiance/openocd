#rep https://github.com/nmenon/openocd
mkdir -p ./install
# CC=/usr/bin/aarch64-linux-gnu-gcc
./configure  --prefix=/home/zhangjiance/Code/openocd/install --enable-dmem --host=aarch64-linux-gnu
make -j16
# sudo make install