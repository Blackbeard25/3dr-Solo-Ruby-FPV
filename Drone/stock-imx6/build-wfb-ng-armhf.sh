#!/bin/bash
# Cross-build fully static wfb-ng binaries (wfb_tx, wfb_rx, wfb_keygen) plus
# serial_udp + artoo_link (controller) for the 3DR Solo / artoo iMX6 (ARMv7-A, hard float).
#
# Static linking side-steps the old 3DR Yocto userland entirely; the only
# runtime requirement is the Solo's own kernel (3.10 + compat-wireless ath9k).
#
# Requirements (Debian/Ubuntu host):
#   apt install gcc-arm-linux-gnueabihf g++-arm-linux-gnueabihf make curl git flex bison
#
# Usage: ./build-wfb-ng-armhf.sh [outdir]       (default ./out)
set -euo pipefail

HOST=arm-linux-gnueabihf
OUT=$(realpath -m "${1:-out}")
WORK=$(realpath -m "${WORK:-build}")
WFB_REF=${WFB_REF:-master}
SODIUM_VER=${SODIUM_VER:-1.0.20}
PCAP_VER=${PCAP_VER:-1.10.5}
CFLAGS_ARCH="-march=armv7-a -mfpu=neon -mfloat-abi=hard -O2"
HERE=$(dirname "$(realpath "$0")")

mkdir -p "$WORK" "$OUT"
SYSROOT=$WORK/sysroot
cd "$WORK"

if [ ! -f "$SYSROOT/lib/libsodium.a" ]; then
    curl -fsSL -o sodium.tgz "https://download.libsodium.org/libsodium/releases/libsodium-${SODIUM_VER}.tar.gz" ||
        curl -fsSL -o sodium.tgz "https://github.com/jedisct1/libsodium/releases/download/${SODIUM_VER}-RELEASE/libsodium-${SODIUM_VER}.tar.gz"
    tar xzf sodium.tgz
    (cd libsodium-${SODIUM_VER} &&
        CFLAGS="$CFLAGS_ARCH" ./configure --host=$HOST --prefix="$SYSROOT" --disable-shared --enable-static >/dev/null &&
        make -j"$(nproc)" >/dev/null && make install >/dev/null)
fi

if [ ! -f "$SYSROOT/lib/libpcap.a" ]; then
    if curl -fsSL -o pcap.txz "https://www.tcpdump.org/release/libpcap-${PCAP_VER}.tar.xz"; then
        tar xJf pcap.txz
    else
        # tarball host unreachable: build from the git tag (needs autoconf)
        rm -rf libpcap-${PCAP_VER}
        git clone --depth 1 -b libpcap-${PCAP_VER} https://github.com/the-tcpdump-group/libpcap.git libpcap-${PCAP_VER}
        (cd libpcap-${PCAP_VER} && ./autogen.sh >/dev/null)
    fi
    (cd libpcap-${PCAP_VER} &&
        CFLAGS="$CFLAGS_ARCH" ./configure --host=$HOST --prefix="$SYSROOT" --disable-shared \
            --without-libnl --disable-usb --disable-dbus --disable-rdma --disable-bluetooth \
            --disable-netmap --without-dpdk >/dev/null &&
        make -j"$(nproc)" >/dev/null && make install >/dev/null)
fi

[ -d wfb-ng ] || git clone --depth 1 -b "$WFB_REF" https://github.com/svpcom/wfb-ng.git
cd wfb-ng
VERSION=$(git describe --always --tags 2>/dev/null || echo "$WFB_REF")
COMMIT=$(git rev-parse HEAD)
SRC=src
# mirrors wfb-ng's Makefile (wfb_tx / wfb_rx / wfb_keygen targets)
DEFS="-fno-strict-aliasing -DZFEX_UNROLL_ADDMUL_SIMD=8 -DZFEX_USE_ARM_NEON -DZFEX_INLINE_ADDMUL -DZFEX_INLINE_ADDMUL_SIMD"
DEFS="$DEFS -DWFB_VERSION=\"${VERSION}-${COMMIT:0:8}\""
CF="$CFLAGS_ARCH -Wall $DEFS -I$SYSROOT/include"
for f in tx rx wifibroadcast; do $HOST-g++ -std=gnu++11 $CF -c $SRC/$f.cpp -o $f.o; done
for f in radiotap zfex keygen; do $HOST-gcc -std=gnu99 $CF -c $SRC/$f.c -o $f.o; done
LIBS="-L$SYSROOT/lib -lrt -lsodium -lpthread"
$HOST-g++ -static -o "$OUT/wfb_tx" tx.o zfex.o wifibroadcast.o $LIBS
$HOST-g++ -static -o "$OUT/wfb_rx" rx.o radiotap.o zfex.o wifibroadcast.o $LIBS -L$SYSROOT/lib -lpcap
$HOST-gcc -static -o "$OUT/wfb_keygen" keygen.o $LIBS
$HOST-gcc $CFLAGS_ARCH -static -Wall -O2 "$HERE/serial_udp.c" -o "$OUT/serial_udp"
$HOST-gcc $CFLAGS_ARCH -static -Wall -O2 "$HERE/../../Controller/stock-imx6/artoo_link.c" -o "$OUT/artoo_link"
$HOST-strip "$OUT"/wfb_tx "$OUT"/wfb_rx "$OUT"/wfb_keygen "$OUT"/serial_udp "$OUT"/artoo_link
echo "wfb-ng $VERSION ($COMMIT)" > "$OUT/VERSION"
file "$OUT"/*
