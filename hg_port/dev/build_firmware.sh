#!/bin/sh
# Build the F4 Panda image (panda.bin.signed) from this dev tree.
#
# Needs: xPack GNU Arm Embedded GCC 14.2.1-1.1, scons, pycryptodome (Python).
# With exactly that compiler the build is reproducible: it rebuilt the shipped
# v0.3.11 image byte for byte and gives v0.3.15 sha256 644a2818...4abf4c7.
# GCC 10.3, 12.3, 13.2 and 13.3 build working images with different bytes.
#
#   ARM_GCC=/opt/xpack-arm-none-eabi-gcc-14.2.1-1.1/bin sh hg_port/dev/build_firmware.sh
#
# The image is signed with the public Panda debug key (panda/certs/debug), like
# every development Panda build. It builds in a temporary folder outside the git
# checkout, so the embedded version reads "<BUILDER>-unknown-DEBUG" and the bytes
# do not depend on the commit (inside a checkout panda adds the git hash).
# To ship the result, copy it to hg_port/dev/panda/board/obj/ and run
# sync_to_root.py. Bump BUILDER in panda/SConscript for every firmware change.
set -e
DEV=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$(mktemp -d /tmp/hg-fwbuild.XXXXXX)}
export GIT_CEILING_DIRECTORIES="$OUT"
rm -rf "$OUT" && mkdir -p "$OUT"
cp -a "$DEV/panda" "$DEV/opendbc_repo" "$OUT"/
rm -f "$OUT/panda/board/obj/panda.bin.signed"
chmod +x "$OUT/panda/crypto/sign.py"
cd "$OUT/panda"
PATH="${ARM_GCC:+$ARM_GCC:}$PATH" PYTHONPATH="$OUT/opendbc_repo" scons --minimal -j2 board/obj/panda.bin.signed
ls -l board/obj/panda.bin.signed
sha256sum board/obj/panda.bin.signed
cat board/obj/version; echo
echo "Built in $OUT/panda/board/obj/panda.bin.signed"
