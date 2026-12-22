#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
# Build overpressure's kernel with the Enterprise's eye and mouth camera and its light.
#   build-kernel.sh TREE OUT      TREE: git clone -b phoenix/7.2 https://github.com/overpressure/linux.git
# DDR5=0 for a headset with DDR4 memory. TREE is reset: use a fresh clone. Needs Arm's GNU toolchain 13.3 on PATH.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
tree=$(cd "${1:?folder of the kernel source}" && pwd)
mkdir -p "${2:?folder for the result}"; out=$(cd "$2" && pwd); build=$out/build; mkdir -p "$build"
commit=dc26a086d9744a3fbc6f0adedd0927ea4422a67f # what phoenix 1694503 pins in kernel.json
dts=arch/arm64/boot/dts/qcom/sm8250-pico4-phoenix.dts

cd "$tree"
[ -z "$(git status --porcelain)" ] || { echo "$tree has changes; use a fresh clone"; exit 1; }
git checkout -q --detach "$commit"
git apply "$here"/0001-*.patch "$here"/0002-*.patch
[ "${DDR5:-1}" = 0 ] || printf '\n#include "sm8250-pico4-phoenix-ddr5.dtsi"\n' >> "$dts"

args=(-C "$tree" "O=$build" ARCH=arm64 CROSS_COMPILE=aarch64-none-linux-gnu- "-j$(nproc)" LOCALVERSION=-pico4e)
cp arch/arm64/configs/gabe_defconfig "$build/.config"
scripts/kconfig/merge_config.sh -m -O "$build" "$build/.config" arch/arm64/configs/pico4.config
make "${args[@]}" olddefconfig
for o in VIDEO_PICO4E_OV680 LEDS_PICO4E_AW210XX VIDEO_QCOM_CAMSS VIDEO_PICO4_IMX471; do
    grep -qx "CONFIG_$o=y" "$build/.config" || { echo "CONFIG_$o is missing"; exit 1; }
done
make "${args[@]}" Image.gz qcom/sm8250-pico4-phoenix.dtb
install -m 644 "$build/arch/arm64/boot/Image.gz" "$build/arch/arm64/boot/dts/qcom/sm8250-pico4-phoenix.dtb" "$out/"
make "${args[@]}" -s kernelrelease
