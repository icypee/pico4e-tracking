#!/usr/bin/env bash
# Build the fixed eye and face tracking and run its tests (WSL Debian). Set BIONIC to the bionic_syslib folder.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
sys=${BIONIC:?set BIONIC to the bionic_syslib folder}
t="$HOME/pico4e-build/toolchain/arm-gnu-toolchain-13.3.rel1-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu"
src=$here/src; out=$here/out; mkdir -p "$out"

gcc -O2 -Wall -Wextra -Werror -I"$src" "$here/tests/test_restart_fix.c" -o "$out/test_restart_fix"
"$out/test_restart_fix"
gcc -O2 -Wall -Wextra -Werror -std=c11 -pthread -I"$src" "$src/osc.c" "$src/tuning.c" "$here/tests/test_eyefaced.c" -lm -o "$out/test_eyefaced"
"$out/test_eyefaced"

"$t-gcc" -O2 -fPIE -Wall -Wextra -Werror -std=gnu11 -I"$src" -nostdlib -fno-stack-protector -c "$src/worker.c" -o "$out/worker.o"
"$t-gcc" -nostdlib -pie -Wl,--dynamic-linker=/system/bin/bootstrap/linker64 -Wl,-rpath-link,"$sys" \
    -Wl,--allow-shlib-undefined -Wl,--as-needed -o "$out/pico4e-eyeface-worker" "$out/worker.o" "$sys/libc.so" "$sys/libdl.so"
"$t-gcc" -O2 -fPIC -Wall -Wextra -Werror -std=c11 -nostdlib -fno-stack-protector -shared -Wl,--allow-shlib-undefined \
    -Wl,--as-needed -o "$out/libpico4e-snpe-shim.so" "$src/snpe_shim.c" "$sys/libc.so" "$sys/libdl.so"
if "$t-readelf" --dyn-syms "$out/pico4e-eyeface-worker" | grep GLIBC; then echo "GLIBC symbol in the Bionic worker"; exit 1; fi
cd "$src"
"$t-gcc" -O2 -Wall -Wextra -std=gnu11 -I. daemon.c osc.c tuning.c -pthread -lm -o "$out/pico4e-eyefaced"
echo "BUILD AND TESTS OK"
