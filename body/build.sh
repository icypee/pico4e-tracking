#!/usr/bin/env bash
# Build the restored Swift worker and daemon and run the host tests (WSL Debian).
# driver_monado.so is built only to prove it still compiles; install does not replace it.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
bionic=${BIONIC:?set BIONIC to the bionic_syslib folder}
cc="$HOME/pico4e-build/toolchain/arm-gnu-toolchain-13.3.rel1-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-gcc"
out=$here/out
mkdir -p "$out"

"$cc" -O2 -Wall -Wextra -mno-outline-atomics -fno-stack-protector -fno-asynchronous-unwind-tables \
    -fPIE -pie -nostdlib -Wl,-dynamic-linker,/system/bin/bootstrap/linker64 \
    -Wl,-e,_start -Wl,--allow-shlib-undefined -Wl,--no-as-needed -I"$here/src" \
    "$here/src/body_worker.c" "$bionic/libc.so" "$bionic/libdl.so" -o "$out/pico4e-body-worker"
if "${cc%gcc}readelf" --dyn-syms "$out/pico4e-body-worker" | grep GLIBC; then echo "GLIBC symbol in the Bionic worker"; exit 1; fi
"$cc" -O2 -Wall -Wextra -I"$here/src" "$here/src/body_daemon.c" -lm -lpthread -o "$out/pico4e-bodyd"
"$cc" -O2 -Wall -Wextra -shared -fPIC -I"$here/src" "$here/src/driver_monado_tap.c" "$here/src/eye_bridge.c" \
    -ldl -lm -lpthread -o "$out/driver_monado.so"

for t in test_body_protocol test_swift_tap test_sit_fix test_jump_fix test_body_read test_restart_fix test_steamlink_peer; do
    gcc -O2 -Wall -Wextra -I"$here/src" "$here/tests/$t.c" -lm -lpthread -o "$out/$t"
    "$out/$t"
done
echo "BUILD AND TESTS OK"
