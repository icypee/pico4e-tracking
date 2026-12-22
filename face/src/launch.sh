#!/bin/bash
# SPDX-License-Identifier: MIT
# Launch pico4e-eyeface-worker inside a private Bionic mount namespace sharing
# /usr/lib/pico4-stock-slam and factory calibration (/usr/share/qcom/pico4/calibration/pvr).
set -euo pipefail

r=/run/pico4e-root
cal=/usr/share/qcom/pico4/calibration/pvr
slam=/usr/lib/pico4-stock-slam
native=/var/lib/pico4e/native

mkdir -p "$r"
exec unshare -m --propagation private /bin/bash -c '
    set -e
    r=$1 cal=$2 slam=$3 native=$4
    shift 4
    mount -t tmpfs -o mode=0755 tmpfs "$r"
    mkdir -p "$r/system" "$r/vendor" "$r/pico4" "$r/pico4e" \
             "$r/dev" "$r/proc" "$r/sys" "$r/tmp" \
             "$r/data/local/tmp" "$r/data/misc/pxr/avatar" "$r/data/misc/pxr/eyecalib" \
             "$r/mnt/vendor/persist/pvr" "$r/mnt/vendor/pvr"
    mount --rbind "$slam/system" "$r/system"
    mount --rbind "$slam/vendor" "$r/vendor"
    mount --rbind "$slam/pico4" "$r/pico4"
    mount --bind "$native" "$r/pico4e"
    mount --rbind /dev "$r/dev"
    mount -t proc proc "$r/proc"
    mount --rbind /sys "$r/sys"
    mount --bind "$cal" "$r/mnt/vendor/persist/pvr"
    mount --bind "$cal" "$r/mnt/vendor/pvr"
    # Do NOT set QML_NUM_THREADS: SNPE 1.61 CPU backend corrupts conv outputs when
    # QML_NUM_THREADS != 8. Keep QML_ALWAYS_SEQUENTIAL=1 + nice -n 10 + taskset -c 4-5,
    # reserving cores 6-7 (including prime core) for vrcompositor / vrlink / vrserver.
    # PICO4E_FT_MAX_HZ=20 paces CPU mouth.pd (~35% instead of ~88% big-core load)
    # while CDSP eye tracking stays at full 60 FPS.
    exec nice -n 10 taskset -c 4-5 env -i PATH=/system/bin \
        QML_ALWAYS_SEQUENTIAL=1 \
        PICO4E_KEEP_AFFINITY=1 \
        PICO4E_FT_MAX_HZ=20 \
        PICO4E_EYE_FT_DECIMATE=20 \
        LD_LIBRARY_PATH=/pico4e:/system/lib64/bootstrap:/system/lib64 \
        LD_PRELOAD=/pico4/libpico4-slam-stubs.so:/pico4/libpico4-fastrpc-bridge.so:/pico4e/libpico4e-snpe-shim.so \
        "ADSP_LIBRARY_PATH=/system/lib64;/vendor/lib/rfsa/adsp;/vendor/dsp/cdsp;/pico4e" \
        /usr/bin/chroot "$r" /system/bin/bootstrap/linker64 /pico4e/pico4e-eyeface-worker "$@"
' pico4e-eyeface "$r" "$cal" "$slam" "$native" "$@"
