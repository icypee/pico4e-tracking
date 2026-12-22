#!/usr/bin/env python3
"""
Extract stock Swift 2.0 body-tracking runtime libraries, ByteNN models, and
sensor configs from a user's own local PICO 4 / 4E EDL backup (super.bin).
Never commits or distributes any proprietary files.
"""
from __future__ import annotations

import argparse
import pathlib
import sys

FILES_FROM_SYSTEM = [
    # Core Swift 2.0 libraries (other NEEDED libs already exist in /usr/lib/pico4-stock-slam/system/lib64)
    ("/system/lib64/libpico_controller_tracking.pxr.so", "lib64/libpico_controller_tracking.pxr.so"),
    ("/system/lib64/libAlgSwiftBodyPose.so",             "lib64/libAlgSwiftBodyPose.so"),
    ("/system/lib64/libbytenn.so",                       "lib64/libbytenn.so"),
    # Swift 2.0 ByteNN CPU models (5-IMU + 6-IMU + foot LSTM)
    ("/system/etc/AlgSwift/s2/cpu/e2e_0_5/model/20241216_initpose_5IMU_P1.bytenn",
     "etc/AlgSwift/s2/cpu/e2e_0_5/model/20241216_initpose_5IMU_P1.bytenn"),
    ("/system/etc/AlgSwift/s2/cpu/e2e_0_6/model/20241220_initpose_6IMU_P1.bytenn",
     "etc/AlgSwift/s2/cpu/e2e_0_6/model/20241220_initpose_6IMU_P1.bytenn"),
    ("/system/etc/AlgSwift/s2/cpu/e2e_1_5/model/20241216_initpose_5IMU_P0.bytenn",
     "etc/AlgSwift/s2/cpu/e2e_1_5/model/20241216_initpose_5IMU_P0.bytenn"),
    ("/system/etc/AlgSwift/s2/cpu/e2e_1_6/model/20241220_initpose_6IMU_P0.bytenn",
     "etc/AlgSwift/s2/cpu/e2e_1_6/model/20241220_initpose_6IMU_P0.bytenn"),
    ("/system/etc/AlgSwift/s2/cpu/foot/model/0822_Foot_LSTM_40hz_lightweight.bytenn",
     "etc/AlgSwift/s2/cpu/foot/model/0822_Foot_LSTM_40hz_lightweight.bytenn"),
    # Swift 2.0 sensor configs & optical LED hash ID list
    ("/system/etc/pxr/sensor/config/swift_body_online.json.cpt",      "etc/pxr/sensor/config/swift_body_online.json.cpt"),
    ("/system/etc/pxr/sensor/config/swift_body_online_b.json.cpt",    "etc/pxr/sensor/config/swift_body_online_b.json.cpt"),
    ("/system/etc/pxr/sensor/config/swift_tracker_online.json.cpt",   "etc/pxr/sensor/config/swift_tracker_online.json.cpt"),
    ("/system/etc/pxr/sensor/config/swift_tracker_online_b.json.cpt", "etc/pxr/sensor/config/swift_tracker_online_b.json.cpt"),
    ("/system/etc/pxr/sensor/config/phx_controller_online.json.cpt",  "etc/pxr/sensor/config/phx_controller_online.json.cpt"),
    ("/system/etc/pxr/sensor/p5p_idlist_swift/SwiftHashIDlist.csv",   "etc/pxr/sensor/p5p_idlist_swift/SwiftHashIDlist.csv"),
    ("/system/etc/pxr/sensor/p5p_idlist_phoenix/IDlist_L.csv",        "etc/pxr/sensor/p5p_idlist_phoenix/IDlist_L.csv"),
    ("/system/etc/pxr/sensor/p5p_idlist_phoenix/IDlist_R.csv",        "etc/pxr/sensor/p5p_idlist_phoenix/IDlist_R.csv"),
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--overpressure", type=pathlib.Path, required=True, help="Path to overpressure repo")
    ap.add_argument("--super-bin", type=pathlib.Path, required=True, help="Path to backup super.bin")
    ap.add_argument("--out", type=pathlib.Path, required=True, help="Output staging directory")
    args = ap.parse_args()

    sys.path.insert(0, str(args.overpressure.resolve()))
    from overpressure.assets import dump
    from overpressure.lp import LogicalPartition, partitions
    from overpressure.ext4 import Ext4

    args.out.mkdir(parents=True, exist_ok=True)
    total = 0
    with args.super_bin.open("rb") as f:
        parts = partitions(f)
        sys_name = "system_a" if parts.get("system_a") else "system"
        fs = Ext4(LogicalPartition(f, parts[sys_name]))
        for src, rel_dst in FILES_FROM_SYSTEM:
            dst = args.out / rel_dst
            dst.parent.mkdir(parents=True, exist_ok=True)
            dump(fs, src, dst)
            sz = dst.stat().st_size
            total += sz
            print(f"  OK {rel_dst} ({sz:,} B)")

    print(f"Extracted {len(FILES_FROM_SYSTEM)} files ({total / (1024 * 1024):.2f} MiB) into {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
