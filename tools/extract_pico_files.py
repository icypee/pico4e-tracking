#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Take PICO's files for eye, face and body tracking from your own headset's backup. Never share what it writes.

extract_pico_files.py OVERPRESSURE BACKUP OUT

OVERPRESSURE  a checkout of overpressure/overpressure with the phoenix plugin in devices/phoenix
BACKUP        the backup its installer made (backup/phoenix/stock)
OUT           a folder outside any repository. It gets:
              native/  eye and face tracking     -> /var/lib/pico4e/native on the headset
              swift/   body tracking             -> /var/lib/pico4e/swift
              bionic/  Android's libc and libdl, to build against (the BIONIC folder)
              camera/  the camera module, for extract_etft_modes.py
"""
import sys
from pathlib import Path

SWIFT = """
lib64/libpico_controller_tracking.pxr.so lib64/libAlgSwiftBodyPose.so lib64/libbytenn.so
etc/AlgSwift/s2/cpu/e2e_0_5/model/20241216_initpose_5IMU_P1.bytenn
etc/AlgSwift/s2/cpu/e2e_0_6/model/20241220_initpose_6IMU_P1.bytenn
etc/AlgSwift/s2/cpu/e2e_1_5/model/20241216_initpose_5IMU_P0.bytenn
etc/AlgSwift/s2/cpu/e2e_1_6/model/20241220_initpose_6IMU_P0.bytenn
etc/AlgSwift/s2/cpu/foot/model/0822_Foot_LSTM_40hz_lightweight.bytenn
etc/pxr/sensor/config/swift_body_online.json.cpt etc/pxr/sensor/config/swift_body_online_b.json.cpt
etc/pxr/sensor/config/swift_tracker_online.json.cpt etc/pxr/sensor/config/swift_tracker_online_b.json.cpt
etc/pxr/sensor/config/phx_controller_online.json.cpt
etc/pxr/sensor/p5p_idlist_swift/SwiftHashIDlist.csv
etc/pxr/sensor/p5p_idlist_phoenix/IDlist_L.csv etc/pxr/sensor/p5p_idlist_phoenix/IDlist_R.csv
""".split()
CAMERA = "com.qti.sensormodule.liteon_ov680.bin"


def main() -> None:
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    overpressure, backup, out = (Path(a).resolve() for a in sys.argv[1:])
    sys.path.insert(0, str(overpressure))
    from devices.phoenix.tooling.stock import assets

    def save(image, source: str, target: str) -> None:
        data = image.read(source)
        (out / target).parent.mkdir(parents=True, exist_ok=True)
        (out / target).write_bytes(data)
        print(f"{len(data):>10,}  {target}")

    with assets.backup_folder(backup) as stock:
        system, vendor = stock.ext4("system.img"), stock.ext4("vendor.img")
        for name in ("libpxreyetracking.phoenix.so", "libhvx.so"):
            save(system, f"/system/lib64/{name}", f"native/{name}")
        models = "/system/etc/pxr/avatar"
        for name in sorted(system.listdir(models)):
            if name not in (".", "..") and not system.lookup(f"{models}/{name}").is_dir:
                save(system, f"{models}/{name}", f"native/avatar/{name}")
        for name in SWIFT:
            save(system, f"/system/{name}", f"swift/{name}")
        for name in ("libc.so", "libdl.so"):
            save(system, f"/system/lib64/bootstrap/{name}", f"bionic/{name}")
        save(vendor, f"/lib64/camera/{CAMERA}", f"camera/{CAMERA}")


main()
