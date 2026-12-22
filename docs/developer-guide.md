# Developer guide

How my PICO 4 Enterprise was set up, in order. Written by an AI from the logs and files of that work. **Nobody has followed it
from start to finish on another headset**, so expect gaps, and please report them.

**The risk is yours.** Unlocking wipes the headset, and a mistake can leave it unable to start. Don't begin without a full backup
that you have checked, and without knowing how to restore it. Read overpressure's own documents first:
[phoenix](https://github.com/overpressure/phoenix) and [overpressure](https://github.com/overpressure/overpressure).

Mine has DDR5 memory, the `sharp_ls026b3sa` display and PICO OS 5.13.7 global. Others can differ.

## 1. Check the headset (changes nothing)

`tools/probe_pico4e.ps1` reads the model, memory type, display and camera over ADB; parts of it need root. A display other than
`sharp_ls026b3sa` is not supported by phoenix's kernel. Look through the report for anything private before you share it.

## 2. Get the sources

| Repository | At | Apply |
| --- | --- | --- |
| `overpressure/overpressure` | `4c46238` | `install/overpressure-lite-loader.patch` |
| `overpressure/phoenix`, in overpressure's `devices/phoenix` | `1694503` | `install/0001-*.patch` |
| `overpressure/linux`, branch `phoenix/7.2` | `dc26a086d974` | done by `kernel/build-kernel.sh` |

A headset with DDR5 needs the "lite" Firehose loader, `prog_firehose_lite.elf`, for its backup and for a rescue. It is not
included here; [more-picohaxx-tool](https://github.com/chaixshot/more-picohaxx-tool) has it. The first patch makes overpressure
work with it.

## 3. Back up, unlock and install

Follow phoenix's own documents for the backup and the unlock. Then, with the kernel from this project:

1. `kernel/build-kernel.sh TREE OUT` (`DDR5=0` for DDR4).
2. Put its `Image.gz` and `sm8250-pico4-phoenix.dtb` in overpressure's `out/kernel/`.
3. `overpressure --device phoenix dev boot-image` makes `out/kernel/valve-boot.img`.
4. `overpressure --device phoenix dev recovery`, then
   `overpressure --device phoenix dev install --format-data --boot out/kernel/valve-boot.img`. **`--format-data` erases the
   headset's data.**

Don't install official updates afterwards: they would replace this kernel.

## 4. Take PICO's files from your own backup

```sh
python tools/extract_pico_files.py OVERPRESSURE OVERPRESSURE/backup/phoenix/stock FILES
python tools/extract_etft_modes.py FILES/camera/com.qti.sensormodule.liteon_ov680.bin FILES/ov680-mode.bin --fps 60
```

They belong to PICO: keep them to yourself, and never commit them.

## 5. Build

Install Arm's GNU toolchain 13.3 (x86_64 to `aarch64-none-linux-gnu`) in `~/pico4e-build/toolchain/`, then:

```sh
BIONIC=FILES/bionic bash body/build.sh
BIONIC=FILES/bionic bash face/build.sh
```

## 6. Copy to the headset

| From | To |
| --- | --- |
| `FILES/ov680-mode.bin` | `/usr/lib/firmware/qcom/sm8250/pico4/ov680-mode.bin` (`/usr` is read-only: `steamos-readonly disable`, then `enable`). I keep the file in `/var/lib/pico4-stock/` under the same path and link to it. Restart afterwards |
| `FILES/native/` | `/var/lib/pico4e/native/` |
| `face/out/pico4e-eyeface-worker`, `libpico4e-snpe-shim.so` | `/var/lib/pico4e/native/` |
| `face/out/pico4e-eyefaced` | `/var/lib/pico4e/` |
| `face/src/launch.sh` | `/var/lib/pico4e/pico4e-eyeface-launch` |
| `FILES/swift/` | `/var/lib/pico4e/swift/` |
| `body/out/pico4e-body-worker` | `/var/lib/pico4e/swift/bin/` |
| `body/out/pico4e-bodyd`, `body/scripts/pico4e-body-launch` | `/var/lib/pico4e/` |
| `body/out/driver_monado.so` | `/var/lib/pico4e/steamvr-monado/bin/linuxarm64/` |
| both `systemd/*.service` | `/etc/systemd/system/`, then `systemctl enable --now` |

The programs and the two launch scripts must be executable.

**The driver.** `driver_monado.so` here loads the system's own one and copies what body tracking needs from it. To make SteamVR
use it:

1. Copy `/usr/share/steamvr-monado/driver.vrdrivermanifest` to `/var/lib/pico4e/steamvr-monado/`, and link
   `/usr/share/steamvr-monado/resources` there as `resources`.
2. Back up `/home/steamos/.config/openvr/openvrpaths.vrpath`. In it, set `external_drivers` to
   `["/var/lib/pico4e/steamvr-monado"]`. The file must still belong to `steamos`.
3. `systemctl restart pico4-session`. If VR doesn't come back, restore the backup and restart it again.

`settings/` and `steam-link/` hold patches for [overpressure/packages](https://github.com/overpressure/packages) at `a788671`.

## 7. The PC

- Body: PICO-Motion-Bridge 1.3.1's SteamVR driver, which shows the trackers to SteamVR.
- Face: VRCFaceTracking, for VRChat.

Then calibrate as the [front page](../README.md#calibrating-body-tracking) says.

## Not written down yet

- Small system settings for smoother streaming on my headset (thread priorities, Wi-Fi scanning).
- How an update of overpressure treats these files.
