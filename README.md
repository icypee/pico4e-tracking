# Eye, face and body tracking for the PICO 4 Enterprise on overpressure

Most of what I changed to get my PICO 4 Enterprise working with [overpressure](https://github.com/overpressure)'s SteamOS. Not an
official part of that project.

**About me:** I'm not a programmer. I had a lot of AI usage to spare and wanted to put it to good use, so AI assistants
(Gemini and Claude) wrote this. I can't help much with questions about the code or with changes to it, but I can try things on
my headset. Take whatever is useful.

## Can I use this?

**Not easily yet.** It is for people who can build Linux software and know how to recover a headset that doesn't start. They can
begin with the [developer guide](docs/developer-guide.md). If that's not you, please wait: a mistake can leave your headset
unusable. An easy version needs overpressure to support the PICO 4 Enterprise first. Press **Watch** on this page to hear about
changes.

**Used with:** one PICO 4 Enterprise, three PICO Motion Trackers, a Windows PC with an NVIDIA graphics card, Steam Link over
Wi-Fi, and VRChat.

## What is in here

| Folder | What | How far it is |
| --- | --- | --- |
| `steam-link/` | Steam Link's client no longer locks up when a decoder flush takes a finished buffer | Used for two VRChat sessions (18 and 29 minutes) without a drop. Not yet seen stepping in |
| `body/` | Full body tracking with three PICO Motion Trackers, through PICO's own Swift library | Used in VRChat: standing, sitting, lying down. This version is new, about 9 minutes so far |
| `face/` | Eye and face tracking from the built-in cameras, sent to VRChat | Used in VRChat. **This copy** adds fixes for rare faults that only ran in tests on a PC |
| `kernel/` | Drivers for the eye and mouth camera and its infrared light | Used on my headset |
| `install/` | Lets the installer accept the Enterprise | Used on my headset |
| `settings/` | Face and body tracking pages for Overpressure Settings, and calibration with beeps | Used on my headset. New texts are in English only |
| `tools/` | A check of the headset, and scripts that take PICO's files from your own backup | The scripts were tested on my own backup |
| `wifi/` | A report: Wi-Fi stops for a moment every five minutes | Not fixed here |

One headset, one person. Nobody who knows this hardware has reviewed it.

## Read this first

- **Infrared light near your eyes.** The driver limits the light and turns it off after 5 seconds without a sign of life, but
  the limits (32 for the eyes, 102 for the mouth, of 255) come from software, and the light was never measured.
  Have someone who knows eye safety check it before you rely on it.
- **This is not an installer.** It is source code for people who can build it. A mistake in the kernel or the installer can
  leave a headset that doesn't start.
- **No PICO files are in here.** Body and eye tracking need libraries and models from PICO OS. `tools/extract_pico_files.py`
  takes them from your own headset's backup.

## Build

`body/build.sh` and `face/build.sh` build with Arm's GNU toolchain 13.3 and run the tests on a PC. `BIONIC` must name a folder
with Android's `libc.so` and `libdl.so` (arm64), which `tools/extract_pico_files.py` takes
from your backup. On the PC, the body poses are received by PICO-Motion-Bridge 1.3.1, a separate program; `body/src/pico4_body_protocol.h` follows its format (MIT).

## Calibrating body tracking

1. Wear one tracker on the front of your waist and one on each ankle, over tight clothing.
2. Open **Overpressure Settings**, then **Body tracking**, and press **Calibrate**.
3. One beep: look forward and hold still.
4. Two rising beeps: look down at your trackers.
5. Three rising beeps: done. Falling beeps: it is trying again, or it failed.

## Known problems

- **USB streaming:** I haven't tested USB myself, only through Claude, so I can't verify much of it. That test sent data over a
  USB 2 cable for 23 minutes and lost nothing. Nobody has tried a real Steam Link stream over the cable.
- The pointer in the PC's SteamVR dashboard is off with these controllers. I couldn't figure it out.
- Body tracking calibration can fail while the controllers are in view of the cameras. Put them away or try again.
- Swift, PICO's library, sometimes loses the body's direction. `body/src/jump_fix.h` catches large sudden turns, not small ones.

## License

MIT ([LICENSE](LICENSE)), except:

- `kernel/`: GPL-2.0, like the Linux kernel.
- `steam-link/` and `settings/`: changes to [overpressure/packages](https://github.com/overpressure/packages), under BSL-1.0 like
  the packages they change.
- `install/`: changes to [overpressure/phoenix](https://github.com/overpressure/phoenix) and
  [overpressure/overpressure](https://github.com/overpressure/overpressure), under their Unlicense.

Work by others: [THIRD-PARTY.md](THIRD-PARTY.md).
