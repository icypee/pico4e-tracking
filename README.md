# Eye, face and body tracking for the PICO 4 Enterprise on overpressure

Everything I changed to get my PICO 4 Enterprise working with [overpressure](https://github.com/overpressure)'s SteamOS. Not an
official part of that project.

**About me:** I'm not a programmer. I had a lot of AI usage to spare and wanted to put it to good use, so AI assistants
(Gemini and Claude) wrote this. I can't help much with questions about the code or with changes to it, but I can try things on
my headset. Take whatever is useful.

| Folder | What | How far it is |
| --- | --- | --- |
| `steam-link/` | Steam Link's client no longer locks up when a decoder flush takes a finished buffer | Used for two VRChat sessions (18 and 29 minutes) without a drop. Not yet seen stepping in |
| `body/` | Full body tracking with three PICO Motion Trackers, through PICO's own Swift library | Used in VRChat: standing, sitting, lying down. This version is new, about 9 minutes so far |
| `face/` | Eye and face tracking from the built-in cameras, sent to VRChat | Used in VRChat. **This copy** adds fixes for rare faults that only ran in tests on a PC |
| `kernel/` | Drivers for the eye and mouth camera and its infrared light | Used on my headset |
| `install/` | Lets the installer accept the Enterprise | Used on my headset |
| `settings/` | Face and body tracking pages for Overpressure Settings, and calibration with beeps | Used on my headset. New texts are in English only |
| `wifi/` | A report: Wi-Fi stops for a moment every five minutes | Not fixed here |

One headset, one person. Nobody who knows this hardware has reviewed it.

## Read this first

- **Infrared light near your eyes.** The driver limits the light and turns it off after 5 seconds without a sign of life, but
  the limits (32 for the eyes, 102 for the mouth, of 255) come from software, and the light was never measured.
  Have someone who knows eye safety check it before you rely on it.
- **This is not an installer.** It is source code for people who can build it. A mistake in the kernel or the installer can
  leave a headset that doesn't start.
- **No PICO files are in here.** Body and eye tracking need libraries and models from PICO OS. `body/scripts/extract_swift_assets.py`
  takes the ones for body tracking from your own headset's backup. The ones for eye tracking have no script yet.

## Build

`body/build.sh` and `face/build.sh` build with Arm's GNU toolchain 13.3 and run the tests on a PC. `BIONIC` must name a folder
with Android's `libc.so` and `libdl.so` (arm64). On the PC, the body poses are received by PICO-Motion-Bridge 1.3.1, a separate
program; `body/src/pico4_body_protocol.h` follows its format (MIT).

## Known problems

- The pointer in the PC's SteamVR dashboard is off with these controllers. I couldn't figure it out.
- Body tracking calibration can fail while the controllers are in view of the cameras. Put them away or try again.
- Swift, PICO's library, sometimes loses the body's direction. `body/src/jump_fix.h` catches large sudden turns, not small ones.

## License

MIT ([LICENSE](LICENSE)), except:

- `kernel/`: GPL-2.0, like the Linux kernel.
- `steam-link/` and `settings/`: changes to [overpressure/packages](https://github.com/overpressure/packages), under BSL-1.0 like
  the packages they change.
- `install/`: a change to [overpressure/phoenix](https://github.com/overpressure/phoenix), under its Unlicense.

Work by others: [THIRD-PARTY.md](THIRD-PARTY.md).
