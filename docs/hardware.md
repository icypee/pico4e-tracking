# PICO 4 Pro / PICO 4 Enterprise Hardware Findings (Verified from PICO OS 5.13.8)

> Written by an AI from PICO OS's files. "Eye-safe" below means PICO's own limits as read from software: **nobody has measured
> the light.**

Every hardware detail below was extracted directly from PICO's official `5.13.8` (`b10102`) OTA
(`boot.img`, `dtbo.img`, and `vendor.img`) — no guessed pins, registers, or current limits.

---

## 1. Eye & Mouth Tracking Camera Subsystem: OmniVision OV680 Aggregator

On the PICO 4 Pro and PICO 4 Enterprise, the internal OV6211 IR eye and mouth sensors do **not**
connect individually to separate SM8250 CSIPHY ports. Instead, they connect through an
**OmniVision OV680** aggregator ASIC wired as stock **`qcom,cam-sensor5`** (`dtbo_14` `fragment@81`,
`/vendor/lib64/camera/com.qti.sensormodule.liteon_ov680.bin`, SHA-256
`1ae0848109dc01e0a2cb734f45732b6ba5895936687a65aa7ac80b56de286bf2`):

| Property | Exact Verified Value |
| --- | --- |
| Control Bus | `cam_cci1`, master 1 (`&cci1_i2c1`) |
| I2C Address | `0x6a` (8-bit) -> **`0x35`** (7-bit Linux DT `reg`) |
| Chip ID | Reg `0x6000` == `0x1e` (mask `0xff`) |
| MIPI CSI-2 PHY | **`CSIPHY 2`** (`&camss` `port@2`), 2 data lanes (`<0 1>`), clock lane `7` |
| Pixel Clock / Link Freq | `opPixelClk = 480,000,000 Hz`, RAW8 -> `link_freq = 960,000,000 Hz` |
| MCLK | `CAM_CC_MCLK6_CLK` (GPIO 100) @ **19.2 MHz** |
| Power Rails | `cam_vio = pm8150_l15` (1.80 V), `cam_vdig = pm8150a_l3` (1.20 V), `vreg_bob`, `TITAN_TOP_GDSC` |
| GPIOs | `RESET6 = GPIO 5`, `STANDBY6 = GPIO 37`, `CAM_FLASH = GPIO 78`, `CAM_VIO = GPIO 58` (shared with AW210XX 1.8V!) |
| Power-up Sequence | `reset=0 (1ms) -> standby=1 (2ms) -> vio_en/GPIO58=1 (2ms) -> vio=1.8V (1ms) -> vdig=1.2V (1ms) -> mclk6=19.2MHz (1ms) -> reset=1 (1ms) -> flash/GPIO78=1 (100ms)` |
| Output Modes (`RAW8 / Y8_1X8`) | **Mode 0:** `400×1600` (all cameras vertically stacked into 4× `400×400` tiles)<br>**Mode 1:** `400×800` (2 eye cameras)<br>**Mode 2:** `400×400` (1 face/mouth camera) |
| SCCB Pass-through | OV680 regs `0x6b20..0x6b24` tunnel register writes to downstream OV6211 broadcast slave `0xe0` (exposure `0x3501`/`0x3502`, gain `0x350b`, strobe `0x3208=0xa1/0xa0`). |

---

## 2. Snapdragon XR2 Extra IFE-Lite Pipelines

Base `overpressure/linux` (`phoenix/7.2`) enables 5 VFEs (`vfe0`, `vfe1`, `vfe_lite0..2`), which are
all consumed by the 4 OV7251 SLAM cameras (`VFE0..VFE3`) plus the IMX471 RGB camera (`VFE4`).

Stock `dtbo_14` `fragment@79` reveals two more hardware IFE-lite pairs on XR2:

| Pipeline | MMIO Base / Size | CSID IRQ | VFE IRQ | Used By |
| --- | --- | --- | --- | --- |
| `vfe_lite3` / `csid5` | `0x0acdf600` / `0x2200` | `GIC_SPI 451` (`0x1c3`) | `GIC_SPI 450` (`0x1c2`) | **OV680 (`CSIPHY2 -> CSID5 -> VFE5`)** |
| `vfe_lite4` / `csid6` | `0x0ace1800` / `0x2200` | `GIC_SPI 453` (`0x1c5`) | `GIC_SPI 452` (`0x1c4`) | Free / spare |

This lets eye + mouth tracking stream concurrently with 6DoF SLAM and RGB passthrough without contention.

---

## 3. Eye-Safe IR LED Illumination: Awinic AW210XX

From `dtbo_14` `fragment@82` and the stock kernel's `leds_aw210xx` driver:

| Property | Exact Verified Value |
| --- | --- |
| Bus & Address | `&i2c17` (`qupv3_se17_i2c`, `0x0088c000`, GPIO 52/53), addr **`0x20`** |
| Chip Family | Awinic AW21009 (`id=0x12`, 9 ch) / AW21012 (`0x22`, 12 ch) / AW21018 (`0x02`, 18 ch), read at reg `0x70` |
| Enable GPIOs | `enable-gpio = GPIO 55`, `enable-gpio-1V8 = GPIO 58` (modeled as shared fixed regulator `etft_1v8`) |
| Key Registers | `GCR=0x20`, `BR00L..17H=0x21..0x44`, `UPDATE=0x45`, `SL00..17=0x46..0x57`, `GCCR=0x58`, `UVCR=0x60`, `RESET/ID=0x70`, `GCFG=0x8B` |
| Stock Current Ceiling | `global_current = 0x66`, `aw210xx,imax = 0x1`, `aw210xx,brightness = 0x80` |

> **Eye-safety invariants in `drivers/leds/leds-pico4e-aw210xx.c`:**
> - Starts **OFF** at boot.
> - Hard-clamps `GCCR <= 0x66` in the kernel driver.
> - Enforces a **5-second kernel watchdog**: if userspace (`pico4e-etft-stream`) crashes or exits, the kernel powers the emitters off automatically.
> - `pico4e-etft-stream` also defaults to **on-demand IR**: emitters turn OFF whenever zero PC clients are connected.

---

## 4. LPDDR4X (`ddr7`) vs LPDDR5 (`ddr8`) & EDL Loaders

- PICO OS's `/vendor/bin/init.customize.config.sh` maps `/sys/hwinfo/lpddr_device_type == 7` -> `DDR4` and `8` -> `DDR5`. Note that some PICO 4 Enterprise units ship with DDR4 and others with DDR5.
- **EDL Firehose loaders:** DDR4 uses `prog_firehose_ddr.elf`; DDR5 uses `prog_firehose_lite.elf` (confirmed working for PICO 4 Pro & Enterprise in `chaixshot/more-picohaxx-tool`).
- **LPDDR5 GPU bus OPP table** (from `boot_dtb_03` `qcom,gpu-bus-table-1`, included in `sm8250-pico4-phoenix-ddr5.dtsi`):
  - 670 / 587 MHz: `10,687,500 kBps` (level 11)
  - 525 / 490 / 441.6 / 400 MHz: `6,074,218 kBps` (level 8)
  - 305 MHz: `1,761,718 kBps` (level 3)
