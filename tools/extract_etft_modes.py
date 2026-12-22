"""Extract the OV680 eye + mouth tracking register tables from PICO OS's
com.qti.sensormodule.liteon_ov680.bin into the firmware binary loaded by
drivers/media/i2c/pico4e-ov680.c (`qcom/sm8250/pico4/ov680-mode.bin`).

Follows the exact clean-room firmware-separation pattern of overpressure/phoenix's
imx471_mode.py: PICO's proprietary register tables stay out of the kernel and out of
git, and are extracted locally from the headset's own vendor backup or stock OTA.

Binary format (`OV680M1\0` header + 5 sections):
  Header (32 bytes, little-endian):
    0..7:   magic = b"OV680M1\0"
    8..11:  u32 init_count
    12..15: u32 mode0_count  (400x1600 stacked all-cameras mode)
    16..19: u32 stream_on_count
    20..23: u32 stream_off_count
    24..27: u32 strobe_on_count
    28..31: u32 strobe_off_count
  Followed immediately by packed 5-byte records for each section in order:
    struct ov680_reg_write {
        be16 reg;       // 16-bit register address
        u8   val;       // 8-bit register value
        le16 delay_ms;  // post-write delay in milliseconds (0..1000)
    } (5 bytes each)

Usage:
  python tools/extract_etft_modes.py path/to/com.qti.sensormodule.liteon_ov680.bin out/ov680-mode.bin
"""

from __future__ import annotations

import hashlib
import struct
import sys
from pathlib import Path

QTI_MAGIC = b"QTI Chromatix Header\0"
OUT_MAGIC = b"OV680M1\0"
KNOWN_SHA256 = {
    "1ae0848109dc01e0a2cb734f45732b6ba5895936687a65aa7ac80b56de286bf2",  # PICO OS 5.13.8 liteon_ov680
}

NODE_SIZE = 72
RESOLUTION_SIZE = 304
RECORD_SIZE = 80
STREAM_SIZE = 64
ADDR_16BIT, DATA_8BIT, OP_WRITE = 2, 1, 0


def parse_nodes(data: bytes) -> dict[int, tuple[str, bytes]]:
    if not data.startswith(QTI_MAGIC) or len(data) < 160:
        raise ValueError("Not a QTI Chromatix sensor module file")
    expected_len = struct.unpack_from("<I", data, 28)[0]
    if expected_len != len(data):
        raise ValueError(f"Size mismatch: header={expected_len}, actual={len(data)}")
    table_off, sec_count = struct.unpack_from("<II", data, 152)
    if sec_count < 2:
        raise ValueError("Invalid section count")
    sections = [struct.unpack_from("<QQQ", data, table_off + i * 24) for i in range(2)]
    (_, sym_off, sym_sz), (_, blob_off, blob_sz) = sections
    if sym_sz % NODE_SIZE != 0:
        raise ValueError("Unaligned symbol table")
    out: dict[int, tuple[str, bytes]] = {}
    for off in range(sym_off, sym_off + sym_sz, NODE_SIZE):
        nid = struct.unpack_from("<Q", data, off)[0]
        name = data[off + 8 : off + 40].split(b"\0")[0].decode("latin-1")
        _, _, noff, nsize = struct.unpack_from("<4Q", data, off + 40)
        if noff + nsize > blob_sz:
            raise ValueError(f"Node {name!r} out of bounds")
        out[nid] = (name, data[blob_off + noff : blob_off + noff + nsize])
    return out


def decode_reg_setting(tbl: dict[int, tuple[str, bytes]], nid: int, *, skip_sentinels: bool = True) -> list[tuple[int, int, int]]:
    if nid not in tbl or tbl[nid][0] != "regSetting":
        raise ValueError(f"Node {nid} is not a regSetting table")
    raw = tbl[nid][1]
    if len(raw) % RECORD_SIZE != 0:
        raise ValueError(f"Unaligned regSetting node {nid}")
    writes: list[tuple[int, int, int]] = []
    for off in range(0, len(raw), RECORD_SIZE):
        slave, _, reg, values, val_nid, addr_t, data_t, op, delays, dly_nid = struct.unpack_from("<10Q", raw, off)
        if (slave, values, addr_t, data_t, op, delays) != (0, 1, ADDR_16BIT, DATA_8BIT, OP_WRITE, 1):
            raise ValueError(f"Unsupported record format at node {nid} index {off // RECORD_SIZE}")
        val = struct.unpack("<Q", tbl[val_nid][1])[0]
        dly = struct.unpack("<Q", tbl[dly_nid][1])[0]
        if reg > 0xFFFF or val > 0xFF or dly > 1000:
            raise ValueError(f"Out-of-range write reg=0x{reg:x} val=0x{val:x} dly={dly}")
        # PICO's OV680 mode tables terminate with sentinel 0xFFFF=0xFF or 0xEEEE=0xEE
        if skip_sentinels and reg in (0xFFFF, 0xEEEE):
            continue
        writes.append((reg, val, dly))
    return writes


def extract_ov680_firmware(data: bytes, *, allow_unknown_hash: bool = False, target_fps: int = 30) -> tuple[bytes, dict[str, int]]:
    digest = hashlib.sha256(data).hexdigest()
    if not allow_unknown_hash and digest not in KNOWN_SHA256:
        raise ValueError(f"Unknown liteon_ov680.bin SHA-256: {digest} (pass --allow-unknown to override)")

    fps_vts = {30: 0x06D8, 60: 0x036C, 90: 0x0248}
    if target_fps not in fps_vts:
        raise ValueError(f"Unsupported target_fps={target_fps}; choose from {sorted(fps_vts)}")

    tbl = parse_nodes(data)
    _, sdd = tbl[1]
    q = struct.unpack_from(f"<{len(sdd) // 8}Q", sdd, 0)

    # Verify sensor name & slave addr & chip ID
    sensor_name = tbl[q[4]][1].split(b"\0")[0].decode("latin-1")
    if sensor_name != "ov680":
        raise ValueError(f"Expected sensorName 'ov680', got {sensor_name!r}")
    if q[5] != 0x6A or q[8] != 0x6000 or q[9] != 0x1E:
        raise ValueError(f"Unexpected OV680 identity: slave=0x{q[5]:x} idReg=0x{q[8]:x} idVal=0x{q[9]:x}")

    # Locate initSettings, streamOn, streamOff, strobeModeData
    init_wrapper = tbl[q[74]][1]
    init_reg_nid = struct.unpack_from("<Q", init_wrapper, 16)[0]
    if init_reg_nid not in tbl or tbl[init_reg_nid][0] != "regSetting":
        # Fallback: scan wrapper u64s for regSetting
        init_reg_nid = next(v for v in struct.unpack_from(f"<{len(init_wrapper)//8}Q", init_wrapper, 0) if v in tbl and tbl[v][0] == "regSetting")

    stream_on_nid = q[62]   # node 437
    stream_off_nid = q[64]  # node 486

    strobe_wrapper = tbl[q[78]][1]
    strobe_nids = [v for v in struct.unpack_from(f"<{len(strobe_wrapper)//8}Q", strobe_wrapper, 0) if v in tbl and tbl[v][0] == "regSetting"]
    if len(strobe_nids) < 2:
        raise ValueError("Expected 2 strobeModeData regSetting tables")

    # Locate Mode 0 (400x1600, 8-bit RAW8)
    res_node = next(nid for nid, (nm, _) in tbl.items() if nm == "resolutionData")
    rraw = tbl[res_node][1]
    mode0_nid = None
    for off in range(0, len(rraw), RESOLUTION_SIZE):
        rf = struct.unpack_from("<38Q", rraw, off)
        stream = tbl[rf[2]][1]
        _, dt, _, _, w, h, bpp, _ = struct.unpack_from("<8Q", stream, 0)
        if (w, h, bpp, dt) == (400, 1600, 8, 0x2A):
            mode0_nid = rf[21]
            break
    if mode0_nid is None:
        raise ValueError("Could not locate 400x1600 8-bit mode in resolutionData")

    sections = {
        "init": decode_reg_setting(tbl, init_reg_nid),
        "mode0": decode_reg_setting(tbl, mode0_nid),
        "stream_on": decode_reg_setting(tbl, stream_on_nid),
        "stream_off": decode_reg_setting(tbl, stream_off_nid),
        "strobe_on": decode_reg_setting(tbl, strobe_nids[0]),
        "strobe_off": decode_reg_setting(tbl, strobe_nids[1]),
    }

    if target_fps != 30:
        vts = fps_vts[target_fps]
        vts_hi, vts_lo = (vts >> 8) & 0xFF, vts & 0xFF
        patched = 0
        new_init = []
        for reg, val, dly in sections["init"]:
            if reg == 0x834D and val == 0x06:
                new_init.append((reg, vts_hi, dly))
                patched += 1
            elif reg == 0x8350 and val == 0xD8:
                new_init.append((reg, vts_lo, dly))
                patched += 1
            else:
                new_init.append((reg, val, dly))
        if patched != 2:
            raise ValueError(f"Expected 2 VTS bytes in OV680 init table, patched {patched}")
        sections["init"] = new_init

    header = OUT_MAGIC + struct.pack(
        "<6I",
        len(sections["init"]),
        len(sections["mode0"]),
        len(sections["stream_on"]),
        len(sections["stream_off"]),
        len(sections["strobe_on"]),
        len(sections["strobe_off"]),
    )
    payload = bytearray(header)
    for key in ("init", "mode0", "stream_on", "stream_off", "strobe_on", "strobe_off"):
        for reg, val, dly in sections[key]:
            payload.extend(struct.pack(">HB", reg, val))
            payload.extend(struct.pack("<H", dly))

    counts = {k: len(v) for k, v in sections.items()}
    return bytes(payload), counts


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    allow_unknown = "--allow-unknown" in args
    target_fps = 30
    pos = []
    i = 0
    while i < len(args):
        if args[i] == "--allow-unknown":
            i += 1
        elif args[i] == "--fps" and i + 1 < len(args):
            target_fps = int(args[i + 1])
            i += 2
        else:
            pos.append(args[i])
            i += 1
    if len(pos) != 2:
        print("usage: python extract_etft_modes.py [--allow-unknown] [--fps 30|60|90] com.qti.sensormodule.liteon_ov680.bin ov680-mode.bin", file=sys.stderr)
        return 2
    src, dst = Path(pos[0]), Path(pos[1])
    blob, counts = extract_ov680_firmware(src.read_bytes(), allow_unknown_hash=allow_unknown, target_fps=target_fps)
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_bytes(blob)
    print(f"Wrote {dst} ({len(blob):,} bytes, target_fps={target_fps}): {counts}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
