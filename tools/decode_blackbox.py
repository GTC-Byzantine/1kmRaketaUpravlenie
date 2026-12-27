#!/usr/bin/env python3
"""Decode STM32F407 1km sounding-rocket black-box LOGxxxx.BIN files to CSV.

Usage:
    python decode_blackbox.py LOG0000.BIN [output.csv]

The black-box file format consists of:
  - Optional 16-byte RKLG header:
      "RKLG" (4B) | fmt_ver (u8) | frame_ver (u8) | rec_size (u16 LE) |
      period_ms (u16 LE) | flags (u16 LE) | start_uptime_ms (u32 LE)
  - Sequential 73-byte LoRa Telemetry v2 frames:
      A5 5A | 02 | 01 | seq (u16 LE) | 40 | payload (64 B) | CRC-16/CCITT-FALSE (u16 LE)

Power-loss resilience: any truncated or corrupted bytes are skipped automatically
by resynchronizing on A5 5A and verifying CRC-16/CCITT-FALSE over bytes 2..70.
"""

import csv
import struct
import sys
from pathlib import Path

FRAME_SIZE = 73
HEADER_SIZE = 16
PAYLOAD_FMT = "<IHBBBBhhh hhh h hhh IhIh ii i H HH I".replace(" ", "")
assert struct.calcsize(PAYLOAD_FMT) == 64

CSV_COLUMNS = [
    "seq", "uptime_ms", "valid_hex",
    "imu_ok", "mag_ok", "ms5607_ok", "lps28_ok",
    "gps_pos_ok", "gps_alt_ok", "gps_spd_ok", "mic_ok",
    "rec_sw", "rec_state", "fix_quality", "satellites",
    "ax_g", "ay_g", "az_g",
    "gx_dps", "gy_dps", "gz_dps", "imu_temp_c",
    "mx_uT", "my_uT", "mz_uT",
    "ms5607_hpa", "ms5607_temp_c",
    "lps28_hpa", "lps28_temp_c",
    "lat_deg", "lon_deg", "gps_alt_m", "gps_spd_m_s",
    "mic_rms_pcm", "mic_peak_pcm", "radio_dropped",
]


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def decode_file(bin_path: Path, csv_path: Path) -> dict:
    raw = bin_path.read_bytes()
    pos = 0
    header_info = None

    if len(raw) >= HEADER_SIZE and raw[:4] == b"RKLG":
        fmt_ver, frame_ver, rec_size, period_ms, flags, start_ms = struct.unpack_from(
            "<BBHHHI", raw, 4
        )
        header_info = {
            "fmt_ver": fmt_ver,
            "frame_ver": frame_ver,
            "rec_size": rec_size,
            "period_ms": period_ms,
            "paired_wav": bool(flags & 1),
            "start_uptime_ms": start_ms,
        }
        pos = HEADER_SIZE

    rows = []
    skipped_bytes = 0
    crc_errors = 0
    seq_gaps = 0
    prev_seq = None

    while pos + FRAME_SIZE <= len(raw):
        if raw[pos] != 0xA5 or raw[pos + 1] != 0x5A:
            pos += 1
            skipped_bytes += 1
            continue
        ver = raw[pos + 2]
        ftype = raw[pos + 3]
        seq = struct.unpack_from("<H", raw, pos + 4)[0]
        plen = raw[pos + 6]
        if ver != 2 or ftype != 1 or plen != 64:
            pos += 1
            skipped_bytes += 1
            continue
        expected_crc = struct.unpack_from("<H", raw, pos + 71)[0]
        actual_crc = crc16_ccitt_false(raw[pos + 2 : pos + 71])
        if actual_crc != expected_crc:
            crc_errors += 1
            pos += 1
            skipped_bytes += 1
            continue

        fields = struct.unpack_from(PAYLOAD_FMT, raw, pos + 7)
        (
            uptime_ms, valid, rec_sw, rec_state, fix_q, sats,
            ax, ay, az, gx, gy, gz, imu_c,
            mx, my, mz,
            ms_pa, ms_c, lps_pa, lps_c,
            lat_e7, lon_e7, alt_cm, spd_cm_s,
            mic_rms, mic_peak, radio_drop,
        ) = fields

        if prev_seq is not None:
            delta = (seq - prev_seq) & 0xFFFF
            if delta > 1:
                seq_gaps += delta - 1
        prev_seq = seq

        rows.append([
            seq, uptime_ms, f"0x{valid:02X}",
            (valid >> 0) & 1, (valid >> 1) & 1, (valid >> 2) & 1, (valid >> 3) & 1,
            (valid >> 4) & 1, (valid >> 5) & 1, (valid >> 6) & 1, (valid >> 7) & 1,
            rec_sw, rec_state, fix_q, sats,
            f"{ax * 0.001:.3f}", f"{ay * 0.001:.3f}", f"{az * 0.001:.3f}",
            f"{gx * 0.1:.1f}", f"{gy * 0.1:.1f}", f"{gz * 0.1:.1f}", f"{imu_c * 0.01:.2f}",
            f"{mx * 0.1:.1f}", f"{my * 0.1:.1f}", f"{mz * 0.1:.1f}",
            f"{ms_pa * 0.01:.2f}", f"{ms_c * 0.01:.2f}",
            f"{lps_pa * 0.01:.2f}", f"{lps_c * 0.01:.2f}",
            f"{lat_e7 * 1e-7:.7f}", f"{lon_e7 * 1e-7:.7f}",
            f"{alt_cm * 0.01:.2f}", f"{spd_cm_s * 0.01:.2f}",
            mic_rms, mic_peak, radio_drop,
        ])
        pos += FRAME_SIZE

    trailing_bytes = len(raw) - pos
    with csv_path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_COLUMNS)
        writer.writerows(rows)

    return {
        "header": header_info,
        "frames": len(rows),
        "seq_gaps": seq_gaps,
        "crc_errors": crc_errors,
        "skipped_bytes": skipped_bytes,
        "trailing_bytes": trailing_bytes,
        "csv_path": str(csv_path),
    }


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print("Usage: python decode_blackbox.py <LOGxxxx.BIN> [output.csv]")
        return 2
    bin_path = Path(argv[1])
    csv_path = Path(argv[2]) if len(argv) >= 3 else bin_path.with_suffix(".csv")
    stats = decode_file(bin_path, csv_path)
    print(f"Input  : {bin_path}")
    print(f"Output : {stats['csv_path']}")
    if stats["header"]:
        h = stats["header"]
        print(
            f"Header : RKLG v{h['fmt_ver']} | frame v{h['frame_ver']} ({h['rec_size']} B) | "
            f"period={h['period_ms']} ms | paired_wav={h['paired_wav']} | start={h['start_uptime_ms']} ms"
        )
    print(
        f"Summary: frames={stats['frames']}, seq_gaps={stats['seq_gaps']}, "
        f"crc_errors={stats['crc_errors']}, skipped={stats['skipped_bytes']} B, "
        f"trailing_truncated={stats['trailing_bytes']} B"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
