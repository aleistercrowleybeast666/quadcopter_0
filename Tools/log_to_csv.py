"""Decode a Nano V1 flight log into CSV. Uses only the Python standard library."""
import argparse
import binascii
import csv
import math
import os
import struct
import sys
import tempfile
from pathlib import Path

SCHEMAS = {
    1: ("imu", "<6f", ("gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
                       "acc_x_m_s2", "acc_y_m_s2", "acc_z_m_s2")),
    2: ("quaternion", "<4f", ("qw", "qx", "qy", "qz")),
    3: ("power", "<2f", ("voltage_v", "current_a")),
    4: ("event", "<I", ("fault_mask",)),
}
FIELDS = ["firmware", "hardware", "parameter_format", "type", "timestamp_us", "drops"]
FIELDS += [field for _, _, fields in SCHEMAS.values() for field in fields]
FIELDS += ["motor_index", "speed_sample_us", "speed_rad_s", "speed_confidence", "pwm_duty",
           "speed_source", "speed_valid"]
MOTOR_LAYOUT = struct.Struct("<QfffB")
SOURCES = ["none", "bemf", "ripple", "fusion", "model"]


def verify_crc(data, offset):
    expected = struct.unpack_from("<H", data, len(data) - 2)[0]
    if binascii.crc_hqx(data[:-2], 0xffff) != expected:
        raise ValueError(f"CRC mismatch at byte {offset}")


def decode(source, output, recover_tail=False):
    header = source.read(18)
    if len(header) != 18 or header[:4] != b"NVLG" or header[4] not in (1, 2) or header[5] != 18:
        raise ValueError("invalid file header or unsupported format")
    verify_crc(header, 0)
    major, minor, patch, hardware, parameter = struct.unpack_from("<5H", header, 6)
    writer = csv.DictWriter(output, FIELDS)
    writer.writeheader()
    offset = len(header)
    while prefix := source.read(16):
        if len(prefix) < 16:
            if recover_tail:
                return
            raise ValueError(f"incomplete record at byte {offset}")
        sync, kind, length, timestamp, drops = struct.unpack("<HBBQI", prefix)
        is_motor = header[4] >= 2 and kind == 5
        if sync != 0x524e or (kind not in SCHEMAS and not is_motor):
            raise ValueError(f"invalid record header at byte {offset}")
        expected_length = MOTOR_LAYOUT.size * 4 if is_motor else struct.calcsize(SCHEMAS[kind][1])
        if length != expected_length:
            raise ValueError(f"invalid record length at byte {offset}")
        tail = source.read(length + 2)
        if len(tail) != length + 2:
            if recover_tail:
                return
            raise ValueError(f"incomplete record at byte {offset}")
        verify_crc(prefix + tail, offset)
        common = dict(firmware=f"{major}.{minor}.{patch}", hardware=hardware,
                      parameter_format=parameter, timestamp_us=timestamp, drops=drops)
        if is_motor:
            for index, (sample, omega, confidence, duty, flags) in enumerate(MOTOR_LAYOUT.iter_unpack(tail[:-2])):
                source_id = flags & 0x7f
                valid = bool(flags & 0x80)
                if (source_id >= len(SOURCES) or not 0 <= duty <= 1 or
                    (valid and (source_id == 0 or sample > timestamp or not math.isfinite(omega)
                                or omega < 0 or not 0 <= confidence <= 1))):
                    raise ValueError(f"invalid motor channel at byte {offset}")
                writer.writerow(dict(**common, type="motor", motor_index=index, speed_sample_us=sample,
                                     speed_rad_s=omega if valid else "", speed_confidence=confidence if valid else "",
                                     pwm_duty=duty, speed_source=SOURCES[source_id], speed_valid=int(valid)))
        else:
            name, layout, fields = SCHEMAS[kind]
            values = struct.unpack_from(layout, tail)
            if not all(math.isfinite(v) for v in values):
                raise ValueError(f"invalid sample at byte {offset}")
            writer.writerow(dict(**common, type=name, **dict(zip(fields, values))))
        offset += len(prefix) + len(tail)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--recover-tail", action="store_true",
                        help="export complete records before an interrupted final write")
    args = parser.parse_args()
    if args.log.resolve() == args.csv.resolve():
        parser.error("input and output must have different paths")
    tmp = None
    try:
        with args.log.open("rb") as source, tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="", dir=args.csv.parent, delete=False
        ) as output:
            tmp = Path(output.name)
            decode(source, output, args.recover_tail)
        os.replace(tmp, args.csv)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


if __name__ == "__main__":
    sys.exit(main())
