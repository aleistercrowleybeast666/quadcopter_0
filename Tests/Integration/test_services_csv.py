"""Round-trip the C encoder through the released command-line decoder."""
import csv
import binascii
from pathlib import Path
import subprocess
import sys
import tempfile

test_exe, decoder = sys.argv[1:3]
with tempfile.TemporaryDirectory() as work:
    log = Path(work) / "flight.bin"
    output = Path(work) / "flight.csv"
    subprocess.run([test_exe, str(log)], check=True)
    command = [sys.executable, decoder, str(log), str(output)]
    subprocess.run(command, check=True)
    with output.open(encoding="utf-8", newline="") as source:
        rows = list(csv.DictReader(source))
    if len(rows) != 13 or rows[0]["voltage_v"] != "3.75" or rows[-1]["drops"] != "1":
        raise RuntimeError("wrong log samples or drops")
    if rows[0]["firmware"] != "1.2.3" or rows[1]["timestamp_us"] != "4700000001":
        raise RuntimeError("metadata or 64-bit timestamp mismatch")
    original = log.read_bytes()
    if ([row["speed_source"] for row in rows[-4:]] != ["bemf", "ripple", "fusion", "none"]
        or rows[-4]["speed_sample_us"] != "4700000004" or rows[-4]["speed_rad_s"] != "200.0"
        or rows[-4]["speed_confidence"] != "0.75" or rows[-4]["timestamp_us"] != "4700000005"
        or rows[-1]["speed_valid"] != "0" or rows[-1]["speed_rad_s"] or rows[-1]["pwm_duty"] != "0.125"):
        raise RuntimeError("motor diagnostic round-trip failed")
    legacy = bytearray(original[:-102])
    legacy[4] = 1
    legacy[16:18] = binascii.crc_hqx(legacy[:16], 0xffff).to_bytes(2, "little")
    log.write_bytes(legacy)
    subprocess.run(command, check=True)
    with output.open(encoding="utf-8", newline="") as source:
        if len(list(csv.DictReader(source))) != 9:
            raise RuntimeError("v1 log replay failed")
    log.write_bytes(original[:-1])
    if subprocess.run(command, capture_output=True).returncode == 0:
        raise RuntimeError("decoder accepted truncated final record")
    subprocess.run(command + ["--recover-tail"], check=True)
    with output.open(encoding="utf-8", newline="") as source:
        if len(list(csv.DictReader(source))) != 9:
            raise RuntimeError("wrong recovered prefix")
    log.write_bytes(original[:-1] + bytes([original[-1] ^ 1]))
    if subprocess.run(command + ["--recover-tail"], capture_output=True).returncode == 0:
        raise RuntimeError("decoder accepted CRC failure")
print("binary flight log to CSV, integrity and interrupted-tail tests passed")
