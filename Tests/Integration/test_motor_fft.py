"""Cross-language capture, CRC, CSV, harmonic identification and calibration."""
import csv
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

tool = Path(__file__).resolve().parents[2] / "Tools" / "motor_fft.py"


def run(*args, success=True):
    result = subprocess.run([sys.executable, str(tool), *map(str, args)], text=True,
                            capture_output=True, check=False)
    assert (result.returncode == 0) == success, result.stderr
    return result.stdout


with TemporaryDirectory() as test_dir:
    root = Path(test_dir)
    src, csv_path = root / "test.nadc", root / "test.csv"
    subprocess.run([sys.argv[1], str(src)], check=True)
    run("export", src, csv_path)
    with csv_path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == 4096 and rows[0]["timestamp_us"] == "123456"
    assert rows[1]["timestamp_us"] == "123466" and rows[0]["current_m1_adc"] == "2000"
    assert abs(float(rows[0]["current_m1_a"])) < 1e-6 and rows[0]["vsw_m1_v"] == ""
    motors = json.loads(run("analyze", src, "--known-rpm", 15000))["motors"]
    assert abs(motors["1"]["ripple_hz"] - 1250) < 5 and "rpm" not in motors["1"]
    assert abs(motors["1"]["estimated_pulses_per_revolution"] - 5) < 0.03
    assert any(h["order"] == 2 for h in motors["1"]["harmonics"])
    assert abs(motors["2"]["ripple_hz"] - 1800) < 5
    assert not motors["3"]["valid"] and not motors["4"]["valid"]
    calibrated = json.loads(run("analyze", src, "--motor", 1, "--pulses-per-rev", 5,
                                "--initial-hz", 1250))["motors"]["1"]
    assert abs(calibrated["rpm"] - 15000) < 60
    assert not json.loads(run("analyze", src, "--motor", 1, "--initial-hz", 8000))["motors"]["1"]["valid"]
    data = bytearray(src.read_bytes())
    src.write_bytes(data[:-1])
    before = csv_path.read_bytes()
    run("export", src, csv_path, success=False)
    assert csv_path.read_bytes() == before
    data[-3] ^= 1
    src.write_bytes(data)
    run("analyze", src, success=False)
