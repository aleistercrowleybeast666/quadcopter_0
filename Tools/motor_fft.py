"""Export a Nano V1 ADC burst or identify commutation ripple in motor current."""
import argparse
import binascii
import cmath
import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import statistics
import struct
import tempfile

NAMES = ([f"vsw_m{i}" for i in range(1, 5)] +
         [f"current_m{i}" for i in range(1, 5)] + ["vbat", "current_total"])
UNITS = ["v"] * 4 + ["a"] * 4 + ["v", "a"]
HEADER = struct.Struct("<4sBBHIIQ20fH")


def check_crc(data):
    if binascii.crc_hqx(data[:-2], 0xFFFF) != int.from_bytes(data[-2:], "little"):
        raise ValueError("CRC mismatch")


@dataclass
class Capture:
    bits: int
    mask: int
    rate: int
    pwm: int
    start_us: int
    scales: list

    @classmethod
    def read(cls, file):
        data = file.read(HEADER.size)
        if len(data) != HEADER.size:
            raise ValueError("truncated ADC header")
        check_crc(data)
        magic, version, bits, mask, rate, pwm, start_us, *tail = HEADER.unpack(data)
        if magic != b"NADC" or version != 1 or not 1 <= bits <= 16 or not 0 < mask < 1024 or not rate:
            raise ValueError("invalid ADC header")
        if not all(math.isfinite(x) for x in tail[:-1]):
            raise ValueError("non-finite ADC scale")
        return cls(bits, mask, rate, pwm, start_us, list(zip(tail[:20:2], tail[1:20:2])))

    def samples(self, file):
        channels = [i for i in range(10) if self.mask & (1 << i)]
        layout = struct.Struct("<IHH" + "H" * (len(channels) + 1))
        last = -1
        while data := file.read(layout.size):
            if len(data) != layout.size:
                raise ValueError("truncated ADC sample")
            check_crc(data)
            index, valid, windows, *values = layout.unpack(data)
            if (index <= last or valid & ~self.mask or windows & ~(valid & 15)
                    or any(v >= (1 << self.bits) for v in values[:-1])):
                raise ValueError("invalid ADC sequence, mask or code")
            last = index
            yield index, valid, windows, dict(zip(channels, values[:-1]))


def export(args):
    if args.input.resolve() == args.output.resolve():
        raise ValueError("choose a CSV path distinct from the input")
    temp = None
    try:
        with args.input.open("rb") as file:
            capture = Capture.read(file)
            with tempfile.NamedTemporaryFile("w", delete=False, newline="", encoding="utf-8",
                                             dir=args.output.parent) as dest:
                temp = Path(dest.name)
                writer = csv.writer(dest)
                physical = [f"{name}_{unit}" for name, unit in zip(NAMES, UNITS)]
                writer.writerow(["trigger_index", "timestamp_us", "valid_mask", "bemf_window_mask"] +
                                [f"{name}_adc" for name in NAMES] + physical)
                for index, valid, windows, values in capture.samples(file):
                    counts = [values.get(i, "") for i in range(10)]
                    si = [""] * 10
                    for i, raw in values.items():
                        gain, offset = capture.scales[i]
                        if valid & (1 << i) and gain:
                            si[i] = raw * gain + offset
                    # Integer arithmetic preserves large monotonic timestamps.
                    timestamp = capture.start_us + (index * 1_000_000 // capture.rate)
                    writer.writerow([index, timestamp, valid, windows] + counts + si)
        os.replace(temp, args.output)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def magnitude_fft(samples):
    """Iterative radix-2 FFT, Hann window and coherent-gain correction."""
    n = len(samples)
    mean = statistics.fmean(samples)
    window = [0.5 - 0.5 * math.cos(math.tau * i / (n - 1)) for i in range(n)]
    data = [(x - mean) * w for x, w in zip(samples, window)]
    j = 0
    for i in range(1, n):
        bit = n // 2
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            data[i], data[j] = data[j], data[i]
    span = 2
    while span <= n:
        half = span // 2
        step = cmath.exp(-1j * math.tau / span)
        for start in range(0, n, span):
            factor = 1
            for i in range(start, start + half):
                even = data[i]
                odd = data[i + half] * factor
                data[i], data[i + half] = even + odd, even - odd
                factor *= step
        span *= 2
    scale = 2 / sum(window)
    return [abs(x) * scale for x in data[:n // 2 + 1]]


def estimate(samples, capture, args):
    spectrum = magnitude_fft(samples)
    width = capture.rate / len(samples)
    upper = min(args.max_hz, capture.rate / 2)
    if not args.min_hz < upper:
        raise ValueError("empty frequency band below Nyquist")
    carriers = []
    for order in range(1, 9):
        alias = (order * capture.pwm) % capture.rate
        alias = min(alias, capture.rate - alias)
        if alias:
            carriers.append(alias)
    guard = max(2.5 * width, args.pwm_guard_hz)
    bins = [i for i in range(1, len(spectrum) - 1)
            if args.min_hz <= i * width <= upper and
            all(abs(i * width - c) > guard for c in carriers)]
    if not bins:
        raise ValueError("frequency band masked by PWM or outside FFT bins")
    floor = statistics.median(spectrum[i] for i in bins)
    threshold = max(1e-9, floor * 6, max(spectrum[i] for i in bins) * 0.005)
    peaks = []
    for i in bins:
        left, peak, right = spectrum[i - 1:i + 2]
        if peak > threshold and peak > left and peak >= right:
            delta = 0.5 * (left - right) / (left - 2 * peak + right)
            peaks.append(((i + delta) * width, peak))
    # Restrict work on high-noise spectra while retaining secondary harmonics.
    peaks.sort(key=lambda p: p[1], reverse=True)
    peaks = peaks[:32]
    fits = []
    for frequency, amplitude in peaks:
        if args.initial_hz and abs(frequency - args.initial_hz) > args.initial_hz * 0.30:
            continue
        matches = []
        for order in (2, 3, 4):
            match = next((p for p in peaks if abs(p[0] - order * frequency) < 2 * width), None)
            if match:
                matches.append((order, match))
        score = amplitude + sum(p[1] for _, p in matches)
        fits.append((score, frequency, amplitude, matches))
    if not fits:
        return {"valid": False, "reason": "no resolved line in search band"}
    _, frequency, amplitude, matches = max(fits)
    report = {"valid": True, "ripple_hz": frequency, "bin_width_hz": width,
              "peak_adc_counts": amplitude,
              "harmonics": [{"order": o, "hz": p[0]} for o, p in matches],
              "peaks_hz": [p[0] for p in peaks[:8]]}
    if args.known_rpm:
        report["estimated_pulses_per_revolution"] = frequency * 60 / args.known_rpm
    if args.pulses_per_rev:
        report["rpm"] = frequency * 60 / args.pulses_per_rev
    return report


def analyze(args):
    if args.window < 32 or args.window > 262144 or args.window & (args.window - 1):
        raise ValueError("window must be a power of two, 32..262144")
    if args.start_index < 0 or args.min_hz < 0 or args.pwm_guard_hz < 0:
        raise ValueError("negative sample index, frequency or guard")
    if any(x is not None and (not math.isfinite(x) or x <= 0)
           for x in (args.initial_hz, args.pulses_per_rev, args.known_rpm)):
        raise ValueError("initial frequency and calibration values must be finite and positive")
    with args.input.open("rb") as file:
        capture = Capture.read(file)
        motors = list(dict.fromkeys(args.motor or [m for m in range(1, 5)
                                                   if capture.mask & (1 << (m + 3))]))
        if not motors:
            raise ValueError("capture has no independent motor current")
        samples = {m: [] for m in motors}
        starts = {}
        last = None
        for index, valid, _, values in capture.samples(file):
            if index < args.start_index:
                continue
            for motor, data in samples.items():
                if len(data) == args.window:
                    continue
                channel = motor + 3
                if last != index - 1 or not valid & (1 << channel):
                    data.clear()
                if valid & (1 << channel):
                    if not data:
                        starts[motor] = index
                    data.append(values[channel])
            last = index
    result = {}
    for motor, data in samples.items():
        if len(data) == args.window:
            result[motor] = estimate(data, capture, args)
            result[motor]["start_index"] = starts[motor]
        else:
            result[motor] = {"valid": False, "reason": "no contiguous valid current window"}
    print(json.dumps({"sample_rate_hz": capture.rate, "motors": result}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    csv_parser = sub.add_parser("export")
    csv_parser.add_argument("input", type=Path)
    csv_parser.add_argument("output", type=Path)
    fft = sub.add_parser("analyze")
    fft.add_argument("input", type=Path)
    fft.add_argument("--motor", type=int, choices=range(1, 5), action="append")
    fft.add_argument("--window", type=int, default=4096)
    fft.add_argument("--start-index", type=int, default=0)
    fft.add_argument("--min-hz", type=float, default=50)
    fft.add_argument("--max-hz", type=float, default=1e9)
    fft.add_argument("--pwm-guard-hz", type=float, default=0)
    fft.add_argument("--initial-hz", type=float)
    fft.add_argument("--known-rpm", type=float)
    fft.add_argument("--pulses-per-rev", type=float)
    args = parser.parse_args()
    try:
        (export if args.command == "export" else analyze)(args)
    except (OSError, ValueError) as error:
        parser.exit(2, f"{error}\n")


if __name__ == "__main__":
    main()
