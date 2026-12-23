"""Offline BROAD gyro vs optical orientation checks. See docs/imu-validation.md."""

import argparse
import hashlib
import math
from pathlib import Path
import struct
import urllib.request
import zlib


CACHE = Path(__file__).resolve().parents[1] / "target" / "imu" / "broad"
REV = "7e2f8189bb4a3ac91eae32c69b6bc87f08a6e2ad"
BASE = f"https://raw.githubusercontent.com/dlaidig/broad/{REV}/data_mat/"
FILES = {
    "01_undisturbed_slow_rotation_A.mat": "ad2cec0390a279953084e1de12dfd8d542af55e4ea187e68e8ebb7c316ecb96b",
    "21_undisturbed_fast_combined.mat": "cb7be66ffc50d7d2b23abaf72a85a76925ea2db36a3fd575998811fcf68c219a",
    "39_disturbed_mixed.mat": "f3a1b28627ae75bdc6dfb1d126b6b3d5da4dfb0384a193e514fe2d85b9beff3a",
}
LEAD = 6


def verified(path, digest, fetch):
    if path.exists():
        data = path.read_bytes()
    elif fetch:
        with urllib.request.urlopen(BASE + path.name, timeout=60) as response:
            data = response.read()
    else:
        raise ValueError(f"Missing {path}; use --fetch once online")
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"SHA-256 mismatch: {path}")
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("xb") as out:
            out.write(data)
    return data


def trial(data):
    """Read only the four known arrays in these hash-checked MAT v5 files."""
    if data[124:128] != b"\x00\x01IM":
        raise ValueError("Expected little-endian MAT v5")
    arrays = {}
    pos = 128
    while pos < len(data):
        kind, size = struct.unpack_from("<II", data, pos)
        if kind != 15:  # miCOMPRESSED, no padding between blocks
            raise ValueError("Expected compressed matrix")
        block = zlib.decompress(data[pos + 8:pos + 8 + size])
        pos += 8 + size
        # Matrix header, flags and two dimensions precede the name tag.
        rows, cols, tag, length = struct.unpack_from("<4I", block, 32)
        if tag != 1:  # skip short inline 'info' name
            continue
        name = block[48:48 + length].decode("ascii")
        if name not in ("sampling_rate", "imu_gyr", "opt_quat", "movement"):
            continue
        offset = 48 + ((length + 7) // 8) * 8
        dtype, count = struct.unpack_from("<II", block, offset)
        fmt = "B" if name == "movement" else "d"
        stride = rows * struct.calcsize(fmt)
        if dtype != (2 if fmt == "B" else 9) or count != stride * cols:
            raise ValueError(f"Unexpected storage: {name}")
        arrays[name] = [
            struct.unpack_from(f"<{rows}{fmt}", block, offset + 8 + col * stride)
            for col in range(cols)
        ]
    hz = arrays["sampling_rate"][0][0]
    moving, = arrays["movement"]
    gyro, optical = arrays["imu_gyr"], arrays["opt_quat"]
    if (hz != 2000 / 7 or len(gyro) != 3 or len(optical) != 4
            or any(len(col) != len(moving) for col in gyro + optical)):
        raise ValueError("Unexpected sampling rate or dimensions")
    return hz, moving, list(zip(*gyro)), [unit(q) for q in zip(*optical)]


def unit(q):
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm == 0:
        return None
    return tuple(v / norm for v in q)


def advance(q, rate, dt):
    """Right-multiply sensor-to-ENU orientation by a body-frame increment."""
    a, b, c, d = q
    speed = math.hypot(*rate)
    if speed == 0:
        return q
    half = speed * dt / 2
    w = math.cos(half)
    scale = math.sin(half) / speed
    x, y, z = (v * scale for v in rate)
    return unit((a*w - b*x - c*y - d*z, a*x + b*w + c*z - d*y,
                 a*y - b*z + c*w + d*x, a*z + b*y - c*x + d*w))


def error(q, ref):
    dot = abs(sum(a * b for a, b in zip(q, ref)))
    return math.degrees(2 * math.acos(min(1.0, dot)))


def score(hz, moving, gyro, optical):
    hold, forecast, drift = [], [], []
    estimate = None
    run = 0
    for i, active in enumerate(moving):
        if not math.isfinite(math.hypot(*gyro[i])):
            raise ValueError(f"Invalid angular rate at sample {i}")
        run = run + 1 if active else 0
        ref = optical[i]
        if estimate is not None:
            estimate = advance(estimate, gyro[i - 1], 1 / hz)
            if active and ref is not None:
                drift.append(error(estimate, ref))
        elif active and ref is not None:
            estimate = ref

        if run > LEAD and ref is not None:
            j = i - LEAD
            start = optical[j]
            if start is not None:
                hold.append(error(start, ref))
                forecast.append(error(advance(start, gyro[j], LEAD / hz), ref))
    if not hold or not drift:
        raise ValueError("No comparable movement samples")
    return hold, forecast, drift


def summary(errors):
    rms = math.sqrt(math.fsum(e * e for e in errors) / len(errors))
    p95 = sorted(errors)[math.ceil(0.95 * len(errors)) - 1]
    return f"{rms:.4f}/{p95:.4f}"


def fixture(path, moving, optical):
    """BROAD v1: 3500 us per row, movement byte and four LE doubles (wxyz)."""
    if not 0 < len(moving) == len(optical) <= 200_000:
        raise ValueError("Unexpected fixture length")
    with path.open("wb") as out:
        out.write(b"BROADv1\n")
        for active, q in zip(moving, optical):
            out.write(struct.pack("<B4d", active, *(q or (0.0,) * 4)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fetch", action="store_true", help="download missing pinned files")
    parser.add_argument("--fixtures", action="store_true", help="write Rust Motion test inputs")
    args = parser.parse_args()
    print("trial moving pairs hold_deg gyro_deg integrated_n integrated_deg (RMS/p95)")
    for name, digest in FILES.items():
        data = verified(CACHE / name, digest, args.fetch)
        hz, moving, gyro, optical = trial(data)
        if args.fixtures:
            fixture(CACHE / f"{name[:2]}.bin", moving, optical)
        hold, forecast, drift = score(hz, moving, gyro, optical)
        print(name[:2], sum(moving), len(hold), summary(hold), summary(forecast),
              len(drift), summary(drift))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc))
