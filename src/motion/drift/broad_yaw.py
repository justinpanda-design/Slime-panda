"""Derive gyro-only heading-error traces for docs/drift.md from the pinned
BROAD MAT files already cached by tools/imu_validate.py. Offline, standard
library only, never downloads. Writes ignored target/drift/broad_yaw.txt:
"trial t_s yaw_error_deg" rows every 21 samples (73.5 ms), unwrapped.
Prints "stat trial rest_samples mean_gyro_x y z" (rad/s) per trial."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import imu_validate as v  # noqa: E402


def mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2)


def conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def main():
    out = []
    for name, digest in v.FILES.items():
        hz, moving, gyro, optical = v.trial(v.verified(v.CACHE / name, digest, False))
        trial = name[:2]
        est = None
        t0 = None
        prev = 0.0
        unwrapped = 0.0
        still = [0, 0.0, 0.0, 0.0]
        for i, active in enumerate(moving):
            ref = optical[i]
            if est is not None:
                est = v.advance(est, gyro[i - 1], 1 / hz)
            elif active and ref is not None:
                est = ref
                t0 = i
            if not active:
                still[0] += 1
                for k in range(3):
                    still[k + 1] += gyro[i][k]
            if est is not None and ref is not None and (i - t0) % 21 == 0:
                e = yaw(mul(est, conj(ref)))
                d = (e - prev + 180) % 360 - 180
                unwrapped = unwrapped + d if out and out[-1][0] == trial else d
                prev = e
                out.append((trial, (i - t0) / hz, unwrapped))
        n = max(still[0], 1)
        print(f"stat {trial} {still[0]} {still[1]/n:.6f} {still[2]/n:.6f} {still[3]/n:.6f}")
    (ROOT / "target" / "drift").mkdir(parents=True, exist_ok=True)
    with (ROOT / "target" / "drift" / "broad_yaw.txt").open("w") as f:
        f.write("BROADYAWv1\n")
        for t, s, e in out:
            f.write(f"{t} {s:.4f} {e:.4f}\n")


main()
