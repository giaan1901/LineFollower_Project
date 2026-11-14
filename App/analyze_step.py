"""Convert the GDB binary log to CSV and estimate G(s)=K/(tau*s+1).
Standard library only. Input is PWM fraction; output is counts/s or RPM.
"""
import argparse
import csv
import math
from pathlib import Path
import statistics
import struct

RECORD = struct.Struct("<IIhhiiHH")


def analyze(records, motor, cpr):
    driven = [r for r in records if r[2 + motor] != 0]
    if len(driven) < 10:
        raise ValueError("Too few driven samples; capture a complete experiment.")
    step_ms = driven[0][0] - driven[0][1]
    baseline = [r for r in records if r[0] <= step_ms]
    scale = 60.0 / cpr if cpr else 1.0

    def speed(r):
        return r[4 + motor] * 1000.0 / r[1] * scale

    y0 = statistics.mean(map(speed, baseline)) if baseline else 0.0
    tail = driven[-max(5, len(driven) // 5):]
    final = statistics.mean(map(speed, tail))
    change = final - y0
    if abs(change) < 1e-9:
        raise ValueError("No speed response detected; check encoder and driver.")
    if len({r[2 + motor] for r in driven}) != 1:
        raise ValueError("Expected one constant step.")
    gain = change / (driven[0][2 + motor] / 1000.0)
    # Timestamp speed at the center of its encoder measurement interval.
    points = [(0.0, 0.0)] + [
        ((r[0] - r[1] / 2 - step_ms) / 1000.0,
         (speed(r) - y0) / change) for r in driven
    ]
    target = 1 - math.exp(-1)
    tau = None
    for (ta, ya), (tb, yb) in zip(points, points[1:]):
        if ya < target <= yb:
            tau = ta + (target - ya) * (tb - ta) / (yb - ya)
            break
    if tau is None or tau <= 0:
        raise ValueError("Cannot resolve the 63.2% rise; check data/sample period.")
    times = [p[0] for p in points[1:]]
    predicted = [y0 + change * (1 - math.exp(-t / tau)) for t in times]
    rmse = math.sqrt(statistics.mean(
        (speed(r) - yhat) ** 2 for r, yhat in zip(driven, predicted)))
    units = "RPM" if cpr else "counts/s"
    name = ("LEFT", "RIGHT")[motor]
    print(f"{name}: steady={final:.6g} {units}, K={gain:.6g}, tau={tau:.6g} s")
    print(f"  G(s) = {gain:.6g} / ({tau:.6g} s + 1); input=PWM fraction")
    print(f"  Model RMSE={rmse:.6g} {units}; baseline={y0:.6g} {units}")
    early_tail = statistics.mean(map(speed, tail[:len(tail)//2]))
    late_tail = statistics.mean(map(speed, tail[len(tail)//2:]))
    if abs(late_tail - early_tail) > 0.05 * abs(change):
        print("  WARNING: tail is still changing; extend the step and repeat.")
    if tau < 5 * statistics.mean(r[1] for r in driven) / 1000:
        print("  WARNING: rise is poorly resolved; use a shorter sample period.")
    print("  First-order approximation only; inspect CSV for noise, delay, and fit.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--csv", type=Path, default=Path("motor_step.csv"))
    parser.add_argument("--left-cpr", type=float, default=0)
    parser.add_argument("--right-cpr", type=float, default=0)
    args = parser.parse_args()
    if args.left_cpr < 0 or args.right_cpr < 0:
        parser.error("CPR must be positive, or zero for unknown.")
    data = args.binary.read_bytes()
    if not data or len(data) % RECORD.size:
        parser.error("Expected a nonempty log of 24-byte records.")
    records = list(RECORD.iter_unpack(data))
    if any(r[1] == 0 for r in records):
        parser.error("Zero-duration record; export only log_count records.")
    if any(b[0] <= a[0] for a, b in zip(records, records[1:])):
        parser.error("Sample times must increase.")
    with args.csv.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["time_ms", "dt_ms", "left_duty", "right_duty",
                         "left_delta", "right_delta", "left_count", "right_count",
                         "left_counts_s", "right_counts_s",
                         "left_rpm", "right_rpm"])
        for r in records:
            speeds = [r[4+i] * 1000.0 / r[1] for i in range(2)]
            rpms = [speed * 60 / cpr if cpr else ""
                    for speed, cpr in zip(speeds, [args.left_cpr, args.right_cpr])]
            writer.writerow([r[0], r[1], r[2]/1000, r[3]/1000,
                             *r[4:], *speeds, *rpms])
    print(f"Saved {len(records)} samples to {args.csv}")
    for motor, cpr in enumerate([args.left_cpr, args.right_cpr]):
        try:
            analyze(records, motor, cpr)
        except ValueError as error:
            print(f"{('LEFT', 'RIGHT')[motor]}: {error}")


if __name__ == "__main__":
    main()

