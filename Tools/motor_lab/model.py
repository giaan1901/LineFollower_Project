"""Dependency-free first-order identification using actual PWM intervals."""
import csv
import math
import struct
from pathlib import Path

RECORD = struct.Struct("<IIhhiiHH")


def read_log(path):
    data = Path(path).read_bytes()
    if not data or len(data) % RECORD.size:
        raise ValueError("Expected a nonempty binary capture of 24-byte records.")
    rows = list(RECORD.iter_unpack(data))
    previous = 0
    for row in rows:
        if row[1] <= 0 or row[0] <= previous or row[0] - previous != row[1]:
            raise ValueError("Invalid/noncontiguous sample timing.")
        if row[1] > 50:
            raise ValueError("Capture has a >50 ms gap; rerun without pausing.")
        if any(abs(v) > 1000 for v in row[2:4]):
            raise ValueError("Invalid PWM duty in capture.")
        previous = row[0]
    return rows


def simulate(rows, motor, tau):
    """Unit gain ZOH state, averaged over encoder measurement intervals."""
    state = 0.0
    values = []
    for r in rows:
        dt, u = r[1] / 1000.0, r[2 + motor] / 1000.0
        decay = math.exp(-dt / tau)
        values.append(u + (state - u) * (-math.expm1(-dt / tau)) * tau / dt)
        state = u + (state - u) * decay
    return values


def fit(rows, motor, cpr=0):
    if not math.isfinite(cpr) or cpr < 0:
        raise ValueError("Counts/revolution must be zero or positive.")
    active = [i for i, r in enumerate(rows) if r[2 + motor]]
    if len(active) < 20:
        raise ValueError("Too few powered samples.")
    first, last = active[0], active[-1]
    if first < 5 or any(r[2 + motor] == 0 for r in rows[first:last+1]):
        raise ValueError("Need a stopped baseline followed by one powered run.")
    # Exclude stop: driver braking may differ from the powered dynamics.
    used = rows[:last+1]
    scale = 60 / cpr if cpr else 1
    y = [r[4+motor] * 1000.0 / r[1] * scale for r in used]
    offset = sum(y[:first]) / first
    response = [v - offset for v in y]
    if max(map(abs, response)) < 1e-8:
        raise ValueError("No encoder response. Check motor/encoder connections.")
    lo = math.log(min(r[1] for r in used) / 1000.0 / 5)
    hi = math.log((used[-1][0] - used[first][0]) / 1000.0 * 2)
    limits = (lo, hi)
    best = None
    for count in (81, 31, 31):
        spacing = (hi - lo) / (count - 1)
        for j in range(count):
            log_tau = lo + j * spacing
            tau = math.exp(log_tau)
            x = simulate(used, motor, tau)
            denominator = sum(v*v for v in x)
            if denominator < 1e-12:
                continue
            gain = sum(a*b for a, b in zip(x, response)) / denominator
            error = sum((a - gain*b)**2 for a, b in zip(response, x))
            if best is None or error < best[0]:
                best = (error, log_tau, gain, x)
        lo = max(limits[0], best[1] - spacing)
        hi = min(limits[1], best[1] + spacing)
    error, log_tau, gain, x = best
    tau = math.exp(log_tau)
    rmse = math.sqrt(error / len(y))
    mean = sum(y)/len(y)
    total = sum((v-mean)**2 for v in y)
    warnings = []
    dt = sum(r[1] for r in used) / len(used) / 1000
    if tau < dt * 5:
        warnings.append("Rise is near sample resolution; tau is uncertain.")
    if abs(log_tau-limits[0]) < 0.03 or abs(log_tau-limits[1]) < 0.03:
        warnings.append("Time constant is near a fit bound; model may be unreliable.")
    if total and error / total > 0.1:
        warnings.append("Poor first-order fit: inspect friction, delay, load and noise.")
    levels = [r[2+motor] for r in used[first:]]
    if len(set(levels)) > 1 and all(b >= a for a, b in zip(levels, levels[1:])):
        warnings.append("Ramp excitation: gain/tau may be weakly identifiable. Validate with a step.")
    if gain < 0:
        warnings.append("Negative gain: check encoder polarity against your forward convention.")
    return dict(motor=("left", "right")[motor], gain=gain, tau_s=tau,
                baseline=offset, rmse=rmse, r_squared=1-error/total if total else 0,
                units="RPM" if cpr else "counts/s", input="PWM fraction",
                transfer_function=f"{gain:.6g} / ({tau:.6g}*s + 1)",
                warnings=warnings,
                time_s=[(r[0]-r[1]/2)/1000 for r in used],
                measured=y, predicted=[offset+gain*v for v in x])


def export_csv(rows, path, cprs=(0, 0)):
    with Path(path).open("w", newline="") as file:
        out = csv.writer(file)
        out.writerow(["time_ms", "dt_ms", "left_pwm", "right_pwm",
                      "left_delta", "right_delta", "left_count", "right_count",
                      "left_counts_s", "right_counts_s", "left_rpm", "right_rpm"])
        for r in rows:
            speeds = [r[4+i]*1000/r[1] for i in range(2)]
            rpm = [v*60/cpr if cpr else "" for v, cpr in zip(speeds, cprs)]
            out.writerow([r[0], r[1], r[2]/1000, r[3]/1000, *r[4:], *speeds, *rpm])

