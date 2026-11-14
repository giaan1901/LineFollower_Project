"""Automatic ST-LINK step capture and identification. Motors run on invocation."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys

from model import export_csv, fit, read_log
from stlink import ROOT, capture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("step", "ramp", "multistep"), default="multistep")
    parser.add_argument("--stage-ms", type=int, default=2000,
                        help="Multistep stage duration, 1500..2000 ms")
    parser.add_argument("--input", type=Path, help="Analyze an existing capture without running motors")
    parser.add_argument("--left-cpr", type=float, default=0)
    parser.add_argument("--right-cpr", type=float, default=0)
    parser.add_argument("--duty-percent", type=float, default=80,
                        help="PWM pulse amplitude, 0.1..80 percent (default: 80)")
    parser.add_argument("--duration-ms", type=int, default=8000,
                        help="PWM pulse width, 1000..10000 ms (default: 8000)")
    args = parser.parse_args()
    cprs = (args.left_cpr, args.right_cpr)
    if any(not math.isfinite(v) or v < 0 for v in cprs):
        parser.error("Counts/revolution must be zero or positive.")
    if not math.isfinite(args.duty_percent) or not 0.1 <= args.duty_percent <= 80:
        parser.error("Duty must be 0.1..80 percent.")
    if not 1000 <= args.duration_ms <= 10000:
        parser.error("Pulse duration must be 1000..10000 ms.")
    duty = round(args.duty_percent * 10)
    if not 1500 <= args.stage_ms <= 2000:
        parser.error("Multistep stage duration must be 1500..2000 ms.")
    duration = args.stage_ms * 4 if args.mode == "multistep" else args.duration_ms
    if args.input:
        binary = args.input.resolve()
        folder = binary.parent
    else:
        folder = ROOT / "motor_captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        if args.mode == "multistep":
            print(f"BOTH motors: 0% (2 s), 40/80/30/60% ({args.stage_ms} ms each), 0% (2 s).",
                  flush=True)
        else:
            print(f"BOTH motors: {args.mode}, {duration} ms, peak {duty/10:g}%.", flush=True)
        binary = capture(folder, args.mode, duty, duration,
                         lambda text: print(text, flush=True))
    rows = read_log(binary)
    export_csv(rows, folder / "response.csv", cprs)
    results = []
    for motor in range(2):
        try:
            model = fit(rows, motor, cprs[motor])
            results.append(model)
            print(f"{model['motor'].upper()}: G(s) = {model['transfer_function']}")
            print(f"  Output: {model['units']}; input: PWM fraction; RMSE={model['rmse']:.5g}")
            for warning in model["warnings"]:
                print("  " + warning)
        except ValueError as error:
            print(f"{('LEFT', 'RIGHT')[motor]}: {error}", file=sys.stderr)
    (folder / "model.json").write_text(json.dumps(
        dict(settings=dict(mode=args.mode, duty_permille=duty,
                           duration_ms=duration,
                           levels_permille=[400,800,300,600] if args.mode == "multistep" else None) if not args.input else
             dict(source="existing capture", binary=str(binary)),
             counts_per_rev=cprs, results=results), indent=2), encoding="utf-8")
    print(f"Saved raw data, CSV and model to {folder}")
    return 0 if len(results) == 2 else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as error:
        print(f"Motor capture failed: {error}", file=sys.stderr)
        sys.exit(1)


