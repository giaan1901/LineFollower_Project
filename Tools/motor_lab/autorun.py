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
    parser.add_argument("--input", type=Path, help="Analyze an existing capture without running motors")
    parser.add_argument("--left-cpr", type=float, default=0)
    parser.add_argument("--right-cpr", type=float, default=0)
    args = parser.parse_args()
    cprs = (args.left_cpr, args.right_cpr)
    if any(not math.isfinite(v) or v < 0 for v in cprs):
        parser.error("Counts/revolution must be zero or positive.")
    if args.input:
        binary = args.input.resolve()
        folder = binary.parent
    else:
        folder = ROOT / "motor_captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        print("Running BOTH motors: 1 s stopped, 8 s at 80%, 3 s stopped.", flush=True)
        binary = capture(folder, "step", 800, 8000, lambda text: print(text, flush=True))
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
        dict(settings=dict(mode="step", duty_permille=800, duration_ms=8000),
             counts_per_rev=cprs, results=results), indent=2), encoding="utf-8")
    print(f"Saved raw data, CSV and model to {folder}")
    return 0 if len(results) == 2 else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as error:
        print(f"Motor capture failed: {error}", file=sys.stderr)
        sys.exit(1)


