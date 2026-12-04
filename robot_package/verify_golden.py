#!/usr/bin/env python3
"""Replays golden_test.json through reference_controller.py. Run it to see what "passing" means for the phone's code:
    pip install numpy onnxruntime && python verify_golden.py"""

import json
import pathlib

import numpy as np

from reference_controller import Controller


def main(folder=None) -> dict:
    folder = pathlib.Path(folder or pathlib.Path(__file__).parent)
    g = json.loads((folder / "golden_test.json").read_text())
    c = Controller(folder)
    worst = {"obs": 0.0, "action": 0.0, "target_rad": 0.0, "pulses_us": 0.0}
    for s in g["steps"]:
        out = c.tick(s["gravity_b"], s["gyro"], s["acc"], s["command"])
        for k in worst:
            worst[k] = max(worst[k], float(np.abs(np.asarray(out[k], float) - np.asarray(s[k], float)).max()))
    limits = g["tolerance"]
    ok = all(worst[k] <= limits[k] for k in worst)
    print(("PASS" if ok else "FAIL"), f"{len(g['steps'])} steps; worst difference:", {k: round(v, 7) for k, v in worst.items()}, "limits:", limits)
    return {"ok": ok, "worst": worst}


if __name__ == "__main__":
    raise SystemExit(0 if main()["ok"] else 1)
