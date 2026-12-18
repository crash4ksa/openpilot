#!/usr/bin/env python3
"""Run the actual PID/interface/encoder/native safety chain with synthetic CAN.

No USB, Panda, messaging, sendcan publisher, or vehicle connection.
The wheel/angle stimulus is fixed, not a model of HG steering dynamics.
"""
import argparse
import json
from pathlib import Path
from bench_stack import Stack, synthetic_inputs

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--output", type=Path, required=True)
  args = parser.parse_args()
  stack = Stack()
  rows = []
  for i in range(600):
    # Explicit synthetic enable and cancel presses; braking alone continues lateral.
    frames = synthetic_inputs(i, button=i in (10,550), brake=i >= 550)
    curvature = -0.002 if i < 300 else 0.002
    rows.append(stack.tick(frames, 1_000_000_000 + i * 10_000_000, curvature))
  args.output.parent.mkdir(parents=True, exist_ok=True)
  with args.output.open("w") as stream:
    for row in rows:
      stream.write(json.dumps(row, allow_nan=False) + "\n")
  frames = [frame for row in rows for frame in row["frames"]]
  summary = {
    "stimulus": "synthetic protocol inputs; no vehicle-dynamics model",
    "components": ["pinned sunnypilot PID", "VehicleModel", "HG CarState", "HG CarController", "native C safety dispatcher"],
    "rows": len(rows), "generated_frames": len(frames),
    "rejected_frames": sum(not f["c_safety_accepted"] for f in frames),
    "min_applied_counts": min(r["controller"]["applied_counts"] for r in rows),
    "max_applied_counts": max(r["controller"]["applied_counts"] for r in rows),
    "cancel_final_counts": rows[-1]["controller"]["applied_counts"],
    "can_tx": 0, "physical_mdps_validation": False,
  }
  args.output.with_suffix(".summary.json").write_text(json.dumps(summary, indent=2) + "\n")
  print(json.dumps(summary))
  if summary["rejected_frames"] or summary["cancel_final_counts"]:
    raise SystemExit(1)

if __name__ == "__main__":
  main()

