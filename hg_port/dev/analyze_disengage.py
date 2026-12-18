#!/usr/bin/env python3
"""Inspect an existing HG_Beta_Disengage_Report gzip; no device or CAN access."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path


def analyze(path, mdps_bus=2, camera_bus=1):
  compressed = path.read_bytes()
  rows = [json.loads(line) for line in gzip.decompress(compressed).splitlines() if line.strip()]
  metadata = next(r for r in rows if r.get("kind") == "metadata")
  start = metadata["windows_ns"][0][0]

  def frames(kind, address, source):
    return [(r["time_ns"], bytes.fromhex(f["data"])) for r in rows if r.get("kind") == kind
            for f in r.get("frames", []) if f["id"] == address and f["src"] == source]

  def rising(samples, mask):
    transitions, previous = [], False
    for stamp, data in samples:
      flag = bool(int.from_bytes(data, "little") & mask)
      if flag and not previous:
        transitions.append((stamp, data))
      previous = flag
    return transitions

  def preceding(samples, stamp):
    return max((s for s in samples if s[0] <= stamp), default=None, key=lambda s: s[0])

  def seconds(stamp):
    return round((stamp - start) / 1e9, 9)

  def torque(data):
    return (int.from_bytes(data, "little") & 2047) - 1024

  camera, host, mdps = frames("can", 0x248, camera_bus), frames("sendcan", 0x248, mdps_bus), frames("can", 0x250, mdps_bus)
  camera_rises, host_rises = rising(camera, 8192), rising(host, 8192)
  active_rises, fault_rises = rising(host, 4096), rising(mdps, 32768)
  episodes = []
  for stamp, feedback in fault_rises:
    camera_flag = preceding(camera_rises, stamp)
    host_flag = preceding(host_rises, stamp)
    active_start = preceding(active_rises, stamp)
    if not all((camera_flag, host_flag, active_start)):
      continue
    active_commands = [torque(data) for t, data in host if active_start[0] <= t < stamp
                       and int.from_bytes(data, "little") & 4096]
    states = [r for r in rows if r.get("kind") == "carState"]
    nearest_state = min(states, key=lambda r: abs(r["time_ns"] - stamp)) if states else None
    episodes.append({
      "camera_flag13_rise_s": seconds(camera_flag[0]), "host_flag13_rise_s": seconds(host_flag[0]),
      "mdps_failstat_rise_s": seconds(stamp), "host_to_failstat_ms": round((stamp - host_flag[0]) / 1e6, 6),
      "driver_counts_at_failstat": torque(feedback), "toi_fault_at_failstat": bool(feedback[1] & 64),
      "camera_hex": camera_flag[1].hex(), "host_hex": host_flag[1].hex(), "mdps_hex": feedback.hex(),
      "active_request_range_counts": [min(active_commands), max(active_commands)] if active_commands else None,
      "nearest_v_ego_kph": round(nearest_state["data"]["vEgo"] * 3.6, 3) if nearest_state else None,
    })
  return {
    "source_file": path.name, "source_sha256": hashlib.sha256(compressed).hexdigest(),
    "route": metadata["route"], "row_count": len(rows),
    "timing": "Host log timestamps, not exact Panda wire arrival times; correlated sequence is not physical proof of causality.",
    "episodes": episodes,
    "rejected_commands": [{"t_s": seconds(stamp), "hex": data.hex(), "torque_counts": torque(data),
                           "active": bool(int.from_bytes(data, "little") & 4096)}
                          for stamp, data in frames("can", 0x248, 192 + mdps_bus)],
    "physical_validation_of_v031": False, "can_tx_by_analysis": 0,
  }


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("report", type=Path)
  parser.add_argument("--legacy-buses", action="store_true", help="Historical v0.3.7: car/MDPS 0, camera 2")
  args = parser.parse_args()
  print(json.dumps(analyze(args.report,0,2) if args.legacy_buses else analyze(args.report), indent=2))
