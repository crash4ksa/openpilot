#!/usr/bin/env python3
"""Read an existing R3 report. No vehicle connection or CAN publication."""
import argparse
import bisect
from collections import defaultdict
import gzip
import hashlib
import json
from pathlib import Path


def decode(data):
  b = bytes.fromhex(data)
  v = int.from_bytes(b[:3], "little")
  return {"hex": data, "torque": (v & 2047) - 1024, "active": bool(v & 4096),
          "flag13": bool(v & 8192), "counter": (v >> 14) & 15,
          "reserved": v & 0xFC0800, "checksum_ok": sum(b[:3]) & 255 == b[3]}


def analyze(path, mdps_bus=2):
  with gzip.open(path, "rt") as f:
    rows = [json.loads(line) for line in f]
  meta = next(r for r in rows if r["kind"] == "metadata")
  base = min(w[0] for w in meta["windows_ns"])
  streams = defaultdict(list)
  for r in rows:
    if "time_ns" in r:
      streams[r["kind"]].append(r)
  for s in streams.values():
    s.sort(key=lambda r: r["time_ns"])
  indexes = {k: [r["time_ns"] for r in s] for k, s in streams.items()}

  def prior(kind, stamp):
    i = bisect.bisect_right(indexes[kind], stamp) - 1
    return streams[kind][i] if i >= 0 else None

  sends, rejects, feedback = [], [], []
  for kind in ("can", "sendcan"):
    for r in streams[kind]:
      t = r["time_ns"]
      for frame in r["frames"]:
        if frame["id"] == 0x248 and len(frame["data"]) == 8:
          if kind == "sendcan" and frame["src"] == mdps_bus:
            cs = prior("carState", t)
            sends.append({"time_ns": t, **decode(frame["data"]),
                          "car_state_ns": cs["time_ns"] if cs else None})
          elif kind == "can" and frame["src"] == 192 + mdps_bus:
            rejects.append({"time_ns": t, **decode(frame["data"])})
        if kind == "can" and frame["id"] == 0x250 and frame["src"] == mdps_bus:
          data = bytes.fromhex(frame["data"])
          feedback.append({"time_ns": t, "hex": frame["data"], "fail": bool(data[1] & 128),
                           "driver": (int.from_bytes(data[:2], "little") & 2047) - 1024})
  groups = []
  for r in rejects:
    if not groups or r["time_ns"] - groups[-1][-1]["time_ns"] > 100_000_000:
      groups.append([])
    groups[-1].append(r)
  send_index = [r["time_ns"] for r in sends]
  fb_index = [r["time_ns"] for r in feedback]
  episodes = []
  for group in groups:
    first = group[0]
    end = bisect.bisect_right(send_index, first["time_ns"])
    matches = [i for i in range(max(0, end - 6), end)
               if sends[i]["hex"] == first["hex"] and first["time_ns"] - sends[i]["time_ns"] <= 50_000_000]
    if not matches:
      continue
    i = matches[-1]
    if not i:
      continue
    sent, prev = sends[i], sends[i - 1]
    cs = prior("carState", first["time_ns"])["data"]
    j = bisect.bisect_right(fb_index, sent["time_ns"])
    failure = next((f for f in feedback[j:] if f["fail"] and f["time_ns"] < sent["time_ns"] + 800_000_000), None)
    item = {"first_rejected_echo_s": (first["time_ns"] - base) / 1e9,
            "first_send_s": (sent["time_ns"] - base) / 1e9,
            "rejected_count": len(group), "previous": prev, "first": sent,
            "publish_gap_ns": sent["time_ns"] - prev["time_ns"],
            "brake_pressed": cs["brakePressed"], "gas_pressed": cs["gasPressed"],
            "speed_kph": cs["vEgo"] * 3.6, "driver_counts": cs["steeringTorque"],
            "first_mdps_fail_after_ms": None if failure is None else (failure["time_ns"] - first["time_ns"]) / 1e6}
    episodes.append(item)
  sustained = [e for e in episodes if e["rejected_count"] >= 20 and not e["brake_pressed"] and e["first"]["active"]]
  overriding = [r for r in streams["selfdriveState"] if r["data"]["state"] == "overriding"]
  lateral = [prior("carControl", r["time_ns"])["data"]["latActive"] for r in overriding]
  ps = streams["pandaStates"]
  diag = []
  for r in streams["logMessage"]:
    m = r["data"].get("msg", {})
    if isinstance(m, dict) and isinstance(m.get("controller"), dict):
      diag.append(m["controller"])
  result = {"source": Path(path).name, "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest(),
            "route": meta["route"], "time_origin_ns": base, "windows_ns": meta["windows_ns"],
            "rows": len(rows), "sendcan_frames": len(sends), "rejected_frames": len(rejects),
            "sustained_episodes": sustained, "all_rejection_groups": episodes,
            "sustained_below_8ms": sum(e["publish_gap_ns"] < 8_000_000 for e in sustained),
            "override": {"samples": len(overriding), "active": sum(r["data"]["active"] for r in overriding),
                         "preceding_lat_active": sum(lateral)},
            "output_flag13_set_samples": sum(bool(d.get("output_flag13")) for d in diag),
            "panda_first": ps[0]["data"], "panda_last": ps[-1]["data"],
            "scope": "Selected captured windows; host publication/receive timestamps, not Panda safety-hook or CAN wire times."}
  fixture = {"source": result["source"], "sha256": result["sha256"],
             "episodes": sustained, "publish_schedule": [
               {"time_ns": s["time_ns"], "car_state_ns": s["car_state_ns"]} for s in sends]}
  return result, fixture


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument("report", type=Path)
  p.add_argument("--output", type=Path, default=Path("validation/recorded_timing_analysis.json"))
  p.add_argument("--fixture", type=Path)
  p.add_argument("--mdps-bus", type=int, choices=(0,2), default=2, help="Use 0 for historical v0.3.7 routes")
  a = p.parse_args()
  result, fixture = analyze(a.report, a.mdps_bus)
  a.output.parent.mkdir(parents=True, exist_ok=True)
  a.output.write_text(json.dumps(result, indent=2) + "\n")
  if a.fixture:
    a.fixture.parent.mkdir(parents=True, exist_ok=True)
    a.fixture.write_text(json.dumps(fixture, separators=(",", ":")) + "\n")
  print(json.dumps({k: result[k] for k in ("route", "rows", "sendcan_frames", "rejected_frames", "sustained_below_8ms", "override")}))
  for e in result["sustained_episodes"]:
    print(f"{e['first_send_s']:.6f}s  gap={e['publish_gap_ns']/1e6:.6f}ms  torque={e['first']['torque']}  rejected={e['rejected_count']}  fail_after_ms={e['first_mdps_fail_after_ms']}")


if __name__ == "__main__":
  main()
