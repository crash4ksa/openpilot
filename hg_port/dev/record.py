#!/usr/bin/env python3
"""Read-only recorder for the running HG beta. Does not publish or change state."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--seconds", type=float, default=60.)
  parser.add_argument("--output", type=Path)
  args = parser.parse_args()
  if not 1 <= args.seconds <= 600:
    parser.error("--seconds must be between 1 and 600")
  sys.path[:0] = ["/data/openpilot", "/data"]
  import cereal.messaging as messaging
  from openpilot.common.params import Params
  from cereal import car
  output = args.output or Path("/data/azera-hg-beta-state/logs") / (
    "HG_BETA_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ") + ".jsonl")
  output.parent.mkdir(parents=True, exist_ok=True)
  services = ["carState", "carControl", "carOutput", "controlsState", "pandaStates", "selfdriveState"]
  sm = messaging.SubMaster(services)
  can_sockets = {name: messaging.sub_sock(name) for name in ("can", "sendcan")}
  interesting = {0x050, 0x165, 0x220, 0x248, 0x250, 0x260, 0x2B0, 0x329, 0x3A0, 0x420, 0x430,
                 0x4B0, 0x508, 0x53E, 0x59B, 0x5E4, 0x690}
  params = Params()
  raw = params.get("CarParams")
  cp_data = None
  if raw:
    with car.CarParams.from_bytes(raw) as cp:
      cp_data = cp.to_dict()
  previous_blocked = None
  rows = 0
  print("RECORDING:", output, flush=True)
  print("Subscriptions only. A rejection is recorded; recording continues.", flush=True)
  with output.open("w") as stream:
    def save(data):
      nonlocal rows
      stream.write(json.dumps(data, allow_nan=False) + "\n")
      rows += 1
    save({"kind": "metadata", "time_ns": time.monotonic_ns(), "carParams": cp_data,
          "JoystickDebugMode": params.get_bool("JoystickDebugMode"),
          "can_tx_by_recorder": 0, "timing": "message receive timestamps, not Panda wire timestamps"})
    end = time.monotonic() + args.seconds
    try:
      while time.monotonic() < end:
        sm.update(10)
        for service in services:
          if sm.updated[service]:
            obj = sm[service]
            value = [p.to_dict() for p in obj] if service == "pandaStates" else obj.to_dict()
            save({"kind": service, "time_ns": sm.logMonoTime[service], "valid": sm.valid[service], "data": value})
            if service == "pandaStates" and value:
              blocked = value[0]["safetyTxBlocked"]
              if previous_blocked is not None and blocked != previous_blocked:
                print("TX_REJECTION_COUNTER_CHANGED:", previous_blocked, "->", blocked, flush=True)
              previous_blocked = blocked
        for name, sock in can_sockets.items():
          for msg in messaging.drain_sock(sock, wait_for_one=False):
            for frame in getattr(msg, name):
              if frame.address in interesting:
                save({"kind": name, "time_ns": msg.logMonoTime, "id": frame.address,
                      "src": frame.src, "data": bytes(frame.dat).hex()})
        stream.flush()
    except KeyboardInterrupt:
      pass
    finally:
      save({"kind": "end", "time_ns": time.monotonic_ns(), "rows_before_end": rows})
  print("SAVED:", output)

if __name__ == "__main__":
  main()
