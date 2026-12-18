#!/usr/bin/env python3
"""Select the HG lateral beta, read-only mode or a gain profile on a git install.

  python3 /data/openpilot/hg_port/tools/hg_enable.py --status
  python3 /data/openpilot/hg_port/tools/hg_enable.py --enable       then: sudo reboot
  python3 /data/openpilot/hg_port/tools/hg_enable.py --disable      then: sudo reboot
  python3 /data/openpilot/hg_port/tools/hg_enable.py --profile B    then: sudo reboot

The car port starts in read-only (dashcam) mode until a selection record names
this build: /data/azera-hg-beta-state/selection.json. The recovery package's
restore.py writes that record too, but it refuses a git checkout because it
pins the package's exact base commit; this tool is the git-install equivalent.

--enable first runs the same parked-car and Panda checks as the package
(device_guard.py: F4 firmware loaded, HG read-only identification, P + brake,
healthy CAN). It sends no CAN. --disable and --profile never block. The
selection is read once at the next start, so reboot while parked. --disable
does not stop torque that is being applied right now: cancel with the LKAS
button first.
"""
import argparse
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]  # the openpilot checkout, normally /data/openpilot
HG = ROOT / "opendbc_repo/opendbc/car/hyundai_hg"
# Same location selection.py reads: <parent of the checkout>/azera-hg-beta-state
SELECTION = ROOT.parent / "azera-hg-beta-state" / "selection.json"


def constant(path, name):
  for node in ast.parse(Path(path).read_text()).body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
      return ast.literal_eval(node.value)
  raise RuntimeError(f"{name} not found in {path}")


def read_record(build):
  try:
    value = json.loads(SELECTION.read_text()) if SELECTION.is_file() else {}
  except ValueError:
    value = {}
  return value if isinstance(value, dict) and value.get("build_id") == build else {}


def write_record(record):
  SELECTION.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp = tempfile.mkstemp(prefix=SELECTION.name + ".", dir=SELECTION.parent)
  try:
    with os.fdopen(fd, "w") as f:
      f.write(json.dumps(record, indent=2, sort_keys=True) + "\n")
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, SELECTION)
  finally:
    if os.path.exists(tmp):
      os.unlink(tmp)


def main():
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  g = p.add_mutually_exclusive_group(required=True)
  g.add_argument("--status", action="store_true", help="show the selection record")
  g.add_argument("--enable", action="store_true", help="select the lateral beta for the next start")
  g.add_argument("--disable", action="store_true", help="select read-only mode for the next start")
  g.add_argument("--profile", help="gain profile for the next start (v0311, A, B, C)")
  a = p.parse_args()

  if not (HG / "selection.py").is_file():
    sys.exit(f"ERROR: no HG port in {ROOT}")
  build = constant(HG / "selection.py", "BUILD_ID")
  profiles = constant(HG / "beta_config.py", "GAIN_PROFILES")
  default = constant(HG / "beta_config.py", "DEFAULT_GAIN_PROFILE")
  record = read_record(build)

  if a.status:
    print(f"build {build}; record {SELECTION}:")
    print(json.dumps(record, indent=2, sort_keys=True) if record else "  none for this build (read-only mode)")
    print(f"gain profile at next start: {record.get('gain_profile') or default + ' (default)'}")
    return

  new = {"build_id": build, "enabled": bool(record.get("enabled", False))}
  if record.get("gain_profile") in profiles:
    new["gain_profile"] = record["gain_profile"]

  if a.enable:
    guard = Path(__file__).resolve().parent / "device_guard.py"
    r = subprocess.run([sys.executable, str(guard), "--root", str(ROOT), "--action", "enable"])
    if r.returncode:
      sys.exit("Not enabled: fix the check above, then run --enable again.")
    new["enabled"] = True
  elif a.disable:
    new["enabled"] = False
  elif a.profile is not None:
    if a.profile not in profiles:
      sys.exit(f"ERROR: unknown profile {a.profile}; choose from {', '.join(profiles)}")
    new["gain_profile"] = a.profile

  write_record(new)
  state = "BETA" if new["enabled"] else "READ_ONLY"
  print(f"{state}_SELECTED for the next start (build {build}, gain profile "
        f"{new.get('gain_profile') or default + ' (default)'}). Run sudo reboot while parked.")
  print("No CAN was sent. Steering still needs a physical LKAS press with healthy MDPS feedback.")


if __name__ == "__main__":
  main()
