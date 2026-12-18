#!/usr/bin/env python3
"""Pinned, reversible HG lateral beta installation. No direct CAN transmitter."""
import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import time
import activation
import installer_core as core
import upgrade

BUILD_ID = "HG-LATERAL-BETA-0.3.11"

def write_selection(state_dir, enabled):
  core.save_json(state_dir / "selection.json", {"build_id": BUILD_ID, "enabled": bool(enabled)})

def require_loaded_firmware(root, data):
  expected = (root / "panda/board/obj/panda.bin.signed").read_bytes()[-128:]
  reported = core.device_params(root).get("PandaSignatures")
  if reported != expected:
    raise RuntimeError("The installed F4 application is not reported by pandad. Reboot after the last install/upgrade first.")

def require_parked(root):
  """Read-only evidence from CAN0; ignition may remain on for switched power."""
  import cereal.messaging as messaging
  sock = messaging.sub_sock("can", timeout=200)
  required = {0x4B0: 8, 0x59B: 8, 0x329: 8, 0x430: 8}
  latest = {}
  deadline, stable_since = time.monotonic() + 8, None
  while time.monotonic() < deadline:
    msg = messaging.recv_one(sock)
    now = time.monotonic()
    if msg is not None:
      for frame in msg.can:
        if frame.src == 0 and frame.address in required and len(frame.dat) == required[frame.address]:
          latest[frame.address] = (now, bytes(frame.dat))
    fresh = all(a in latest and now - latest[a][0] <= 0.3 for a in required)
    parked = False
    if fresh:
      wheels = latest[0x4B0][1]
      parked = (all((int.from_bytes(wheels[i:i+2], "little") & 0x3FFF) == 0 for i in (0, 2, 4, 6))
                and latest[0x59B][1][1] == 0
                and (latest[0x329][1][4] & 3) == 2
                and bool(latest[0x430][1][5] & 64))
    if not parked:
      stable_since = None
    elif stable_since is None:
      stable_since = now
    elif now - stable_since >= 2:
      return
  raise RuntimeError("Fresh CAN0 did not confirm stationary + P + both brake signals for 2 seconds.")

def require_inactive_panda(root):
  ps = core.require_dos(root)
  if ps.controlsAllowed or str(ps.safetyModel) not in ("silent", "noOutput", "elm327"):
    raise RuntimeError("Panda must be inactive in offroad mode before changing the beta selection.")
  if ps.heartbeatLost or ps.canState0.busOff or ps.canState2.busOff:
    raise RuntimeError("Panda heartbeat or CAN bus is unhealthy.")
  return ps

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--root", type=Path, default=Path("/data/openpilot"))
  action = parser.add_mutually_exclusive_group(required=True)
  for name in ("check", "apply", "status", "enable", "disable", "restore", "prepare-upgrade", "upgrade", "recover-upgrade", "rollback-buses"):
    action.add_argument("--" + name, action="store_true")
  args = parser.parse_args()
  print("HG_BETA_INSTALLER_REVISION: 15")
  root = args.root.resolve()
  state_dir = root.parent / "azera-hg-beta-state"
  data = core.manifest()
  if args.status:
    path = state_dir / "state.json"
    state = json.loads(path.read_text()) if path.exists() else {}
    selected = state_dir / "selection.json"
    selection = json.loads(selected.read_text()) if selected.exists() else {"enabled": False}
    changed = [e["path"] for e in data["files"]
               if not (root / e["path"]).is_file() or core.sha256(root / e["path"]) != e["after_sha256"]]
    print(json.dumps({"recorded_status": state.get("status", "not installed"), "selection": selection,
                      "changed_files": changed if state else [], "backup": state.get("backup")}, indent=2))
    return
  if args.check:
    core.preflight(root, data)
    core.require_dos(root)
    print("CHECK_OK: exact base, dependencies, beta payload and DOS hardware match.")
    return
  state_dir.mkdir(parents=True, exist_ok=True)
  with (state_dir / "install.lock").open("a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    # Upgrades use an awake, explicitly read-only session, with the full live
    # park/bus guard. This avoids measuring a sleeping camera channel.
    if not (args.enable or args.disable or args.prepare_upgrade or args.upgrade or args.recover_upgrade or args.rollback_buses):
      core.require_offroad(root)
    params = core.device_params(root)
    if args.prepare_upgrade:
      upgrade.preflight(root, state_dir, data)
      require_loaded_firmware(root, data)
      if params.get_bool("JoystickDebugMode") or params.get_bool("OffroadMode"):
        raise RuntimeError("Keep JoystickDebugMode and Offroad Mode OFF for upgrade preparation.")
      ps = core.require_dos(root)
      if ps.controlsAllowed or ps.heartbeatLost or ps.powerSaveEnabled:
        raise RuntimeError("Park with the brake held; Panda must be awake, inactive and healthy.")
      if (str(ps.safetyModel), int(ps.safetyParam)) not in (("hyundaiHgExperimental", 384), ("noOutput", 0), ("elm327", 1)):
        raise RuntimeError("Unexpected Panda mode during upgrade preparation.")
      require_parked(root)
      write_selection(state_dir, False)
      print("UPGRADE_PREPARED: READ_ONLY selected. Reboot before --upgrade; no runtime files changed.")
    elif args.upgrade:
      upgrade.preflight(root, state_dir, data)
      upgrade.require_readonly_selection(state_dir)
      require_loaded_firmware(root, data)
      with core.hold_updates(root, state_dir):
        upgrade.apply(root, state_dir, data, lambda: activation.require_awake_readonly(root, params, allow_mock_upgrade=True))
    elif args.recover_upgrade:
      require_inactive_panda(root)
      if params.get_bool("JoystickDebugMode"):
        raise RuntimeError("JoystickDebugMode must be OFF.")
      require_parked(root)
      with core.hold_updates(root, state_dir):
        upgrade.recover(root, state_dir, data)
    elif args.rollback_buses:
      core.require_installed(root, state_dir)
      upgrade.require_readonly_selection(state_dir)
      require_loaded_firmware(root, data)
      activation.require_awake_readonly(root, params)
      state = json.loads((state_dir / "state.json").read_text())
      if not state.get("upgrade_snapshot"):
        raise RuntimeError("No prior v0.3.7 bus-layout snapshot is available.")
      with core.hold_updates(root, state_dir):
        # The existing interrupted-upgrade recovery validates and restores
        # every previous hash. Mark the transaction first for crash recovery.
        state["status"] = "upgrading"
        core.save_json(state_dir / "state.json", state)
        upgrade.recover(root, state_dir, data)
      print("BUS_ROLLBACK: v0.3.7 restored; read-only remains selected. Restore the old wiring before selecting old beta.")
    elif args.apply:
      core.preflight(root, data)
      ps = require_inactive_panda(root)
      if ps.ignitionLine or ps.ignitionCan:
        require_parked(root)
      if params.get_bool("JoystickDebugMode"):
        raise RuntimeError("JoystickDebugMode is ON. Switch it off before replacing the manual-test build.")
      write_selection(state_dir, False)
      with core.hold_updates(root, state_dir):
        core.apply(root, data, state_dir)
      print("Reboot once to load the beta application. Selection is READ_ONLY until --enable.")
    elif args.enable:
      core.require_installed(root, state_dir)
      if core.head(root) != data["base_commit"]:
        raise RuntimeError("Installed base commit changed.")
      for relative, expected in data["dependency_guards"].items():
        target = core.safe_target(root, relative)
        if not target.is_file() or core.sha256(target) != expected:
          raise RuntimeError("Installed dependency differs: " + relative)
      require_loaded_firmware(root, data)
      selection_path = state_dir / "selection.json"
      selection = json.loads(selection_path.read_text())
      if selection.get("build_id") != BUILD_ID or selection.get("enabled") is not False:
        raise RuntimeError("Expected an installed READ_ONLY selection. Beta may already be selected; check --status.")
      activation.check_params(params)
      print(core.run_smoke(root))
      activation.require_awake_readonly(root, params)
      require_loaded_firmware(root, data)
      write_selection(state_dir, True)
      print("BETA_SELECTED: reboot once while parked to load the beta session. No CAN was sent by this command.")
      print("The physical LKAS press and all normal engagement checks remain required.")
    elif args.disable:
      # Stop selecting beta next session; do not force a running safety-mode change.
      write_selection(state_dir, False)
      print("READ_ONLY_SELECTED for the next onroad transition.")
    elif args.restore:
      require_inactive_panda(root)
      write_selection(state_dir, False)
      params.put_bool("JoystickDebugMode", False)
      with core.hold_updates(root, state_dir):
        core.restore(root, state_dir)
      core.resume_updates(root, state_dir)
      print("Previous manual package recovered with JoystickDebugMode OFF. Reboot.")

if __name__ == "__main__":
  try:
    main()
  except (RuntimeError, OSError, subprocess.SubprocessError, ValueError) as error:
    print("ERROR:", error, file=sys.stderr)
    sys.exit(1)
