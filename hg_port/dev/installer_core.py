#!/usr/bin/env python3
"""Shared guarded file transactions for the HG beta installer."""

import argparse
from contextlib import contextmanager
from datetime import UTC, datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import stat
import signal
import subprocess
import sys
import tempfile
import time
import uuid


PACKAGE = Path(__file__).resolve().parent


def sha256(path):
  return hashlib.sha256(path.read_bytes()).hexdigest()


def atomic_write(path, data, mode=0o644):
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, temporary = tempfile.mkstemp(prefix=path.name + ".", dir=path.parent)
  try:
    with os.fdopen(fd, "wb") as stream:
      stream.write(data)
      stream.flush()
      os.fsync(stream.fileno())
    os.chmod(temporary, mode)
    os.replace(temporary, path)
  finally:
    if os.path.exists(temporary):
      os.unlink(temporary)


def save_json(path, data):
  atomic_write(path, (json.dumps(data, indent=2, sort_keys=True) + "\n").encode())


def safe_target(root, relative):
  path = root / relative
  if not path.resolve().is_relative_to(root.resolve()) or path.is_symlink():
    raise RuntimeError(f"Unexpected symlink or path outside project: {relative}")
  return path


def head(root):
  return subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()


def require_offroad(root):
  params = root.parent / "params/d"
  if (params / "IsOnroad").is_file() and (params / "IsOnroad").read_bytes().strip() == b"1":
    raise RuntimeError("Car is onroad. Apply/restore only while stationary on the offroad screen.")
  if not (params / "IsOffroad").is_file() or (params / "IsOffroad").read_bytes().strip() != b"1":
    raise RuntimeError("Offroad state is not confirmed. Wait for the offroad screen before applying/restoring.")


def manifest():
  data = json.loads((PACKAGE / "manifest.json").read_text())
  for entry in data["files"]:
    path = safe_target(PACKAGE / "payload", entry["path"])
    if not path.is_file() or sha256(path) != entry["after_sha256"]:
      raise RuntimeError(f"Package integrity check failed: {entry['path']}")
  return data


def preflight(root, data):
  if head(root) != data["base_commit"]:
    raise RuntimeError(f"Wrong base commit. Required: {data['base_commit']}; found: {head(root)}")
  for entry in data["files"]:
    target = safe_target(root, entry["path"])
    expected = entry["before_sha256"]
    if expected is None:
      if target.exists():
        raise RuntimeError(f"New file already exists; refusing to overwrite: {entry['path']}")
    elif not target.is_file():
      raise RuntimeError(f"Base file missing; your changes were not touched: {entry['path']}")
    elif sha256(target) != expected:
      raise RuntimeError(f"Base file differs; your changes were not touched: {entry['path']}")
  for relative, expected in data["dependency_guards"].items():
    target = safe_target(root, relative)
    if not target.is_file() or sha256(target) != expected:
      raise RuntimeError(f"Dependency differs from the verified base: {relative}")


def device_params(root):
  sys.path.insert(0, str(root.parent))
  from openpilot.common.params import Params
  return Params(str(root.parent / "params"))


def require_dos(root, ignition_off=False):
  schema = root / "cereal/car.capnp"
  if not schema.is_symlink() or schema.resolve() != (root / "opendbc_repo/opendbc/car/car.capnp").resolve():
    raise RuntimeError("Unexpected cereal car schema link; the pinned layout is required.")
  sys.path[:0] = [str(root), str(root.parent)]
  import cereal.messaging as messaging
  sm = messaging.SubMaster(["pandaStates"])
  deadline = time.monotonic() + 5
  while time.monotonic() < deadline:
    sm.update(200)
    if sm.alive["pandaStates"] and len(sm["pandaStates"]):
      break
  if not sm.alive["pandaStates"] or len(sm["pandaStates"]) != 1:
    raise RuntimeError("One fresh Panda is required; run this on the comma with manager running.")
  ps = sm["pandaStates"][0]
  if str(ps.pandaType) != "dos":
    raise RuntimeError("This F4 firmware package is only for the original comma three (DOS).")
  if list(ps.faults):
    raise RuntimeError("Panda reports active faults: " + ", ".join(str(f) for f in ps.faults))
  if ignition_off and (ps.ignitionLine or ps.ignitionCan):
    raise RuntimeError("Panda still reports ignition ON; switch the vehicle off first.")
  return ps


def require_installed(root, state_dir):
  data = manifest()
  state = json.loads((state_dir / "state.json").read_text())
  if state["status"] != "installed" or state["root"] != str(root):
    raise RuntimeError("A matching installed package is required.")
  for entry in data["files"]:
    p = safe_target(root, entry["path"])
    if not p.is_file() or sha256(p) != entry["after_sha256"]:
      raise RuntimeError("Installed file differs: " + entry["path"])


def stop_updater(root, proc_root=Path("/proc")):
  # Match the exact title set by manager's Python launcher and this checkout.
  # Do not use pkill patterns: they can also match a calling shell.
  for process in proc_root.iterdir():
    if not process.name.isdecimal():
      continue
    try:
      title = (process / "cmdline").read_bytes().split(b"\0", 1)[0].strip()
      if title != b"system.updated.updated":
        continue
      if not (process / "cwd").resolve().is_relative_to(root.resolve()):
        continue
      os.kill(int(process.name), signal.SIGINT)
    except (FileNotFoundError, ProcessLookupError):
      continue


def updater_lock_path():
  return Path(os.environ.get("UPDATER_LOCK_FILE", "/tmp/safe_staging_overlay.lock"))


def resume_updates(root, state_dir):
  path = state_dir / "update_hold.json"
  if not path.exists():
    return
  hold = json.loads(path.read_text())
  if hold.get("root") != str(root):
    raise RuntimeError("Update hold belongs to another checkout.")
  if hold.get("active"):
    device_params(root).put_bool("DisableUpdates", hold["previous_disabled"])
    hold["active"] = False
    save_json(path, hold)
    print("UPDATES: previous DisableUpdates setting restored.")


@contextmanager
def hold_updates(root, state_dir):
  path = state_dir / "update_hold.json"
  params = device_params(root)
  hold = json.loads(path.read_text()) if path.exists() else None
  already_held = bool(hold and hold.get("active"))
  if already_held and hold.get("root") != str(root):
    raise RuntimeError("Update hold belongs to another checkout.")
  if not already_held:
    hold = {"root": str(root), "active": True,
            "previous_disabled": params.get_bool("DisableUpdates")}
    save_json(path, hold)
  params.put_bool("DisableUpdates", True)
  entered = False
  try:
    stop_updater(root)
    with updater_lock_path().open("a") as lock:
      deadline = time.monotonic() + 10
      while True:
        try:
          fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
          break
        except BlockingIOError:
          if time.monotonic() >= deadline:
            raise RuntimeError("Updater did not stop; no patch files were changed.") from None
          time.sleep(0.1)

      # A previously finalized update can still activate with updates disabled.
      # Invalidate only its activation markers; preserve the staged checkout.
      staging = Path(os.environ.get("UPDATER_STAGING_ROOT", str(root.parent / "safe_staging")))
      markers = [root / ".overlay_init", staging / "finalized/.overlay_consistent"]
      for marker in markers:
        if marker.is_symlink() or (marker.exists() and not marker.is_file()):
          raise RuntimeError(f"Unexpected update marker: {marker}")
      archive = state_dir / "blocked_updates" / uuid.uuid4().hex
      for i, marker in enumerate(markers):
        if marker.exists():
          archive.mkdir(parents=True, exist_ok=True)
          marker.rename(archive / f"{i}_{marker.name}")
      print("UPDATES: paused while HG patch is installed; queued activation invalidated.")
      entered = True
      yield
  except BaseException:
    if not entered and not already_held:
      resume_updates(root, state_dir)
    raise


def repair_preflight(root, data, state_dir):
  require_offroad(root)
  if head(root) != data["base_commit"]:
    raise RuntimeError(f"Wrong base commit. Required: {data['base_commit']}; found: {head(root)}")
  path = state_dir / "state.json"
  if not path.is_file():
    raise RuntimeError("No prior installation state. Use --apply for a fresh installation.")
  state = json.loads(path.read_text())
  if state.get("root") != str(root) or state.get("status") not in ("installed", "applying"):
    raise RuntimeError("No matching installation to repair.")
  if state.get("base_commit") != data["base_commit"]:
    raise RuntimeError("Installation record has a different base commit.")
  expected = {e["path"]: (e["before_sha256"], e["after_sha256"]) for e in data["files"]}
  recorded = {e["path"]: (e["before_sha256"], e["after_sha256"]) for e in state["files"]}
  if expected != recorded or len(state["files"]) != len(expected):
    raise RuntimeError("Installation record does not match this package.")
  backup = Path(state["backup"])
  if not backup.resolve().is_relative_to((state_dir / "backups").resolve()):
    raise RuntimeError("Original backup is outside the installation state directory.")
  for entry in state["files"]:
    target = safe_target(root, entry["path"])
    if target.exists() and not target.is_file():
      raise RuntimeError(f"Unexpected target type: {entry['path']}")
    actual = sha256(target) if target.is_file() else None
    if actual not in (entry["before_sha256"], entry["after_sha256"]):
      raise RuntimeError(f"Unknown file contents; refusing to overwrite: {entry['path']}")
    if entry["before_sha256"] is not None:
      original = safe_target(backup, entry["path"])
      if not original.is_file() or sha256(original) != entry["before_sha256"]:
        raise RuntimeError(f"Original backup is missing or damaged: {entry['path']}")
  for relative, expected_hash in data["dependency_guards"].items():
    target = safe_target(root, relative)
    if not target.is_file() or sha256(target) != expected_hash:
      raise RuntimeError(f"Dependency differs from the verified base: {relative}")
  return state


def repair(root, data, state_dir):
  state = repair_preflight(root, data, state_dir)
  state_path = state_dir / "state.json"
  state_before = state_path.read_bytes()
  snapshot = state_dir / "repair_snapshots" / uuid.uuid4().hex
  atomic_write(snapshot / "state.before.json", state_before)
  entries = []
  for entry in state["files"]:
    target = safe_target(root, entry["path"])
    saved = dict(entry)
    saved["before_sha256"] = sha256(target) if target.is_file() else None
    saved["mode"] = stat.S_IMODE(target.stat().st_mode) if target.exists() else entry["mode"]
    if target.is_file():
      atomic_write(snapshot / entry["path"], target.read_bytes(), saved["mode"])
    entries.append(saved)
  save_json(snapshot / "files.json", entries)
  state["status"] = "applying"
  state["last_repair_snapshot"] = str(snapshot)
  save_json(state_path, state)
  try:
    for entry in state["files"]:
      atomic_write(safe_target(root, entry["path"]), (PACKAGE / "payload" / entry["path"]).read_bytes(), entry["mode"])
    result = run_smoke(root)
  except BaseException:
    rollback(root, snapshot, entries)
    atomic_write(state_path, state_before)
    raise
  state["status"] = "installed"
  save_json(state_path, state)
  print(result)
  print("REPAIRED: HG manual-test files restored; original backup preserved.")
  print("BACKUP:", state["backup"])
  print("Reboot to load HG in the manager and its child processes.")


def run_smoke(root):
  result = subprocess.run([sys.executable, str(PACKAGE / "verify.py"), "--root", str(root)],
                          text=True, capture_output=True, timeout=60, cwd=root)
  if result.returncode:
    raise RuntimeError("HG import/encoding smoke check failed:\n" + result.stdout + result.stderr)
  return result.stdout.strip()


def rollback(root, backup, entries):
  # Validate every backup before changing any destination.
  for entry in entries:
    if entry["before_sha256"] is not None:
      source = safe_target(backup, entry["path"])
      if not source.is_file() or sha256(source) != entry["before_sha256"]:
        raise RuntimeError(f"Backup is missing or damaged: {entry['path']}")
  for entry in reversed(entries):
    target = safe_target(root, entry["path"])
    if entry["before_sha256"] is None:
      if target.exists():
        target.unlink()
    else:
      atomic_write(target, (backup / entry["path"]).read_bytes(), entry["mode"])


def apply(root, data, state_dir):
  state_path = state_dir / "state.json"
  if state_path.exists() and json.loads(state_path.read_text())["status"] != "restored":
    raise RuntimeError("An installation or unfinished transaction already exists. Use --status or --restore.")
  require_offroad(root)
  preflight(root, data)
  name = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8]
  backup = state_dir / "backups" / name
  entries = []
  for source in data["files"]:
    entry = dict(source)
    target = safe_target(root, entry["path"])
    entry["mode"] = stat.S_IMODE(target.stat().st_mode) if target.exists() else 0o644
    if entry["before_sha256"] is not None:
      atomic_write(backup / entry["path"], target.read_bytes(), entry["mode"])
    entries.append(entry)
  state = {"status": "applying", "root": str(root), "backup": str(backup), "files": entries,
           "base_commit": data["base_commit"], "package_version": data["version"]}
  save_json(state_path, state)
  try:
    for entry in entries:
      atomic_write(safe_target(root, entry["path"]), (PACKAGE / "payload" / entry["path"]).read_bytes(), entry["mode"])
    result = run_smoke(root)
  except BaseException:
    rollback(root, backup, entries)
    state["status"] = "restored"
    save_json(state_path, state)
    raise
  state["status"] = "installed"
  save_json(state_path, state)
  print(result)
  print("INSTALLED: HG lateral beta code and F4 application image; bootstub file unchanged.")
  print("BACKUP:", backup)
  print("JoystickDebugMode remains OFF. Beta selection is separate from installation.")


def restore(root, state_dir):
  require_offroad(root)
  state_path = state_dir / "state.json"
  state = json.loads(state_path.read_text())
  if state["root"] != str(root) or state["status"] not in ("installed", "applying"):
    raise RuntimeError("No matching active installation to restore.")
  for entry in state["files"]:
    target = safe_target(root, entry["path"])
    actual = sha256(target) if target.is_file() else None
    expected = {entry["after_sha256"]}
    if state["status"] == "applying":
      expected.add(entry["before_sha256"])
    if actual not in expected:
      raise RuntimeError(f"File changed after install; refusing to overwrite: {entry['path']}")
  rollback(root, Path(state["backup"]), state["files"])
  state["status"] = "restored"
  save_json(state_path, state)
  print("RESTORED: previous files and F4 application image recovered. Reboot the device.")

