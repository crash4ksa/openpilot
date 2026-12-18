"""Exact v0.3.10 -> v0.3.11 transaction; preserves the original backup.

The caller stages the new selection OFF and supplies the parked live guard.
No Panda API, actuator or CAN publisher is used by this file transaction.
"""
import json
from pathlib import Path
import stat
import uuid

import installer_core as core


def previous_manifest():
  return json.loads((core.PACKAGE / "previous_manifest.json").read_text())


def preflight(root, state_dir, new):
  old = previous_manifest()
  if core.head(root) != old["base_commit"] or new["base_commit"] != old["base_commit"]:
    raise RuntimeError("Wrong upgrade base commit.")
  state = json.loads((state_dir / "state.json").read_text())
  if state.get("status") == "upgrading":
    raise RuntimeError("An interrupted upgrade exists. Use --recover-upgrade while parked in read-only mode.")
  if state.get("status") != "installed" or state.get("root") != str(root):
    raise RuntimeError("A matching installed v0.3.10 is required for this upgrade.")
  if state.get('package_version') != old['version']:
    raise RuntimeError('Installation version differs from the exact previous manifest')
  recorded = {e["path"]: (e["before_sha256"], e["after_sha256"]) for e in state["files"]}
  expected = {e["path"]: (e["before_sha256"], e["after_sha256"]) for e in old["files"]}
  if recorded != expected or len(state["files"]) != len(old["files"]):
    raise RuntimeError("Installation record is not the exact v0.3.10 being upgraded.")
  originals = {e["path"]: e["before_sha256"] for e in old["files"]}
  updated_originals = {e["path"]: e["before_sha256"] for e in new["files"]}
  if any(updated_originals.get(path) != value for path, value in originals.items()) or not set(originals) <= set(updated_originals):
    raise RuntimeError("Upgrade would change the original rollback contract.")
  for path in updated_originals.keys() - originals.keys():
    if updated_originals[path] is None or updated_originals[path] != old["dependency_guards"].get(path):
      raise RuntimeError("New runtime file is not an exact previously guarded dependency: " + path)
  backup = Path(state["backup"])
  if not backup.resolve().is_relative_to((state_dir / "backups").resolve()):
    raise RuntimeError("Original backup is outside the state directory.")
  for entry in old["files"]:
    target = core.safe_target(root, entry["path"])
    if not target.is_file() or core.sha256(target) != entry["after_sha256"]:
      raise RuntimeError("Installed v0.3.10 file differs: " + entry["path"])
    if entry["before_sha256"] is not None:
      original = core.safe_target(backup, entry["path"])
      if not original.is_file() or core.sha256(original) != entry["before_sha256"]:
        raise RuntimeError("Original rollback backup is missing/damaged: " + entry["path"])
  for rel, expected_hash in (old["dependency_guards"] | new["dependency_guards"]).items():
    target = core.safe_target(root, rel)
    if not target.is_file() or core.sha256(target) != expected_hash:
      raise RuntimeError("Upgrade dependency differs: " + rel)
  return state


def require_readonly_selection(state_dir):
  selection = json.loads((state_dir / "selection.json").read_text())
  if selection != {"build_id": core.manifest()['build_id'], "enabled": False}:
    raise RuntimeError("The new build must be staged OFF before the guarded file transaction.")


def apply(root, state_dir, new, live_check):
  prior = preflight(root, state_dir, new)
  require_readonly_selection(state_dir)
  # Caller supplies the same verified awake/read-only guard used by --enable.
  # It is called here before any installed file or transaction state is changed.
  live_check()
  # Promote only exact prior guarded dependencies into installed files. Their
  # original contents are preserved before any runtime or transaction changes.
  old_paths = {e["path"] for e in previous_manifest()["files"]}
  for entry in new["files"]:
    if entry["path"] not in old_paths:
      original = core.safe_target(Path(prior["backup"]), entry["path"])
      if original.exists():
        if core.sha256(original) != entry["before_sha256"]:
          raise RuntimeError("Added dependency backup differs: " + entry["path"])
      else:
        target = core.safe_target(root, entry["path"])
        core.atomic_write(original, target.read_bytes(), stat.S_IMODE(target.stat().st_mode))
  snapshot = state_dir / "upgrade_backups" / uuid.uuid4().hex
  old_state = (state_dir / "state.json").read_bytes()
  core.atomic_write(snapshot / "prior_state.json", old_state)
  entries = []
  for entry in new["files"]:
    target = core.safe_target(root, entry["path"])
    saved = dict(entry, before_sha256=core.sha256(target), mode=stat.S_IMODE(target.stat().st_mode))
    core.atomic_write(snapshot / entry["path"], target.read_bytes(), saved["mode"])
    entries.append(saved)
  core.save_json(snapshot / "files.json", entries)
  state = dict(prior, status="upgrading", upgrade_snapshot=str(snapshot))
  core.save_json(state_dir / "state.json", state)
  try:
    for entry in entries:
      core.atomic_write(core.safe_target(root, entry["path"]),
                        (core.PACKAGE / "payload" / entry["path"]).read_bytes(), entry["mode"])
    result = core.run_smoke(root)
    modes = {e["path"]: e["mode"] for e in entries}
    state["files"] = [dict(e, mode=modes[e["path"]]) for e in new["files"]]
    state["status"], state["package_version"] = "installed", new["version"]
    core.save_json(state_dir / "state.json", state)
  except BaseException:
    core.rollback(root, snapshot, entries)
    core.atomic_write(state_dir / "state.json", old_state)
    raise
  print(result)
  print("UPGRADED: v0.3.11 permanent dual speed floor, camera-independent controller; selection staged OFF.")
  print("UPGRADE_SNAPSHOT:", snapshot)
  print("ORIGINAL_BACKUP:", prior["backup"])
  print("Runtime transaction complete; deploy.py will finish the next-boot selection.")


def recover(root, state_dir, new):
  state = json.loads((state_dir / "state.json").read_text())
  if state.get("status") != "upgrading" or state.get("root") != str(root):
    raise RuntimeError("There is no matching interrupted upgrade to recover.")
  require_readonly_selection(state_dir)
  snapshot = Path(state["upgrade_snapshot"])
  if not snapshot.resolve().is_relative_to((state_dir / "upgrade_backups").resolve()):
    raise RuntimeError("Unexpected upgrade snapshot path.")
  entries = json.loads((snapshot / "files.json").read_text())
  old = previous_manifest()
  prior_expected = {e["path"]: e["after_sha256"] for e in old["files"]}
  expected = dict(prior_expected)
  for e in new["files"]:
    if e["path"] not in expected:
      if e["before_sha256"] != old["dependency_guards"].get(e["path"]):
        raise RuntimeError("Recovery added dependency differs.")
      expected[e["path"]] = e["before_sha256"]
  after = {e["path"]: e["after_sha256"] for e in new["files"]}
  if len(entries) != len(expected) or {e["path"] for e in entries} != set(expected):
    raise RuntimeError("Upgrade snapshot file list differs.")
  prior_bytes = (snapshot / "prior_state.json").read_bytes()
  prior = json.loads(prior_bytes)
  if prior.get("root") != str(root) or prior.get("status") != "installed":
    raise RuntimeError("Unexpected prior installation record.")
  if {e["path"]: e["after_sha256"] for e in prior["files"]} != prior_expected:
    raise RuntimeError("Prior installation hashes differ.")
  for e in entries:
    if e["before_sha256"] != expected[e["path"]] or e["after_sha256"] != after[e["path"]]:
      raise RuntimeError("Upgrade snapshot hashes differ.")
    target = core.safe_target(root, e["path"])
    if not target.is_file() or core.sha256(target) not in (e["before_sha256"], e["after_sha256"]):
      raise RuntimeError("Unknown changes after interrupted upgrade: " + e["path"])
  core.rollback(root, snapshot, entries)
  core.atomic_write(state_dir / "state.json", prior_bytes)
  print("RECOVERED: exact v0.3.10 files and state; selection remains OFF pending caller recovery.")
