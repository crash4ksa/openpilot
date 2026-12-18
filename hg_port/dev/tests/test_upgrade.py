import json
from pathlib import Path
import shutil

import pytest

import installer_core as core
import upgrade
import install as cli
from tests.test_activation import Params, panda

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.fixture
def installed_previous(tmp_path, monkeypatch):
  root = tmp_path / "openpilot"
  shutil.copytree(PACKAGE / "reference", root)
  state_dir = tmp_path / "azera-hg-beta-state"
  backup = state_dir / "backups/original"
  old, new = upgrade.previous_manifest(), core.manifest()
  entries = []
  for entry in old["files"]:
    target = root / entry["path"]
    if entry["before_sha256"] is not None:
      dest = backup / entry["path"]
      dest.parent.mkdir(parents=True, exist_ok=True)
      shutil.copyfile(target, dest)
    source = PACKAGE / "previous_payload" / entry["path"]
    if not source.exists():
      source = PACKAGE / "payload" / entry["path"]
    assert core.sha256(source) == entry["after_sha256"]
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, target)
    entries.append(dict(entry, mode=0o644))
  core.save_json(state_dir / "state.json", {"status": "installed", "root": str(root),
    "backup": str(backup), "files": entries, "base_commit": old["base_commit"], "package_version": "0.3.10"})
  core.save_json(state_dir / "selection.json", {"build_id": "HG-LATERAL-BETA-0.3.11", "enabled": False})
  monkeypatch.setattr(core, "head", lambda _: old["base_commit"])
  monkeypatch.setattr(core, "run_smoke", lambda _: "test-only device import substitute")
  return root, state_dir, old, new


def assert_previous(root, state_dir, old):
  assert json.loads((state_dir / "state.json").read_text())["package_version"] == "0.3.10"
  for e in old["files"]:
    assert core.sha256(root / e["path"]) == e["after_sha256"]


def test_firmware_upgrade_cannot_enable_until_new_signature_is_loaded(installed_previous, monkeypatch):
  from contextlib import nullcontext
  root, state_dir, old, new = installed_previous
  params = Params()
  loaded = (root / "panda/board/obj/panda.bin.signed").read_bytes()
  params.data["PandaSignatures"] = loaded[-128:]
  checks = []
  monkeypatch.setattr(core, "device_params", lambda _: params)
  monkeypatch.setattr(core, "hold_updates", lambda *args: nullcontext())
  monkeypatch.setattr(cli.activation, "require_awake_readonly", lambda *args, **kwargs: checks.append(kwargs.get("allow_mock_upgrade", False)))
  monkeypatch.setattr(cli.sys, "argv", ["install.py", "--root", str(root), "--upgrade"])
  cli.main()
  monkeypatch.setattr(cli.sys, "argv", ["install.py", "--root", str(root), "--enable"])
  with pytest.raises(RuntimeError, match="Reboot"):
    cli.main()
  assert checks == [True]
  assert not json.loads((state_dir / "selection.json").read_text())["enabled"]
  # Model pandad observing the newly installed application after reboot.
  updated = (root / "panda/board/obj/panda.bin.signed").read_bytes()
  assert updated != loaded
  params.data["PandaSignatures"] = updated[-128:]
  cli.main()
  assert checks == [True, False]
  assert json.loads((state_dir / "selection.json").read_text()) == {"build_id": cli.BUILD_ID, "enabled": True}
  core.require_installed(root, state_dir)


def test_upgrade_keeps_original_backup_and_restore_contract(installed_previous):
  root, state_dir, old, new = installed_previous
  before = json.loads((state_dir / "state.json").read_text())
  calls = []
  upgrade.apply(root, state_dir, new, lambda: calls.append("awake_readonly_verified"))
  core.require_installed(root, state_dir)
  after = json.loads((state_dir / "state.json").read_text())
  assert calls == ["awake_readonly_verified"]
  assert after["backup"] == before["backup"] and after["package_version"] == "0.3.11"
  assert not json.loads((state_dir / "selection.json").read_text())["enabled"]
  params = root.parent / "params/d"
  params.mkdir(parents=True)
  (params / "IsOnroad").write_text("0")
  (params / "IsOffroad").write_text("1")
  core.restore(root, state_dir)
  core.preflight(root, new)


def test_explicit_bus_rollback_restores_exact_v036_and_keeps_readonly(installed_previous,monkeypatch):
  from contextlib import nullcontext
  root,state_dir,old,new=installed_previous
  upgrade.apply(root,state_dir,new,lambda:None)
  params=Params()
  params.data['PandaSignatures']=(root/'panda/board/obj/panda.bin.signed').read_bytes()[-128:]
  monkeypatch.setattr(core,'device_params',lambda _:params)
  monkeypatch.setattr(core,'hold_updates',lambda *args:nullcontext())
  monkeypatch.setattr(cli.activation,'require_awake_readonly',lambda *args:None)
  monkeypatch.setattr(cli.sys,'argv',['install.py','--root',str(root),'--rollback-buses'])
  cli.main()
  assert_previous(root,state_dir,old)
  assert not json.loads((state_dir/'selection.json').read_text())['enabled']


def test_newly_installed_guarded_dependency_keeps_original_backup(installed_previous, tmp_path, monkeypatch):
  root, state_dir, old, new = installed_previous
  path = "opendbc_repo/opendbc/car/hyundai_hg/parser.py"
  assert path in old['dependency_guards'] and path in new['dependency_guards']
  original = (root/path).read_bytes()
  import hashlib
  replacement = original + b"\n# test-only dependency promotion\n"
  package = tmp_path/'promotion-package'
  shutil.copytree(PACKAGE/'payload', package/'payload')
  shutil.copyfile(PACKAGE/'previous_manifest.json', package/'previous_manifest.json')
  monkeypatch.setattr(core, 'PACKAGE', package)
  payload = package/"payload"/path
  new = json.loads(json.dumps(new))
  new["files"].append({"path":path,"before_sha256":new["dependency_guards"].pop(path),"after_sha256":hashlib.sha256(replacement).hexdigest()})
  payload.parent.mkdir(parents=True,exist_ok=True)
  payload.write_bytes(replacement)
  core.save_json(package/'manifest.json',new)
  upgrade.apply(root,state_dir,new,lambda:None)
  state = json.loads((state_dir/'state.json').read_text())
  assert (Path(state['backup'])/path).read_bytes() == original
  assert (root/path).read_bytes() != original


def test_unrecognized_added_runtime_file_cannot_expand_rollback_contract(installed_previous):
  root,state_dir,old,new = installed_previous
  new=json.loads(json.dumps(new))
  new['files'].append({'path':'unknown.py','before_sha256':'invented','after_sha256':'invented'})
  with pytest.raises(RuntimeError,match='previously guarded dependency'):
    upgrade.preflight(root,state_dir,new)


def test_live_guard_failure_leaves_runtime_and_state_untouched(installed_previous):
  root, state_dir, old, new = installed_previous
  before = (state_dir / "state.json").read_bytes()
  def fail():
    raise RuntimeError("live MDPS/Panda fault")
  with pytest.raises(RuntimeError, match="live MDPS/Panda fault"):
    upgrade.apply(root, state_dir, new, fail)
  assert (state_dir / "state.json").read_bytes() == before
  assert not (state_dir / "upgrade_backups").exists()
  assert_previous(root, state_dir, old)


def test_failed_post_upgrade_verification_rolls_back_exactly(installed_previous, monkeypatch):
  root, state_dir, old, new = installed_previous
  before = (state_dir / "state.json").read_bytes()
  def fail(_):
    raise RuntimeError("post-install verification failed")
  monkeypatch.setattr(core, "run_smoke", fail)
  with pytest.raises(RuntimeError, match="verification failed"):
    upgrade.apply(root, state_dir, new, lambda: None)
  assert (state_dir / "state.json").read_bytes() == before
  assert_previous(root, state_dir, old)


@pytest.mark.parametrize("bad", ["runtime", "dependency", "backup", "state", "selection"])
def test_upgrade_refuses_unknown_or_active_inputs(installed_previous, bad):
  root, state_dir, old, new = installed_previous
  state = json.loads((state_dir / "state.json").read_text())
  if bad == "runtime": (root / old["files"][0]["path"]).write_text("user modification")
  elif bad == "dependency": (root / next(iter(old["dependency_guards"]))).write_text("modified dependency")
  elif bad == "backup":
    e = next(e for e in old["files"] if e["before_sha256"] is not None)
    (Path(state["backup"]) / e["path"]).write_text("damaged backup")
  elif bad == "state":
    state["files"][0]["after_sha256"] = "wrong"
    core.save_json(state_dir / "state.json", state)
  else:
    core.save_json(state_dir / "selection.json", {"build_id": "HG-LATERAL-BETA-0.3.11", "enabled": True})
  with pytest.raises(RuntimeError):
    upgrade.apply(root, state_dir, new, lambda: pytest.fail("Unexpected live check"))
  assert not (state_dir / "upgrade_backups").exists()


def interrupted_upgrade(root, state_dir, new, monkeypatch):
  real_write, real_rollback = core.atomic_write, core.rollback
  writes = []
  def fail_during_write(path, data, mode=0o644):
    if path.is_relative_to(root):
      writes.append(path)
      if len(writes) == 3:
        raise RuntimeError("simulated power interruption")
    return real_write(path, data, mode)
  def unavailable_rollback(*_):
    raise RuntimeError("device power lost before rollback")
  monkeypatch.setattr(core, "atomic_write", fail_during_write)
  monkeypatch.setattr(core, "rollback", unavailable_rollback)
  with pytest.raises(RuntimeError, match="power lost"):
    upgrade.apply(root, state_dir, new, lambda: None)
  monkeypatch.setattr(core, "atomic_write", real_write)
  monkeypatch.setattr(core, "rollback", real_rollback)
  assert json.loads((state_dir / "state.json").read_text())["status"] == "upgrading"


def test_interrupted_upgrade_can_restore_mixed_old_and_new_files(installed_previous, monkeypatch):
  root, state_dir, old, new = installed_previous
  before = (state_dir / "state.json").read_bytes()
  interrupted_upgrade(root, state_dir, new, monkeypatch)
  upgrade.recover(root, state_dir, new)
  assert (state_dir / "state.json").read_bytes() == before
  assert_previous(root, state_dir, old)


def test_recovery_preserves_user_changes_after_interruption(installed_previous, monkeypatch):
  root, state_dir, old, new = installed_previous
  interrupted_upgrade(root, state_dir, new, monkeypatch)
  changed = root / old["files"][0]["path"]
  changed.write_text("user edit after interruption")
  with pytest.raises(RuntimeError, match="Unknown changes"):
    upgrade.recover(root, state_dir, new)
  assert changed.read_text() == "user edit after interruption"


@pytest.mark.parametrize("failure", [None, "controls", "heartbeat", "power_save", "offroad", "joystick", "wrong_mode", "park", "firmware"])
def test_cli_prepare_selects_readonly_only_after_checks(installed_previous, monkeypatch, failure):
  root, state_dir, old, new = installed_previous
  old_selection = {"build_id": "HG-LATERAL-BETA-0.3.5", "enabled": True}
  core.save_json(state_dir / "selection.json", old_selection)
  old_state = (state_dir / "state.json").read_bytes()
  params, ps = Params(), panda(safetyModel="hyundaiHgExperimental", safetyParam=384)
  params.data["PandaSignatures"] = (root / "panda/board/obj/panda.bin.signed").read_bytes()[-128:]
  if failure == "controls": ps.controlsAllowed = True
  elif failure == "heartbeat": ps.heartbeatLost = True
  elif failure == "power_save": ps.powerSaveEnabled = True
  elif failure == "offroad": params.data["OffroadMode"] = True
  elif failure == "joystick": params.data["JoystickDebugMode"] = True
  elif failure == "wrong_mode": ps.safetyModel = "allOutput"
  elif failure == "firmware": params.data["PandaSignatures"] = b"old or unknown image"
  monkeypatch.setattr(core, "device_params", lambda _: params)
  monkeypatch.setattr(core, "require_dos", lambda _: ps)
  monkeypatch.setattr(core, "require_offroad", lambda _: pytest.fail("prepare must keep the camera awake"))
  def park(_):
    assert json.loads((state_dir / "selection.json").read_text()) == old_selection
    if failure == "park": raise RuntimeError("not parked")
  monkeypatch.setattr(cli, "require_parked", park)
  monkeypatch.setattr(cli.sys, "argv", ["install.py", "--root", str(root), "--prepare-upgrade"])
  if failure:
    with pytest.raises(RuntimeError): cli.main()
    assert json.loads((state_dir / "selection.json").read_text()) == old_selection
  else:
    cli.main()
    assert json.loads((state_dir / "selection.json").read_text()) == {"build_id": cli.BUILD_ID, "enabled": False}
  assert (state_dir / "state.json").read_bytes() == old_state
  assert_previous(root, state_dir, old)
