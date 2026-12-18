import importlib.util
import json
from pathlib import Path
import shutil

import pytest


PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("hg_test_installer", PACKAGE / "installer_core.py")
installer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(installer)


@pytest.fixture
def target(tmp_path, monkeypatch):
  root = tmp_path / "openpilot"
  shutil.copytree(PACKAGE / "reference", root)
  params = tmp_path / "params/d"
  params.mkdir(parents=True)
  (params / "IsOnroad").write_bytes(b"0")
  (params / "IsOffroad").write_bytes(b"1")
  manifest = installer.manifest()
  monkeypatch.setattr(installer, "head", lambda _: manifest["base_commit"])
  monkeypatch.setattr(installer, "run_smoke", lambda _: "SMOKE MOCKED FOR FILE TRANSACTION")
  return root, manifest, tmp_path / "hg-state"


def test_install_and_restore_preserve_exact_previous_bytes(target):
  root, data, state_dir = target
  untouched = root / "notes.txt"
  untouched.write_text("leave this alone")
  installer.preflight(root, data)
  installer.apply(root, data, state_dir)
  installer.require_installed(root, state_dir)
  installer.restore(root, state_dir)
  installer.preflight(root, data)
  assert untouched.read_text() == "leave this alone"
  for entry in data["files"]:
    p = root / entry["path"]
    if entry["before_sha256"] is None:
      assert not p.exists()
    else:
      assert installer.sha256(p) == entry["before_sha256"]


@pytest.mark.parametrize("condition", ["wrong_head", "changed_file", "changed_dependency", "existing_new", "symlink"])
def test_preflight_refuses_unexpected_inputs(target, monkeypatch, condition):
  root, data, _ = target
  first = root / next(e["path"] for e in data["files"] if e["before_sha256"] is not None)
  if condition == "wrong_head":
    monkeypatch.setattr(installer, "head", lambda _: "not-the-pinned-commit")
  elif condition == "changed_file":
    first.write_text("user edit")
  elif condition == "changed_dependency":
    (root / next(iter(data["dependency_guards"]))).write_text("user dependency edit")
  elif condition == "existing_new":
    p = root / next(e["path"] for e in data["files"] if e["before_sha256"] is None)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text("pre-existing")
  else:
    first.unlink()
    outside = root.parent / "outside.py"
    outside.write_text("outside")
    first.symlink_to(outside)
  with pytest.raises(RuntimeError):
    installer.preflight(root, data)


def test_failed_smoke_rolls_back_firmware_and_code(target, monkeypatch):
  root, data, state_dir = target

  def fail(_):
    raise RuntimeError("simulated failed imports")
  monkeypatch.setattr(installer, "run_smoke", fail)
  with pytest.raises(RuntimeError, match="simulated"):
    installer.apply(root, data, state_dir)
  installer.preflight(root, data)
  assert json.loads((state_dir / "state.json").read_text())["status"] == "restored"


def test_modified_installed_files_are_not_overwritten(target):
  root, data, state_dir = target
  installer.apply(root, data, state_dir)
  p = root / data["files"][0]["path"]
  p.write_text("later user edit")
  with pytest.raises(RuntimeError, match="changed after install"):
    installer.restore(root, state_dir)
  assert p.read_text() == "later user edit"


def test_bad_backup_prevents_any_restore_write(target):
  root, data, state_dir = target
  installer.apply(root, data, state_dir)
  state = json.loads((state_dir / "state.json").read_text())
  backed_up = next(e["path"] for e in data["files"] if e["before_sha256"] is not None)
  (Path(state["backup"]) / backed_up).write_text("bad")
  with pytest.raises(RuntimeError, match="Backup"):
    installer.restore(root, state_dir)
  for e in data["files"]:
    assert installer.sha256(root / e["path"]) == e["after_sha256"]


@pytest.mark.parametrize("onroad,offroad", [(b"1", b"1"), (b"0", b"0")])
def test_mutation_requires_confirmed_offroad(target, onroad, offroad):
  root, data, state_dir = target
  (root.parent / "params/d/IsOnroad").write_bytes(onroad)
  (root.parent / "params/d/IsOffroad").write_bytes(offroad)
  with pytest.raises(RuntimeError):
    installer.apply(root, data, state_dir)
  installer.preflight(root, data)


def test_f4_signature_and_payload_identity():
  from verify import verify_firmware
  data = installer.manifest()
  verify_firmware(PACKAGE / "payload/panda/board/obj/panda.bin.signed", data["firmware"])
  assert (PACKAGE / "opendbc_repo/opendbc/car/hyundai_hg/hg_controller.py").read_bytes() == (PACKAGE / "payload/opendbc_repo/opendbc/car/hyundai_hg/hg_controller.py").read_bytes()
  assert (PACKAGE / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h").read_bytes() == (PACKAGE / "payload/opendbc_repo/opendbc/safety/modes/hyundai_hg.h").read_bytes()

@pytest.mark.parametrize("build_sources_exist", [False, True])
def test_release_export_needs_no_panda_build_sources(target, build_sources_exist):
  root, data, state_dir = target
  paths = ("panda/SConscript", "panda/board/main_comms.h")
  contents = b"user-owned build source: preserve exactly\n"
  for relative in paths:
    p = root / relative
    if build_sources_exist:
      p.parent.mkdir(parents=True, exist_ok=True)
      p.write_bytes(contents)
    else:
      p.unlink(missing_ok=True)
  assert not set(paths) & {e["path"] for e in data["files"]}
  assert not set(paths) & data["dependency_guards"].keys()
  assert "panda/board/obj/panda.bin.signed" in {e["path"] for e in data["files"]}
  installer.preflight(root, data)
  installer.apply(root, data, state_dir)
  installer.require_installed(root, state_dir)
  installer.restore(root, state_dir)
  installer.preflight(root, data)
  for relative in paths:
    p = root / relative
    if build_sources_exist:
      assert p.read_bytes() == contents
    else:
      assert not p.exists()

def test_missing_runtime_file_still_blocks_install(target):
  root, data, state_dir = target
  p = root / "panda/board/obj/panda.bin.signed"
  p.unlink()
  with pytest.raises(RuntimeError, match="Base file missing"):
    installer.apply(root, data, state_dir)
  assert not (state_dir / "state.json").exists()
