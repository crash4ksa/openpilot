"""0.3.18: steering on by default, for a link install with no SSH step.

A fresh install (for example through installer.comma.ai) has no selection record,
and the car now comes up as the lateral beta instead of read-only. The record in
/data/azera-hg-beta-state/selection.json only turns steering off:

- no record file: lateral beta;
- "enabled": true, from any build: lateral beta;
- anything else ("enabled": false from --disable, a missing or non-boolean
  "enabled", an unreadable or malformed file): read-only.

Nothing else changes: the Panda firmware is the v0.3.17 image, steering still needs a
physical LKAS press, and the gain profile still comes from this build's record only.
The comma tools (hg_enable.py, hg_settings.py) follow the same rule.
"""
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
PORT = ROOT.parent  # hg_port
sys.path.insert(0, str(ROOT))
from bench_stack import synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg import beta_config as cfg, selection  # noqa: E402
from opendbc.car.hyundai_hg.fingerprint import fingerprint_read_only  # noqa: E402

FW_0317 = "c8c216451f11b6e0e8a544426c07efc320a27fb84925b5935c6ddb57543a05e7"

OFF_RECORDS = [
  {"build_id": "HG-LATERAL-BETA-0.3.18", "enabled": False},
  {"build_id": "HG-LATERAL-BETA-0.3.17", "enabled": False, "gain_profile": "C"},  # disabled before updating
  {"build_id": "HG-LATERAL-BETA-0.3.18"},                                        # no "enabled"
  {"build_id": "HG-LATERAL-BETA-0.3.18", "enabled": "yes"},                      # not a boolean
  {"build_id": "HG-LATERAL-BETA-0.3.18", "enabled": 1},
  ["not", "a", "record"],
]
ON_RECORDS = [
  {"build_id": "HG-LATERAL-BETA-0.3.18", "enabled": True},
  {"build_id": "HG-LATERAL-BETA-0.3.17", "enabled": True},
  {"build_id": "HG-LATERAL-BETA-0.3.11", "enabled": True, "gain_profile": "A"},
]


def candidate(monkeypatch, path):
  monkeypatch.setattr("opendbc.car.hyundai_hg.fingerprint.beta_selected", lambda: selection.beta_selected(path))
  return fingerprint_read_only(lambda **kwargs: [synthetic_inputs(0)])[0]


# --- version ------------------------------------------------------------------------

def test_on_by_default_and_manifests_agree():
  # v0.3.18 shipped the v0.3.17 image (FW_0317); v0.3.19 has its own (test_v0319.py).
  assert selection.BUILD_ID.startswith(("HG-LATERAL-BETA-0.3.", "HG-DUAL-SPAS-LKAS-0.4."))
  assert selection.ENABLED_BY_DEFAULT is True
  shas = {json.loads(m.read_text())["firmware"]["sha256"] for m in (PORT / "manifest.json", ROOT / "manifest.json")}
  assert len(shas) == 1 and len(FW_0317) == 64


# --- the selection rule ---------------------------------------------------------------

def test_no_record_is_the_lateral_beta(monkeypatch, tmp_path):
  path = tmp_path / "selection.json"
  assert not path.exists() and selection.beta_selected(path)
  assert candidate(monkeypatch, path) == "HYUNDAI_AZERA_HG_LATERAL_BETA"
  monkeypatch.setattr(selection, "selection_path", lambda: path)
  assert selection.beta_selected() and selection.selected_gain_profile() is None
  assert cfg.gain_profile(selection.selected_gain_profile()) == "B"


def test_missing_state_folder_is_the_lateral_beta(tmp_path):
  assert selection.beta_selected(tmp_path / "no-such-folder" / "selection.json")


@pytest.mark.parametrize("record", ON_RECORDS)
def test_enabled_record_from_any_build_is_the_lateral_beta(monkeypatch, tmp_path, record):
  path = tmp_path / "selection.json"
  path.write_text(json.dumps(record))
  assert selection.beta_selected(path) is True
  assert candidate(monkeypatch, path) == "HYUNDAI_AZERA_HG_LATERAL_BETA"


@pytest.mark.parametrize("record", OFF_RECORDS)
def test_any_other_record_keeps_the_car_read_only(monkeypatch, tmp_path, record):
  path = tmp_path / "selection.json"
  path.write_text(json.dumps(record))
  assert selection.beta_selected(path) is False
  assert candidate(monkeypatch, path) == "HYUNDAI_AZERA_HG_READ_ONLY"


@pytest.mark.parametrize("text", ["{not json", "", "null", "true", "[]"])
def test_unreadable_or_malformed_file_keeps_the_car_read_only(tmp_path, text):
  path = tmp_path / "selection.json"
  path.write_text(text)
  assert selection.beta_selected(path) is False


def test_unreadable_path_keeps_the_car_read_only(tmp_path):
  path = tmp_path / "selection.json"
  path.mkdir()  # a folder where the record should be: present, but cannot be read
  assert selection.beta_selected(path) is False


def test_gain_profile_comes_only_from_this_builds_record(tmp_path):
  path = tmp_path / "selection.json"
  path.write_text(json.dumps({"build_id": "HG-LATERAL-BETA-0.3.17", "enabled": True, "gain_profile": "C"}))
  assert selection.beta_selected(path) and selection.selected_gain_profile(path) is None
  path.write_text(json.dumps({"build_id": selection.BUILD_ID, "enabled": True, "gain_profile": "C"}))
  assert selection.selected_gain_profile(path) == "C"
  path.write_text(json.dumps({"build_id": selection.BUILD_ID, "enabled": False, "gain_profile": "C"}))
  assert not selection.beta_selected(path) and selection.selected_gain_profile(path) == "C"


def test_runtime_copy_matches_the_dev_source():
  dev = (ROOT / "opendbc_repo/opendbc/car/hyundai_hg/selection.py").read_bytes()
  assert (ROOT / "payload/opendbc_repo/opendbc/car/hyundai_hg/selection.py").read_bytes() == dev
  assert (PORT.parent / "opendbc_repo/opendbc/car/hyundai_hg/selection.py").read_bytes() == dev


# --- the comma tools follow the same rule --------------------------------------------

@pytest.fixture
def device(tmp_path):
  """A minimal /data with an openpilot checkout holding the tool and the car files."""
  data = tmp_path / "data"
  op = data / "openpilot"
  (op / "hg_port/tools").mkdir(parents=True)
  hg = op / "opendbc_repo/opendbc/car/hyundai_hg"
  hg.mkdir(parents=True)
  for name in ("hg_enable.py", "device_guard.py"):
    shutil.copy(PORT / "tools" / name, op / "hg_port/tools" / name)
  for name in ("selection.py", "beta_config.py"):
    shutil.copy(ROOT / "opendbc_repo/opendbc/car/hyundai_hg" / name, hg / name)
  return data


def enable_tool(data, *args):
  r = subprocess.run([sys.executable, str(data / "openpilot/hg_port/tools/hg_enable.py"), *args],
                     capture_output=True, text=True, timeout=60)
  return r.returncode, r.stdout + r.stderr


def record(data):
  return json.loads((data / "azera-hg-beta-state/selection.json").read_text())


def test_enable_tool_on_a_fresh_install(device):
  code, out = enable_tool(device, "--status")
  assert code == 0 and "none (steering on by default)" in out and "steering at next start: enabled" in out
  code, out = enable_tool(device, "--enable")
  assert code == 0 and "already enabled" in out
  assert not (device / "azera-hg-beta-state/selection.json").exists()  # nothing written, no guard run


def test_enable_tool_profile_keeps_steering_on(device):
  code, out = enable_tool(device, "--profile", "C")
  assert code == 0 and "BETA_SELECTED" in out
  assert record(device) == {"build_id": selection.BUILD_ID, "enabled": True, "gain_profile": "C"}
  assert selection.beta_selected(device / "azera-hg-beta-state/selection.json")


def test_enable_tool_disable_then_profile_stays_off(device):
  code, _ = enable_tool(device, "--disable")
  assert code == 0 and record(device)["enabled"] is False
  code, out = enable_tool(device, "--profile", "A")
  assert code == 0 and "READ_ONLY_SELECTED" in out and record(device)["enabled"] is False
  code, out = enable_tool(device, "--status")
  assert "steering at next start: read-only" in out
  assert not selection.beta_selected(device / "azera-hg-beta-state/selection.json")


def test_enable_tool_reenable_still_runs_the_parked_checks(device):
  enable_tool(device, "--disable")
  code, out = enable_tool(device, "--enable")  # the guard needs a live device; here it must refuse
  assert code != 0 and "Not enabled" in out and record(device)["enabled"] is False


def load_settings(data, monkeypatch):
  monkeypatch.setenv("HG_DATA", str(data))
  spec = importlib.util.spec_from_file_location("hg_settings_v0318", PORT / "tools/hg_settings.py")
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


@pytest.mark.parametrize("value", [None, "{bad", *map(json.dumps, OFF_RECORDS + ON_RECORDS)])
def test_settings_tool_agrees_with_selection(device, monkeypatch, value):
  path = device / "azera-hg-beta-state/selection.json"
  if value is not None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(value)
  settings = load_settings(device, monkeypatch)
  assert settings.steering_enabled() is selection.beta_selected(path)
  assert selection.BUILD_ID in (PORT / "tools/hg_settings.py").read_text()
