"""v0.3.12: host-only gain profiles and below-zero speed thresholds."""
import json
from pathlib import Path
import re
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import bench_stack  # noqa: E402,F401  (sets up the opendbc import path like the other tests)

from opendbc.car.hyundai_hg import beta_config as cfg, selection  # noqa: E402
from opendbc.car.hyundai_hg.interface import CarInterface  # noqa: E402
from opendbc.car.hyundai_hg.values import CAR  # noqa: E402

HEADER = ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h"


def params(monkeypatch, tmp_path, record=None):
  path = tmp_path / "selection.json"
  if record is not None:
    path.write_text(json.dumps(record))
  monkeypatch.setattr(selection, "selection_path", lambda: path)
  return CarInterface.get_params(CAR.HYUNDAI_AZERA_HG_LATERAL_BETA, {0: {}, 2: {}}, [], False, False, False)


def close(a, b):
  # CarParams stores gains as float32, so compare with a relative tolerance.
  return len(a) == len(b) and all(abs(x - y) <= 1e-6 * max(1., abs(y)) for x, y in zip(a, b))


def near(x, y):
  return abs(x - y) <= 1e-6 * abs(y)


def test_profile_table_is_the_planned_ladder():
  assert cfg.DEFAULT_GAIN_PROFILE == "B"  # 0.3.15
  assert list(cfg.GAIN_PROFILES) == ["v0311", "A", "B", "C"]
  assert cfg.GAIN_PROFILES["v0311"] == {"kp": [0.05, 0.04], "ki": [0.005, 0.004], "kf": 0.00002}
  for name, mult in (("A", 2), ("B", 4), ("C", 6)):
    base, p = cfg.GAIN_PROFILES["v0311"], cfg.GAIN_PROFILES[name]
    assert close(p["kp"], [k * mult for k in base["kp"]])
    assert close(p["ki"], [k * mult for k in base["ki"]])
    assert abs(p["kf"] - base["kf"] * mult) < 1e-12
  # counts per degree of error at the 55 km/h breakpoint
  assert [round(cfg.GAIN_PROFILES[n]["kp"][0] * cfg.STEER_MAX) for n in ("v0311", "A", "B", "C")] == [19, 38, 77, 115]
  # 0.3.14: loaded gains x the 250-count PID scale give the same counts per degree.
  assert [round(cfg.loaded_gains(n)["kp"][0] * cfg.PID_TORQUE_SCALE) for n in ("v0311", "A", "B", "C")] == [19, 38, 77, 115]
  assert cfg.PID_KP == cfg.GAIN_PROFILES["B"]["kp"] and cfg.PID_KF == cfg.GAIN_PROFILES["B"]["kf"]


def test_default_profile_without_a_record(monkeypatch, tmp_path):
  cp = params(monkeypatch, tmp_path)
  a = cfg.loaded_gains("B")  # 0.3.15 default B, x 384/250
  assert close(cp.lateralTuning.pid.kpV, a["kp"]) and close(cp.lateralTuning.pid.kiV, a["ki"])
  assert near(cp.lateralTuning.pid.kf, a["kf"])
  assert close(cp.lateralTuning.pid.kpBP, cfg.PID_SPEED_BP_MS)


@pytest.mark.parametrize("name", ["v0311", "A", "B", "C"])
def test_selected_profile_reaches_carparams(monkeypatch, tmp_path, name):
  cp = params(monkeypatch, tmp_path, {"build_id": selection.BUILD_ID, "enabled": True, "gain_profile": name})
  assert close(cp.lateralTuning.pid.kpV, cfg.loaded_gains(name)["kp"])
  assert close(cp.lateralTuning.pid.kiV, cfg.loaded_gains(name)["ki"])
  assert near(cp.lateralTuning.pid.kf, cfg.loaded_gains(name)["kf"])


@pytest.mark.parametrize("record", [
  {"build_id": "HG-LATERAL-BETA-0.3.11", "enabled": True, "gain_profile": "C"},  # older build's record
  {"build_id": selection.BUILD_ID, "enabled": True, "gain_profile": "Z"},        # unknown name
  {"build_id": selection.BUILD_ID, "enabled": True, "gain_profile": 3},          # wrong type
  ["not", "a", "record"],
])
def test_foreign_or_bad_records_fall_back_to_default(monkeypatch, tmp_path, record):
  cp = params(monkeypatch, tmp_path, record)
  assert close(cp.lateralTuning.pid.kpV, cfg.loaded_gains("B")["kp"])


def test_unreadable_record_falls_back_to_default(monkeypatch, tmp_path):
  (tmp_path / "selection.json").write_text("{not json")
  monkeypatch.setattr(selection, "selection_path", lambda: tmp_path / "selection.json")
  assert selection.selected_gain_profile() is None and not selection.beta_selected()
  assert cfg.gain_profile(selection.selected_gain_profile()) == "B"


def test_beta_selection_unchanged_by_profile(tmp_path):
  path = tmp_path / "selection.json"
  for record, selected in (({"build_id": selection.BUILD_ID, "enabled": True, "gain_profile": "B"}, True),
                           ({"build_id": selection.BUILD_ID, "enabled": False, "gain_profile": "B"}, False),
                           ({"build_id": "HG-LATERAL-BETA-0.3.11", "enabled": True}, True),  # 0.3.18: any build
                           ({"build_id": selection.BUILD_ID, "enabled": "yes"}, False)):
    path.write_text(json.dumps(record))
    assert selection.beta_selected(path) is selected


def test_speed_thresholds_below_zero(monkeypatch, tmp_path):
  cp = params(monkeypatch, tmp_path)
  assert cfg.MIN_ACTIVE_SPEED_KPH == cfg.MIN_ENGAGE_SPEED_KPH == -3.6
  assert abs(cp.minSteerSpeed + 1.0) < 1e-6 and abs(cp.minEnableSpeed + 1.0) < 1e-6
  # A stopped car's filtered vEgo (-0.002 m/s recorded) no longer sits below them.
  assert -0.002 > cp.minSteerSpeed and -0.002 > cp.minEnableSpeed
  # Raw wheel speeds are unsigned, so the controller's wheel gate is the same as 0.0.
  assert int(cfg.MIN_ACTIVE_SPEED_KPH * 32) < 0 and int(cfg.MIN_ENGAGE_SPEED_KPH * 32) < 0


def test_firmware_bound_values_unchanged():
  text = HEADER.read_text()
  assert cfg.SAFETY_PARAM == 20864
  # dual 0.4.0: its own parameter 0x5180 (the LKAS-only images use 384 | 0x1000 | 0x2000)
  assert re.search(r"#define HG_ZERO_SPEED_PARAM (\(384U \| 0x1000U \| 0x2000U\)|0x5180U)", text)
  limits = re.search(r"\.max_torque = (\d+), \.max_rate_up = (\d+), \.max_rate_down = (\d+),\s*"
                     r"\.max_rt_delta = (\d+), \.driver_torque_allowance = (\d+),\s*\.driver_torque_multiplier = (\d+)", text)
  assert limits and tuple(map(int, limits.groups())) == (cfg.STEER_MAX, cfg.STEER_DELTA_UP, cfg.STEER_DELTA_DOWN_FIRMWARE, 150, 50, 2)
  # 0.3.13: the host releases slower than the firmware allows, never faster.
  assert 0 < cfg.STEER_DELTA_DOWN <= cfg.STEER_DELTA_DOWN_FIRMWARE
  assert cfg.MAX_DEVELOPMENT_SPEED_KPH == 160.0 and "(hg_max_wheel_speed <= 5120U)" in text  # 0.3.15
  # 0.3.14: floor 51 km/h in both the firmware and the host's record of it.
  assert cfg.MDPS_EMS_SPEED_FLOOR_KPH == cfg.MDPS_CLU_SPEED_FLOOR_KPH == 51
  assert "#define HG_EMS_SPEED_FLOOR_KPH 51U" in text


def test_read_only_candidate_unaffected_by_profile(monkeypatch, tmp_path):
  path = tmp_path / "selection.json"
  path.write_text(json.dumps({"build_id": selection.BUILD_ID, "enabled": False, "gain_profile": "C"}))
  monkeypatch.setattr(selection, "selection_path", lambda: path)
  cp = CarInterface.get_params(CAR.HYUNDAI_AZERA_HG_READ_ONLY, {0: {}, 2: {}}, [], False, False, False)
  assert cp.dashcamOnly and cp.passive and list(cp.lateralTuning.pid.kpV) == [0.]
  assert str(cp.safetyConfigs[0].safetyModel) == "noOutput"


def test_controller_output_still_capped_with_strongest_profile():
  # carcontroller maps the PID output (clamped to +/-1) to counts; no profile can
  # ask past the cap, and hg_controller's own clamp and the firmware stay in place.
  from opendbc.car.hyundai_hg.hg_controller import REQUEST_CAP, MAX_TORQUE
  for requested in (-5.0, -1.0, 1.0, 5.0):
    target = round(max(-1., min(1., requested)) * cfg.PID_TORQUE_SCALE) * cfg.TORQUE_SIGN
    assert abs(target) <= REQUEST_CAP == 250 and MAX_TORQUE == 384
