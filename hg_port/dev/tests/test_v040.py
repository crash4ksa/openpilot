"""v0.4.0 (dual SPAS + LKAS): identity, image, and host settings that must sit
inside the firmware's rules. Behaviour: test_dual_firmware.py, test_dual_host.py."""
import hashlib
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
PORT = ROOT.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "opendbc_repo"))
from opendbc.car.hyundai_hg import beta_config as cfg, dual_config as dcfg, selection, spas_config  # noqa: E402
from opendbc.car.hyundai_hg import dual_controller, spas_controller  # noqa: E402

FW_040 = "fe7e5bef1ce3d4a3c21d172492171bf7ba59c7ef95647c9ff453a2c5ca819542"
HEADER = (ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h").read_text()
SAFETY = (ROOT / "opendbc_repo/opendbc/safety/safety.h").read_text()


def define(name):
  return int(re.search(rf"#define {name} (\d+)U?\b", HEADER).group(1))


def test_identity_image_and_manifests():
  assert selection.BUILD_ID == "HG-DUAL-SPAS-LKAS-0.4.0" and selection.ENABLED_BY_DEFAULT
  assert cfg.SAFETY_PARAM == 0x5180 == 20864 and "#define HG_ZERO_SPEED_PARAM 0x5180U" in HEADER
  assert 'BUILDER = "HG-DUAL-SPAS-LKAS-v0.4.0"' in (ROOT / "panda/SConscript").read_text()
  image = (ROOT / "panda/board/obj/panda.bin.signed").read_bytes()
  assert hashlib.sha256(image).hexdigest() == FW_040 and b"HG-DUAL-SPAS-LKAS-v0.4.0" in image
  root = json.loads((PORT / "manifest.json").read_text())
  assert root["version"] == "0.4.0" and root["build_id"] == selection.BUILD_ID
  assert root["limits"]["safety_param"] == 20864
  for m in (PORT / "manifest.json", ROOT / "manifest.json"):
    assert json.loads(m.read_text())["firmware"]["sha256"] == FW_040
  paths = {e["path"] for e in root["files"]}
  for name in ("dual_config.py", "dual_controller.py", "spas_config.py", "spas_controller.py"):
    assert f"opendbc_repo/opendbc/car/hyundai_hg/{name}" in paths


def test_both_command_streams_and_feedbacks_are_declared():
  for line in ("{0x248, 2, 4, .check_relay = true}", "{0x390, 2, 7, .check_relay = true}",
               "{0x4F4, 2, 8, .check_relay = true}", "{0x3A0, 0, 8, .check_relay = false}"):
    assert line in HEADER
  assert "{0x250, 2, 4, 100U, .max_counter = 15U}" in HEADER and "{0x392, 2, 8, 50U, .max_counter = 255U}" in HEADER
  assert "(msg->addr == 0x392U)) && (msg->bus == 0U)" in SAFETY       # relay check
  assert "&hg_rx_checks[HG_RX_CORE]" in SAFETY                         # angle source follows both feedbacks


def test_host_switch_band_sits_inside_the_panda_band():
  assert dcfg.SWITCH_MAX_ANGLE_DEG * 10 < define("HG_HANDOVER_MAX_ANGLE_RAW")           # 15 < 20 deg
  assert dual_controller.SPAS_BELOW_RAW + dual_controller.RELEASE_SPEED_MARGIN_RAW < define("HG_HANDOVER_TO_SPAS_MAX_RAW")
  assert dual_controller.LKAS_FROM_RAW > define("HG_HANDOVER_TO_LKAS_MIN_RAW")          # 46 > 40 km/h
  assert (dcfg.SPAS_BELOW_KPH, dcfg.LKAS_FROM_KPH, dcfg.SWITCH_MAX_ANGLE_DEG) == (40., 46., 15.)


def test_host_timing_sits_inside_the_panda_timing():
  assert dcfg.SPAS_RELEASE_TIMEOUT_US < define("HG_HANDOVER_US")                         # 300 < 400 ms
  assert dcfg.LKAS_HANDOVER_SETTLE_US < dcfg.LKAS_HANDOVER_WAIT_US < define("HG_HANDOVER_ARM_WAIT_US")
  assert dual_controller.SPAS_WAIT_LIMIT_US < define("SP_IDLE_TIMEOUT_STATE2_US")        # 0.9 < 1 s of state 2
  assert dcfg.SPAS_HANDOVER_WAIT_US < dual_controller.SPAS_WAIT_LIMIT_US
  assert dcfg.FEEDBACK_MAX_AGE_US < 1_000_000                                             # opendbc lag check: 1 s
  assert dual_controller.PAUSE_CLEAR_US > define("HG_STANDBY_GRACE_US")


def test_spas_rules_match_spas_0461():
  for name, value in (("SP_DRIVER_PAUSE_SUM2", spas_config.DRIVER_PAUSE_SUM2),
                      ("SP_DRIVER_CONFIRM_SUM4", spas_config.DRIVER_CONFIRM_SUM4),
                      ("SP_DRIVER_RELEASE_SUM2", spas_config.DRIVER_RELEASE_SUM2),
                      ("SP_ARM_STABLE_FRAMES", spas_config.ARM_STABLE_FRAMES),
                      ("SP_ARM_STABLE_US", spas_config.ARM_STABLE_US),
                      ("SP_MAX_ANGLE", spas_config.ENVELOPE_MAX_ANGLE), ("SP_MAX_RATE", spas_config.ENVELOPE_MAX_RATE),
                      ("SP_ACCEL_K", spas_config.ENVELOPE_ACCEL_K), ("SP_JERK_K", spas_config.ENVELOPE_JERK_K),
                      ("SP_ACCEL_OFFSET", spas_config.ENVELOPE_ACCEL_OFFSET),
                      ("SP_JERK_OFFSET", spas_config.ENVELOPE_JERK_OFFSET)):
    assert define(name) == value, name
  assert spas_config.PAUSE_EXIT_STATE == 2 and spas_controller.Controller().pause_exit_state == 2
  assert spas_config.HOST_MIN_INTERVAL_US > define("SP_TX_FLOOR_US")
  assert spas_config.IDLE_TIMEOUT_STATE2_US < define("SP_IDLE_TIMEOUT_STATE2_US")
  assert "#define HG_EMS_SPEED_KPH 1U" in HEADER and spas_config.MDPS_EMS_SPEED_KPH == 1


def test_settings_tool_expects_this_build():
  text = (PORT / "tools/hg_settings.py").read_text()
  assert f'FW_040 = "{FW_040}"' in text and f'EXPECTED_BUILD = "{selection.BUILD_ID}"' in text
  assert "hyundaiHgExperimental / 20864" in text
