#!/usr/bin/env python3
"""Check installation and F4 image integrity; never communicate with a vehicle."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

def verify_firmware(path, fw):
  data = path.read_bytes()
  assert hashlib.sha256(data).hexdigest() == fw["sha256"], "Firmware SHA256"
  assert len(data) == fw["bytes"], "Firmware size"
  length = int.from_bytes(data[:4], "little")
  assert length == len(data) - 128 and data[length - 8:length] == b"VERS\x02\x00\x00\x00"
  digest = hashlib.sha1(data[4:length]).digest()
  expected = b"\x00\x01" + b"\xff" * 0x69 + b"\x00" + digest
  decoded = pow(int.from_bytes(data[length:], "big"), fw["debug_rsa_e"], int(fw["debug_rsa_n"], 16)).to_bytes(128, "big")
  assert decoded == expected, "Panda development-key signature"
  assert fw["version"].encode() in data[:length]

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--root", type=Path, default=Path("/data/openpilot"))
  args = parser.parse_args()
  root = args.root.resolve()
  manifest = json.loads((Path(__file__).resolve().parent / "manifest.json").read_text())
  verify_firmware(root / "panda/board/obj/panda.bin.signed", manifest["firmware"])
  # 0.3.16: "Speed Too High" follows the configured limit, not 90 km/h.
  car_specific = (root / "selfdrive/car/car_specific.py").read_text()
  assert "MAX_DEVELOPMENT_SPEED_KPH / 3.6" in car_specific and "90. / 3.6" not in car_specific
  sys.path[:0] = [str(root / "opendbc_repo"), str(root), str(root.parent)]
  from opendbc.car import structs
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai_hg.interface import CarInterface
  from opendbc.car.hyundai_hg.values import CAR, decode_buses
  from opendbc.car.hyundai_hg.hg_controller import Controller, pack_request, checksum_ok
  for candidate in (CAR.HYUNDAI_AZERA_HG_READ_ONLY, CAR.HYUNDAI_AZERA_HG_LATERAL_BETA):
    assert interfaces[candidate] is CarInterface
    cp = CarInterface.get_params(candidate, {0: {}, 2: {}}, [], False, False, False)
    ci = CarInterface(cp, structs.CarParamsSP())
    command = structs.CarControl(enabled=True, latActive=True, longActive=True)
    command.actuators.torque = 1.
    command.actuators.accel = 3.
    applied, frames = ci.CC.update(command, structs.CarControlSP(), ci.CS, 1_000_000_000)
    assert not frames and applied.torque == 0 and applied.accel == 0
    assert not cp.openpilotLongitudinalControl
    if candidate == CAR.HYUNDAI_AZERA_HG_READ_ONLY:
      assert cp.dashcamOnly and cp.passive and str(cp.safetyConfigs[0].safetyModel) == "noOutput"
    else:
      assert not cp.dashcamOnly and not cp.passive
      assert str(cp.safetyConfigs[0].safetyModel) == "hyundaiHgExperimental"
      assert cp.safetyConfigs[0].safetyParam == 20864 and cp.steerAtStandstill and decode_buses(cp.flags) == (0, 0, 1)
      # 0.3.12: -3.6 km/h, below the few mm/s a stopped car's filtered vEgo reads.
      assert abs(cp.minEnableSpeed + 1.0) < 1e-6 and abs(cp.minSteerSpeed + 1.0) < 1e-6
      assert cp.lateralTuning.pid.kf > 0 and all(g > 0 for g in cp.lateralTuning.pid.kpV)
      from opendbc.car.hyundai_hg import beta_config as cfg
      from opendbc.car.hyundai_hg.selection import selected_gain_profile
      # 0.3.14: profiles load x 384/250 for the 250-count PID scale (same counts per degree).
      gains = cfg.loaded_gains(selected_gain_profile())
      assert all(abs(a - b) < 1e-6 for a, b in zip(cp.lateralTuning.pid.kpV, gains["kp"], strict=True))
      from opendbc.car.hyundai_hg import hg_controller as hgc
      assert cfg.STEER_DELTA_DOWN_FIRMWARE == 6
      # 0.3.15: build-up 5 / release 5 (6 when the firmware driver limit requires it), 150 per 250 ms.
      assert (cfg.STEER_DELTA_UP, cfg.STEER_DELTA_DOWN, hgc.RT_DELTA) == (5, 5, 150)
      assert hgc.release_step(300, 0) == 5 and hgc.release_step(300, -100) == 6
      # 0.3.14: host cap 250 = PID scale, firmware limit 384, MDPS floor 51 km/h, 90-degree cut.
      assert (cfg.HOST_TORQUE_CAP, cfg.PID_TORQUE_SCALE, cfg.STEER_MAX, hgc.REQUEST_CAP) == (250, 250, 384, 250)
      assert cfg.MDPS_EMS_SPEED_FLOOR_KPH == cfg.MDPS_CLU_SPEED_FLOOR_KPH == 51
      assert (cfg.MAX_ANGLE_DEG, cfg.MAX_ANGLE_FRAMES, cfg.MAX_ANGLE_CUT_FRAMES) == (85., 75, 2)
      bits = []
      frames_over = 0
      for _ in range(78):
        frames_over, bit = hgc.angle_cut(True, True, frames_over)
        bits.append(bit)
      assert bits.count(False) == 2 and bits[75:77] == [False, False]
      # 0.3.15: standby past 85 deg while the driver steers, 160 km/h, profile B by default.
      assert (cfg.STANDBY_ANGLE_DEG, cfg.MAX_DEVELOPMENT_SPEED_KPH, cfg.DEFAULT_GAIN_PROFILE) == (85., 160., "B")
      assert hgc.MAX_SPEED_KPH == 160.
      # 0.3.16: floor paused only in a low-speed standby below 40 km/h; request back 300 ms after 51 returns.
      assert cfg.MDPS_SPEED_FLOOR_PAUSED_DURING_OVERRIDE and cfg.FLOOR_PAUSE_MAX_KPH == 40
      assert (cfg.STANDBY_LOW_SPEED_KPH, cfg.STANDBY_FLOOR_SETTLE_S) == (40., 0.3)
      assert (hgc.FLOOR_PAUSE_RAW, hgc.STANDBY_LOW_SPEED_RAW, hgc.FLOOR_SETTLE_US) == (1280, 1280, 300_000)
      # 0.3.17: floor only while engaged; arm settle below 55 km/h; brake signals may disagree 200 ms.
      assert cfg.MDPS_SPEED_FLOOR_ONLY_WHILE_ENGAGED and (cfg.ARM_SETTLE_MAX_KPH, cfg.BRAKE_DISAGREE_S) == (55., .2)
      assert (hgc.ARM_SETTLE_MAX_SPEED_RAW, hgc.BRAKE_DISAGREE_US) == (1760, 200_000)
      assert hgc.FLOOR_SETTLE_US < hgc.ARM_WAIT_US
      # 0.3.19: angle pause past 85 (resume under 83), with or without the driver; arms and waits past it.
      assert (cfg.ANGLE_PAUSE_DEG, cfg.ANGLE_RESUME_DEG, hgc.PANDA_ANGLE_WAIT_DEG) == (85., 83., 80.)
      # 0.4.0: dual SPAS + LKAS. The coordinator owns the latch; SPAS under 40, LKAS from 46,
      # switch under 15 deg; SPAS override exit is request 2; both sub-controllers follow it.
      from opendbc.car.hyundai_hg import dual_config as dcfg, spas_config as scfg
      from opendbc.car.hyundai_hg.dual_controller import DualController, LKAS
      hg = ci.CS.hg
      assert isinstance(hg, DualController) and hg.spas_allowed and hg.mode == LKAS and not hg.armed
      assert hg.lkas.latch_external and hg.spas.latch_external and hg.lkas.dual
      assert (dcfg.SPAS_BELOW_KPH, dcfg.LKAS_FROM_KPH, dcfg.SWITCH_MAX_ANGLE_DEG) == (40., 46., 15.)
      assert scfg.PAUSE_EXIT_STATE == 2 and dcfg.WAKE_US == 1_000_000
  for value in (-384, 0, 384):
    frame = pack_request(bytes.fromhex("00040004"), value, True, 15)
    assert checksum_ok(0x248, frame)
    assert (int.from_bytes(frame[:2], "little") & 0x7FF) - 1024 == value
    # Actual camera flag-13 sample preceding the recorded disconnect.
    flagged = pack_request(bytes.fromhex("00e403e7"), value, True, 15)
    assert checksum_ok(0x248, flagged) and not int.from_bytes(flagged[:3], "little") & (1 << 13)
  assert Controller().step(384, True, 0) == []
  print(json.dumps({"result": "PASS", "checks": "imports, no-input inhibition, PID parameters, rates 5/5, cap 250, floor 51 while engaged, arm settle, brake 200 ms, 90-degree cut, standby, angle pause, 160 km/h, dual SPAS + LKAS coordinator, encoding, F4 signature",
                    "physical_mdps_validation": False, "can_tx": 0}))

if __name__ == "__main__":
  main()
