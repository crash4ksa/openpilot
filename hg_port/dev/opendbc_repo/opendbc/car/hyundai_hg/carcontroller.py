"""Translate normal controlsd lateral output to the HG torque interface."""
import math

from opendbc.car import structs
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.beta_config import BETA_CAR, PID_TORQUE_SCALE, TORQUE_SIGN
from opendbc.car.hyundai_hg.values import MDPS_BUS


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.debug = {}
    self.hud_started_ns = None
    self.hud_last_ns = None

  def update(self, CC, CC_SP, CS, now_nanos):
    self.frame += 1
    applied = structs.CarControl.Actuators()
    if self.CP.carFingerprint != BETA_CAR:
      self.debug = {"mode": "read_only", "generated_frames": 0}
      return applied, []
    requested = float(CC.actuators.torque)
    finite = math.isfinite(requested)
    session_enabled = bool(CC.enabled and CS.out.canValid and not CS.out.canTimeout and
                   not CS.out.vehicleSensorsInvalid and not CS.out.steerFaultTemporary and
                   not CS.out.steerFaultPermanent and finite)
    enabled = session_enabled and CC.latActive
    # 0.3.14: +/-1 = +/-250 counts (PID_TORQUE_SCALE), the host cap.
    target = round(max(-1., min(1., requested)) * PID_TORQUE_SCALE) * TORQUE_SIGN if finite else None
    frames = CS.hg.step(target, enabled, now_nanos // 1000, controls_enabled=session_enabled)
    sends = [CanData(f.address, f.data, f.bus) for f in frames]
    if self.hud_started_ns is None:
      self.hud_started_ns = now_nanos
    # User-verified eight-byte display format. The cluster supplies the orange
    # flashing effect; byte 0 is a state value, not an individual boolean bit.
    hud_state = 1
    if CC.enabled or CS.hg.armed:
      hud_state = 2 if (enabled and CS.hg.armed and CS.hg.last_active and not CS.hg.driver_paused) else 6
    hud_sent = False
    if (CS.out.canValid and not CS.out.canTimeout and not CS.hg_hud_external_seen and
        now_nanos-self.hud_started_ns >= 2_500_000_000 and
        (self.hud_last_ns is None or now_nanos-self.hud_last_ns >= 50_000_000)):
      sends.append(CanData(0x3A0, bytes([hud_state])+bytes(7), 0))
      self.hud_last_ns = now_nanos
      hud_sent = True
    applied.torque = float(CS.hg.last_torque * TORQUE_SIGN / PID_TORQUE_SCALE)
    applied.torqueOutputCan = float(CS.hg.last_torque)
    self.debug = {
      "mode": "lateral_beta", "time_ns": now_nanos,
      "camera_required": False, "mdps_bus": MDPS_BUS,
      "bootstrap_started": CS.hg.tx_started, "mdps_feedback_seen": (0,0x250) in CS.hg.samples,
      "controls_enabled": bool(CC.enabled), "lateral_active": bool(CC.latActive),
      "requested_normalized": requested if finite else None,
      "requested_counts": target, "applied_counts": CS.hg.last_torque,
      "armed": CS.hg.armed, "request_active": CS.hg.last_active,
      "request_bit": CS.hg.last_request_bit, "angle_cuts": CS.hg.angle_cuts,
      "standby": CS.hg.last_standby, "standbys": CS.hg.standbys,
      "floor_paused": CS.hg.floor_paused, "floor_pauses": CS.hg.floor_pauses,
      "floor_settles": CS.hg.floor_settles, "arm_settles": CS.hg.arm_settles,
      "driver_paused": CS.hg.driver_paused,
      "reason": CS.hg.reason, "generated_frames": len(frames),
      "hud_state": hud_state, "hud_sent": hud_sent, "hud_external_source_seen": CS.hg_hud_external_seen,
      "panda_tx_rejections_seen": CS.hg.panda_tx_rejections_seen,
      "last_panda_tx_rejected_us": CS.hg.last_panda_tx_rejected_us,
      "last_panda_tx_rejected_data": CS.hg.last_panda_tx_rejected_data,
      "output_flag13": bool(int.from_bytes(frames[-1].data[:3], "little") & (1 << 13)) if frames else None,
    }
    return applied, sends
