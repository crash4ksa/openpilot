"""Translate normal controlsd lateral output to the HG LKAS or SPAS interface.

Dual port (0.4.0): controlsd runs the same PID (LatControlHG) as the LKAS
port. Its torque drives LKAS (0x248); its angle setpoint (the angle the PID
steers to, from the same curvature) drives SPAS (0x390). dual_controller.py
picks the protocol. While SPAS steers the applied torque is reported as zero,
so controlsd treats the PID as limited: its integrator holds and it never
reports saturation.
"""
import math

from opendbc.car import structs
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.beta_config import BETA_CAR, PID_TORQUE_SCALE, TORQUE_SIGN
from opendbc.car.hyundai_hg.dual_controller import SPAS
from opendbc.car.hyundai_hg.values import MDPS_BUS


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.debug = {}
    self.hud_started_ns = None
    self.hud_last_ns = None
    self.spas12_due_ns = None
    self.spas12_mode_since = None

  def update(self, CC, CC_SP, CS, now_nanos):
    self.frame += 1
    applied = structs.CarControl.Actuators()
    if self.CP.carFingerprint != BETA_CAR:
      self.debug = {"mode": "read_only", "generated_frames": 0}
      return applied, []
    hg = CS.hg
    requested = float(CC.actuators.torque)
    requested_angle = float(CC.actuators.steeringAngleDeg)
    finite = math.isfinite(requested) and math.isfinite(requested_angle)
    session_enabled = bool(CC.enabled and CS.out.canValid and not CS.out.canTimeout and
                   not CS.out.vehicleSensorsInvalid and not CS.out.steerFaultTemporary and
                   not CS.out.steerFaultPermanent and finite)
    enabled = session_enabled and CC.latActive
    # 0.3.14: +/-1 = +/-250 counts (PID_TORQUE_SCALE), the host cap.
    target = round(max(-1., min(1., requested)) * PID_TORQUE_SCALE) * TORQUE_SIGN if finite else None
    now_us = now_nanos // 1000
    frames = hg.step(target, enabled, now_us, controls_enabled=session_enabled,
                     target_angle=requested_angle if finite else None)
    sends = [CanData(f.address, f.data, f.bus) for f in frames]
    spas_mode = hg.mode == SPAS
    # SPAS12 (0x4F4, all zero) at its own 20 Hz while SPAS is in use, and only
    # after this SPAS stint's first 0x390 (the Panda accepts it only then).
    if self.spas12_mode_since != (hg.mode_since if spas_mode else None):
      self.spas12_mode_since = hg.mode_since if spas_mode else None
      self.spas12_due_ns = None
    if spas_mode and hg.spas.last_step is not None and hg.spas.bootstrap_ready(now_us) and (
        self.spas12_due_ns is None or now_nanos >= self.spas12_due_ns):
      sends.append(CanData(0x4F4, bytes(8), MDPS_BUS))
      self.spas12_due_ns = max((self.spas12_due_ns or now_nanos) + 50_000_000, now_nanos + 40_000_000)
    if self.hud_started_ns is None:
      self.hud_started_ns = now_nanos
    # User-verified eight-byte display format. The cluster supplies the orange
    # flashing effect; byte 0 is a state value, not an individual boolean bit.
    hud_state = 1
    if CC.enabled or hg.armed:
      hud_state = 2 if (enabled and hg.armed and hg.last_active and not hg.driver_paused) else 6
    hud_sent = False
    if (CS.out.canValid and not CS.out.canTimeout and not CS.hg_hud_external_seen and
        now_nanos-self.hud_started_ns >= 2_500_000_000 and
        (self.hud_last_ns is None or now_nanos-self.hud_last_ns >= 50_000_000)):
      sends.append(CanData(0x3A0, bytes([hud_state])+bytes(7), 0))
      self.hud_last_ns = now_nanos
      hud_sent = True
    lk, sp = hg.lkas, hg.spas
    if spas_mode:
      applied.torque = 0.
      applied.torqueOutputCan = 0.
      applied.steeringAngleDeg = float(sp.last_angle)
    else:
      applied.torque = float(lk.last_torque * TORQUE_SIGN / PID_TORQUE_SCALE)
      applied.torqueOutputCan = float(lk.last_torque)
    self.debug = {
      "mode": "dual_spas_lkas", "time_ns": now_nanos,
      "protocol": hg.mode, "handover_phase": hg.phase, "switches": dict(hg.switches),
      "handover_aborts": hg.handover_aborts, "wake_started": hg.wake_since is not None,
      "camera_required": False, "mdps_bus": MDPS_BUS,
      "bootstrap_started": hg.tx_started, "mdps_feedback_seen": (0, 0x250) in lk.samples,
      "spas_feedback_seen": (0, 0x392) in sp.samples,
      "controls_enabled": bool(CC.enabled), "lateral_active": bool(CC.latActive),
      "requested_normalized": requested if finite else None,
      "requested_counts": target, "applied_counts": lk.last_torque,
      "requested_angle_deg": requested_angle if finite else None,
      "applied_angle_deg": sp.last_angle, "measured_angle_deg": hg.measured_angle(),
      "armed": hg.armed, "request_active": hg.last_active,
      # LKAS (0x248)
      "request_bit": lk.last_request_bit, "angle_cuts": lk.angle_cuts,
      "standby": lk.last_standby, "standbys": lk.standbys,
      "floor_paused": lk.floor_paused, "floor_pauses": lk.floor_pauses,
      "floor_settles": lk.floor_settles, "arm_settles": lk.arm_settles,
      "angle_pauses": lk.angle_pauses, "angle_waits": lk.angle_waits, "lkas_unavailable_waits": lk.toi_waits,
      # SPAS (0x390)
      "request_state": sp.last_command_state, "feedback_state": sp.feedback_state,
      "spas_driver_counts": sp.driver, "spas_driver_paused": sp.driver_paused,
      "lead_limited": sp.lead_limited,
      "driver_paused": hg.driver_paused,
      "reason": hg.reason, "generated_frames": len(frames),
      "hud_state": hud_state, "hud_sent": hud_sent, "hud_external_source_seen": CS.hg_hud_external_seen,
      "panda_tx_rejections_seen": hg.panda_tx_rejections_seen,
      "last_panda_tx_rejected_us": hg.last_panda_tx_rejected_us,
      "last_panda_tx_rejected_data": hg.last_panda_tx_rejected_data,
      "output_flag13": bool(int.from_bytes(frames[-1].data[:3], "little") & (1 << 13))
                       if frames and frames[-1].address == 0x248 else None,
    }
    return applied, sends
