"""Feedback-driven HG SPAS controller; inert data, transmitted only by card.

Handshake: lomal788/openpilot@f7a82217 (spas). HG physical operation unvalidated.
SAS 0x2B0 is the control angle. S_MDPS11 angle is diagnostic until calibrated.

Dual port (0.4.0): SPAS 0.4.6.1's controller with four changes, all marked
"dual": the LKAS-button latch belongs to dual_controller.py (latch_external),
the override exit is request 2 (spas_config.PAUSE_EXIT_STATE), step() has a
handover mode that cancels with 7 without dropping the latch, and resume()
restarts the frame timing after the 0x248 stream has been in use.
"""
from collections import deque
from dataclasses import dataclass
import math
from opendbc.car.hyundai_hg import spas_config as cfg
from opendbc.car.hyundai_hg.selection import spas_override
from opendbc.car.hyundai_hg.values import MDPS_BUS

PERIOD_US = 20_000
# The native guard measures arrival time, not the host's nominal 20 ms period.
# Steering authority is earned as if every frame arrived only 15 ms after the
# previous one; frames themselves leave at least cfg.HOST_MIN_INTERVAL_US apart.
MIN_NATIVE_INTERVAL_US = 15_000
# Rates below are in firmware units (0.1 deg/s credited over 20 ms); the host
# moves at 15/20 of them. One frame of COMMAND_ACCEL in those units:
ACCEL_STEP = cfg.COMMAND_ACCEL * PERIOD_US * 4 // (3 * 1_000_000)
# It never loses more than this per frame while it is free to move.
DECEL_STEP = 2 * ACCEL_STEP
RECEIVE = {
  (0, 0x392): (8, 100_000), (0, 0x2B0): (5, 100_000),
  (0, 0x316): (8, 100_000), (0, 0x4B0): (8, 100_000),
  (0, 0x329): (8, 150_000), (0, 0x430): (8, 150_000),
  (0, 0x59B): (8, 300_000), (0, 0x690): (8, 300_000),
  (0, 0x050): (4, 600_000), (0, 0x4F0): (8, 100_000),
}


def checksum_ok(address, data):
  if address == 0x392:
    return len(data) == 8 and data[7] == sum(data[:7]) % 256
  if address == 0x2B0:
    if len(data) != 5:
      return False
    value = 0
    for byte in data:
      value ^= (byte & 15) ^ (byte >> 4)
    return value == 0
  return True


def counter(address, data):
  if address == 0x392:
    return data[5], 255
  if address == 0x2B0:
    return data[4] & 15, 15
  if address == 0x4F0:
    return (int.from_bytes(data[:3], "little") >> 17) & 127, 127
  return None


def envelope(raw_speed):
  """Firmware steering envelope at a 0x4B0 wheel speed (1/32 km/h).

  Returns (max angle, max rate, max command lead) in 0.1 deg, 0.1 deg/s and
  0.1 deg. Integer-identical to hg_angle_limits() in hyundai_hg.h. Geometry
  derived (see beta_config.py); NOT a measured MDPS capability.
  """
  maximum, rate = cfg.ENVELOPE_MAX_ANGLE, cfg.ENVELOPE_MAX_RATE
  if raw_speed > 0:
    square = raw_speed * raw_speed
    maximum = min(maximum, cfg.ENVELOPE_ACCEL_K // square + cfg.ENVELOPE_ACCEL_OFFSET)
    rate = min(rate, cfg.ENVELOPE_JERK_K // square + cfg.ENVELOPE_JERK_OFFSET)
  lead = max(cfg.ENVELOPE_LEAD_MIN, min(cfg.ENVELOPE_LEAD_MAX, rate * 3 // 10))
  return maximum, rate, lead


def host_envelope(raw_speed):
  """What the host allows itself: (max angle, firmware rate, soft lead, hard lead).

  Evaluated above the measured speed, with half / three quarters of the
  firmware lead, so host commands stay inside the firmware envelope.
  """
  maximum, rate, lead = envelope(raw_speed + cfg.HOST_SPEED_MARGIN_RAW)
  return maximum, rate, lead // 2, lead * 3 // 4


def pack_spas(state, angle_deg, sequence):
  if state not in (2, 3, 4, 5, 7) or not math.isfinite(angle_deg):
    raise ValueError("Invalid SPAS command")
  angle = round(angle_deg * 10)
  if not -32768 <= angle <= 32767 or not 0 <= sequence <= 255:
    raise ValueError("SPAS field outside its encoded range")
  data = bytearray([state]) + bytearray(angle.to_bytes(2, "little", signed=True))
  data += bytes([0x20, sequence, 0, 0])  # TestMode=0, Mode_Seq=2, no beep/volume
  data[5] = (-sum(data[:5])) & 255      # HG candidate: whole-frame sum == 0 mod 256
  return bytes(data)


@dataclass(frozen=True)
class Frame:
  address: int
  data: bytes
  bus: int = MDPS_BUS


class Controller:
  def __init__(self):
    self.samples, self.valid, self.counters = {}, {}, {}
    self.first_rx_us = None
    self.button_down = True
    self.armed = False
    self.armed_since = 0
    self.control_seen = False
    self.sequence = 0
    self.last_step = None
    self.next_due = None
    self.tx_started = False
    self.last_active = False
    self.last_angle = 0.
    self.slew_credit = 0
    self.ramp_since = None
    # Set by a driver pause while latched; the next start of active steering
    # then ramps its rate up. Cleared when that ramp completes or on disarm.
    self.ramp_pending = False
    # 3 (0.4.6) or 7 (as 0.4.5): request that takes the MDPS out of state 5
    # when the driver takes the wheel. Read once; changing it needs a reboot.
    self.pause_exit_state = cfg.PAUSE_EXIT_STATE  # dual: request 2, the owner's choice
    # 0.4.2: follow the driver's hand in state 5 instead of exiting (spas_config).
    self.follow_override = spas_override() == "follow"
    self.following = False
    self.follow_frames = 0
    self.follow_hold = None  # 0.4.3: the fixed angle held while no torque leads (0.1 deg)
    # dual: the coordinator owns the LKAS-button latch and sets self.armed.
    self.latch_external = False
    self.exit_since = None
    self.command_speed = 0
    self.command_direction = 0
    self.rate_limit = 0
    self.idle_since = None
    self.stall_since = None
    self.stall_reference = 0
    self.stall_direction = 0
    self.lead_limited = False
    self.limits = None
    self.last_command_state = 2
    self.feedback_state = None
    self.feedback_since = 0
    self.feedback_frames = 0
    self.command_since = 0
    self.last_spas12 = None
    self.driver = 0
    self.driver_window = deque([0] * cfg.DRIVER_WINDOW_FRAMES, maxlen=cfg.DRIVER_WINDOW_FRAMES)
    self.driver_sum2 = 0
    self.driver_sum4 = 0
    self.angle_history = deque()
    self.driver_paused = False
    self.driver_release_since = None
    self.standstill = False  # 0.4.6: no standstill pause; kept for the debug record
    self.brake_disagreement_since = None
    self.reason = "waiting_for_car_inputs"
    self.panda_tx_rejections_seen = 0
    self.last_panda_tx_rejected_us = None
    self.last_panda_tx_rejected_data = None

  @property
  def paused(self):
    """Steering is suspended but the LKAS latch is kept."""
    return self.driver_paused

  def disarm(self, reason):
    self.armed = False
    self.ramp_pending = False
    self.control_seen = False
    self.idle_since = None
    self.reason = reason

  def panda_tx_rejected(self, data, now_us):
    if len(data) == 7:
      self.disarm("panda_tx_rejected")
      self.panda_tx_rejections_seen += 1
      self.last_panda_tx_rejected_us = now_us
      self.last_panda_tx_rejected_data = bytes(data).hex()

  def feed(self, address, data, bus, now_us):
    key = bus, address
    if key not in RECEIVE:
      return
    if self.first_rx_us is None:
      self.first_rx_us = now_us
    valid = len(data) == RECEIVE[key][0] and checksum_ok(address, data)
    previous = self.samples.get(key)
    valid = valid and (previous is None or now_us >= previous[0])
    if valid:
      c = counter(address, data)
      if c is not None:
        value, mask = c
        if key in self.counters and ((value-self.counters[key]) & mask) != 1:
          valid = False
        self.counters[key] = value
    if valid and address == 0x4F0:
      valid = ((int.from_bytes(data[:3], "little") >> 8) & 511) != 511
    self.valid[key] = valid
    if not valid:
      self.disarm(f"invalid_receive_0x{address:03X}")
      return
    self.samples[key] = now_us, bytes(data)
    if address == 0x392:
      state = data[0] & 15
      if state != self.feedback_state:
        self.feedback_since, self.feedback_frames = now_us, 0
      self.feedback_frames += 1
      self.feedback_state = state
      # Offset inferred from HG captures; NOT calibrated torque in Nm.
      self.driver = (int.from_bytes(data[1:3], "little") & 4095) - 2048
      # Integer-identical to hyundai_hg.h and evaluated on every frame,
      # whatever the steering state: x0 newest, x4 80 ms old.
      self.driver_window.append(self.driver)
      x4, x3, _, x1, x0 = self.driver_window
      self.driver_sum2 = sum2 = x0 + x1
      self.driver_sum4 = sum4 = sum2 + x3 + x4
      if (abs(sum2) >= cfg.DRIVER_PAUSE_SUM2 and abs(sum4) >= cfg.DRIVER_CONFIRM_SUM4 and
          (sum2 > 0) == (sum4 > 0)):
        self.driver_paused = True
        self.driver_release_since = None
      elif self.driver_paused:
        if abs(sum2) >= cfg.DRIVER_RELEASE_SUM2:
          self.driver_release_since = None
        else:
          if self.driver_release_since is None:
            self.driver_release_since = now_us
          # Come back only once the hand is off and the wheel has stopped
          # swinging, so the MDPS is not handed a wheel that is still moving.
          if (now_us-self.driver_release_since >= cfg.DRIVER_RELEASE_US and
              self.wheel_travel(now_us) <= cfg.RESUME_MAX_TRAVEL):
            self.driver_paused = False
      if self.armed and state not in (2, 3, 4, 5, 7):
        self.disarm(f"mdps_state_{state}")
      if self.armed and self.last_command_state == 5 and state in (2, 7) and not self.paused:
        self.disarm(f"unexpected_mdps_state_{state}")
    if address == 0x2B0:
      self.angle_history.append((now_us, int.from_bytes(data[:2], "little", signed=True)))
      while now_us-self.angle_history[0][0] > cfg.RESUME_TRAVEL_WINDOW_US:
        self.angle_history.popleft()
    if address in (0x329, 0x430) and (0, 0x329) in self.samples and (0, 0x430) in self.samples:
      a = self.samples[0, 0x329][1][4] & 3 == 2
      b = bool(self.samples[0, 0x430][1][5] & 64)
      if a != b:
        if self.brake_disagreement_since is None:
          self.brake_disagreement_since = now_us
      else:
        self.brake_disagreement_since = None
    if address == 0x050:
      down = bool(data[3] & 16)
      if down and not self.button_down and not self.latch_external:
        if self.armed:
          self.disarm("physical_button_cancel")
        # 3 is where the MDPS rests after an interrupted handshake (0.4.4).
        elif self.ready(now_us) and self.feedback_state in (2, 3, 7) and self.feedback_frames >= cfg.ARM_STABLE_FRAMES and now_us-self.feedback_since >= cfg.ARM_STABLE_US:
          self.armed, self.armed_since, self.control_seen, self.idle_since = True, now_us, False, None
          self.reason = "waiting_for_controlsd"
      self.button_down = down
    if self.armed and not self.ready(now_us):
      self.disarm(self.reason)

  def arm_stable(self, now_us):
    """dual: SPAS 0.4.6.1's arming condition (MDPS resting in 2, 3 or 7)."""
    return (self.feedback_state in (2, 3, 7) and self.feedback_frames >= cfg.ARM_STABLE_FRAMES and
            now_us-self.feedback_since >= cfg.ARM_STABLE_US)

  def latch(self, now_us, control_seen=False):
    """dual: the coordinator's latch now steers through SPAS."""
    self.armed, self.armed_since, self.control_seen, self.idle_since = True, now_us, control_seen, None
    self.reason = "waiting_for_controlsd"

  def resume(self, now_us):
    """dual: the 0x390 stream starts again (the Panda restarts its SPAS timing
    and takes the MDPS's state as it is). Nothing is commanded yet."""
    self.last_step = self.next_due = None
    self.last_command_state = 2
    self.command_since = now_us
    self.exit_since = None
    self.idle_since = None
    self.slew_credit = 0
    self.ramp_since = None
    self.command_speed = self.command_direction = self.rate_limit = 0
    self.stall_since = None
    self.lead_limited = False
    self.last_active = False

  def follow_target(self):
    """0.4.2: the wheel's angle plus a lead in the direction of the driver's
    torque (0.1 deg; see spas_config FOLLOW_*)."""
    measured = round(self.measured_angle() * 10)
    s4 = self.driver_sum4
    if abs(s4) < cfg.FOLLOW_MIN_SUM4:
      # No hand to follow: hold one fixed angle (the last command, at most
      # FOLLOW_COAST_MAX past the wheel) instead of chasing the wheel.
      if self.follow_hold is None:
        previous = round(self.last_angle * 10)
        self.follow_hold = measured + max(-cfg.FOLLOW_COAST_MAX, min(cfg.FOLLOW_COAST_MAX, previous - measured))
      return max(-cfg.FOLLOW_MAX_ANGLE, min(cfg.FOLLOW_MAX_ANGLE, self.follow_hold))
    self.follow_hold = None
    lead = 0
    if abs(s4) >= cfg.FOLLOW_MIN_SUM4:
      sign = 1 if s4 > 0 else -1
      torque_lead = min(cfg.FOLLOW_TORQUE_LEAD, (abs(s4) - cfg.FOLLOW_MIN_SUM4) * cfg.FOLLOW_GAIN_NUM // cfg.FOLLOW_GAIN_DEN)
      motion = 0
      if self.angle_history:
        newest_t, newest = self.angle_history[-1]
        oldest = next(a for t, a in self.angle_history if newest_t - t <= cfg.FOLLOW_WINDOW_US)
        motion = max(0, (newest - oldest) * sign)
      lead = min(cfg.FOLLOW_LEAD_MAX, torque_lead + motion * cfg.FOLLOW_RATE_NUM // cfg.FOLLOW_RATE_DEN)
    target = measured + (lead if s4 > 0 else -lead)
    return max(-cfg.FOLLOW_MAX_ANGLE, min(cfg.FOLLOW_MAX_ANGLE, target))

  def measured_angle(self):
    data = self.samples.get((0, 0x2B0))
    return int.from_bytes(data[1][:2], "little", signed=True) * .1 if data else 0.

  def wheel_travel(self, now_us):
    """Range of SAS angle (0.1 deg) covered in the last 100 ms; inf when unknown."""
    recent = [angle for stamp, angle in self.angle_history if now_us-stamp <= cfg.RESUME_TRAVEL_WINDOW_US]
    return max(recent)-min(recent) if len(recent) >= 2 else math.inf

  def speed_raw(self):
    data = self.samples.get((0, 0x4B0))
    return max(int.from_bytes(data[1][i:i+2], "little") & 0x3FFF for i in (0, 2, 4, 6)) if data else None

  def speed(self):
    raw = self.speed_raw()
    return math.inf if raw is None else raw / 32

  def stalled(self, wanted, measured, now_us):
    # Called only while the lead window holds the command back.
    direction = 1 if wanted > measured else -1
    if (self.stall_since is None or direction != self.stall_direction or
        (measured-self.stall_reference) * direction >= cfg.STALL_PROGRESS):
      self.stall_since, self.stall_reference, self.stall_direction = now_us, measured, direction
      return False
    return now_us-self.stall_since > cfg.STALL_TIMEOUT_US

  def bootstrap_ready(self, now_us):
    if self.first_rx_us is None or now_us-self.first_rx_us < 300_000:
      self.reason = "receive_warmup"
      return False
    for key, (_, deadline) in RECEIVE.items():
      if key == (0, 0x392):
        continue
      item = self.samples.get(key)
      if not item or not self.valid.get(key) or not 0 <= now_us-item[0] <= deadline:
        self.reason = f"missing_stale_or_invalid_0x{key[1]:03X}"
        return False
    ems = self.samples[0, 0x316][1]
    return (ems[0] & 3 == 1 and ems[6] != 255 and int.from_bytes(ems[2:4], "little") > 0 and
            self.samples[0, 0x2B0][1][3] == 7)

  def ready(self, now_us):
    if not self.bootstrap_ready(now_us):
      return False
    feedback = self.samples.get((0, 0x392))
    checks = (
      (feedback is not None and self.valid.get((0, 0x392)) and 0 <= now_us-feedback[0] <= 100_000, "stale_mdps_feedback"),
      (self.feedback_state in (2, 3, 4, 5, 7), "mdps_not_available"),
      (abs(self.driver) < 1000, "invalid_driver_counts"),
      (self.samples[0, 0x59B][1][1] == 5, "not_drive"),
      (not self.samples[0, 0x690][1][0] & 64 and not self.samples[0, 0x690][1][2] & 1, "door_or_belt"),
      (0 <= self.speed() <= cfg.MAX_DEVELOPMENT_SPEED_KPH, "outside_development_speed_window"),
      (self.samples[0, 0x329][1][4] & 3 in (1, 2), "invalid_brake_switch"),
      (self.brake_disagreement_since is None or now_us-self.brake_disagreement_since <= 50_000, "brake_signals_disagree"),
    )
    for ok, reason in checks:
      if not ok:
        self.reason = reason
        return False
    return True

  def step(self, target_angle, enabled, now_us, controls_enabled=False, handover=False):
    # dual: handover=True ends active steering with 7 (no new request) and
    # keeps the latch: no "lateral_inactive" disarm and no idle timeout.
    if self.next_due is not None and now_us < self.next_due:
      return []
    if self.last_step is not None and now_us-self.last_step > 100_000:
      self.disarm("host_tx_timeout")
    if self.armed and not self.ready(now_us):
      self.disarm(self.reason)
    if self.armed and controls_enabled:
      self.control_seen = True
    if self.armed and ((self.control_seen and not controls_enabled) or
                       (not self.control_seen and now_us-self.armed_since > 1_000_000)):
      self.disarm("controls_disabled")
    if not isinstance(target_angle, (float, int)) or not math.isfinite(target_angle):
      self.disarm("invalid_angle_request")
      enabled = False
    previous_state = self.last_command_state
    state, angle = 2, self.measured_angle()
    exiting = False
    if self.armed and self.driver_paused:
      self.ramp_pending = True
    requested = bool(self.armed and enabled and controls_enabled and not self.paused and not handover)
    if handover:
      self.idle_since = None
    elif self.armed and not requested and not self.paused:
      if previous_state in (3, 4, 5):
        # The frame below cancels a request with no pause to explain it; the
        # firmware drops its latch on that frame, so drop this one with it.
        self.disarm("lateral_inactive")
      # Latched but with nothing to do: give the latch back after a while
      # rather than leave host and firmware armed apart.
      elif self.idle_since is None:
        self.idle_since = now_us
      elif now_us-self.idle_since > (cfg.IDLE_TIMEOUT_STATE2_US if previous_state == 2 else cfg.IDLE_TIMEOUT_US):
        self.disarm("lateral_idle_timeout")
    else:
      self.idle_since = None
    if requested:
      if self.feedback_state in (2, 7):
        state = 3
      elif self.feedback_state == 3:
        # From rest in 3 (0.4.4) repeat request 3 once, so the MDPS sees the
        # same 3 then 4 order as in a handshake started from 2 or 7.
        state = 4 if previous_state in (3, 4) else 3
      elif self.feedback_state in (4, 5):
        state = 5
      raw = self.speed_raw()
      max_angle, rate, soft, hard = host_envelope(0x3FFF if raw is None else raw)
      self.limits = max_angle, rate, soft
      if state == 5:
        measured = round(angle * 10)
        lead_limited, wanted = False, measured
        if previous_state != 5:
          # First active packet holds measured SAS. Wait for physical state 5
          # before moving the command away from that angle.
          candidate = measured
          self.slew_credit = 0
        elif self.feedback_state != 5:
          candidate = round(self.last_angle * 10)
          self.slew_credit = 0
        else:
          previous = round(self.last_angle * 10)
          wanted = max(-max_angle, min(max_angle, round(target_angle * 10)))
          # The command never runs more than the soft lead ahead of the wheel.
          target = max(measured-soft, min(measured+soft, wanted))
          lead_limited = target != wanted
          # Outside the envelope (speed rose, or engaged there): unwind only.
          if target > max_angle:
            target = max(max_angle, min(target, previous))
          elif target < -max_angle:
            target = min(-max_angle, max(target, previous))
          # Permitted rate this frame, in firmware units. After a driver
          # override it rises from zero over the comeback ramp (0.4.6: only
          # then). Always: it gains at most ACCEL_STEP per frame and falls
          # with the square root of the distance left to the target.
          if self.ramp_since is None:
            self.ramp_since = now_us
          ramp = min(now_us-self.ramp_since, cfg.RESUME_RAMP_US) if self.ramp_pending else cfg.RESUME_RAMP_US
          if ramp >= cfg.RESUME_RAMP_US:
            self.ramp_pending = False
          direction = (target > previous) - (target < previous)
          carried = self.command_speed if direction and direction == self.command_direction else 0
          braking = math.isqrt(2 * cfg.COMMAND_ACCEL * abs(wanted-previous)) * 4 // 3
          cruise = rate * ramp // cfg.RESUME_RAMP_US
          limit = min(cruise, carried + ACCEL_STEP, braking)
          coast = min(cruise, self.command_speed - DECEL_STEP)
          if self.command_direction and coast > 0 and (direction != self.command_direction or limit < coast):
            # The target jumped back or across: slow down at DECEL_STEP per
            # frame instead of stopping in one, even if that passes the target.
            # The lead window and the envelope still stop the command dead.
            direction, limit = self.command_direction, coast
            low, high = max(measured-soft, -max_angle), min(measured+soft, max_angle)
            target = previous + direction * cfg.ENVELOPE_MAX_ANGLE * 4
            target = max(low, min(high, target))
            if (target-previous) * direction < 0:
              target = previous
          # Earn and bank at 15 ms per frame: 75 % of the firmware's rate and
          # never more than its own per-frame ceiling.
          earned = limit * MIN_NATIVE_INTERVAL_US
          budget = min(earned + 1_000_000, self.slew_credit + earned)
          allowance = budget // 1_000_000
          command = max(previous-allowance, min(previous+allowance, target))
          self.slew_credit = budget - abs(command-previous) * 1_000_000
          self.command_direction = direction
          self.command_speed = limit if command != target else min(
            limit, abs(command-previous) * 1_000_000 // MIN_NATIVE_INTERVAL_US)
          self.rate_limit = limit
          if ramp < cfg.RESUME_RAMP_US:
            self.stall_since = None  # the stall clock starts with the full rate
          candidate = command
        if not lead_limited:
          self.stall_since = None
        if abs(candidate-measured) > hard:
          self.disarm("angle_tracking_error")
          state = 7
        elif lead_limited and self.stalled(wanted, measured, now_us):
          self.disarm("angle_not_tracking")
          state = 7
        else:
          angle = candidate / 10
        self.lead_limited = lead_limited and state == 5
      if state in (3, 4) and previous_state == state and now_us-self.command_since > 2_000_000:
        self.disarm("handshake_timeout")
        state = 7
      if state == 5 and self.feedback_state != 5 and previous_state == 5 and now_us-self.command_since > 2_000_000:
        self.disarm("active_ack_timeout")
        state = 7
    elif (self.follow_override and self.armed and self.driver_paused and not handover and controls_enabled and
          previous_state == 5 and self.feedback_state == 5 and
          abs(self.measured_angle() * 10) < cfg.FOLLOW_MAX_ANGLE):
      # 0.4.2: follow the hand. Stay in 5, pinned to the wheel; the slew and
      # comeback ramp start again from here when the hand comes off.
      state, angle = 5, self.follow_target() / 10
      self.following = True
      self.follow_frames += 1
      self.slew_credit = 0
      self.ramp_since = None
      self.command_speed = self.command_direction = self.rate_limit = 0
      self.stall_since = None
      self.lead_limited = False
    elif handover and (self.feedback_state in (3, 4, 5, 7) or previous_state in (3, 4, 5, 7)):
      # dual: leaving SPAS for LKAS (or waiting after LKAS): 7 until the MDPS
      # has left 3..5, and never 2 after 7 (the Panda drops the latch on that).
      state = 7
    elif self.armed and self.paused and self.pause_exit_state == 2 and previous_state != 7:
      # dual: the owner's override exit. Request 2 and the measured angle for
      # the whole pause; the Panda takes it as the pause's cancellation.
      state = 2
    elif ((self.armed and self.paused and previous_state != 2) or
          self.feedback_state in (3, 4, 5, 7) or previous_state in (3, 4, 5)):
      # Paused before the MDPS was ever asked for anything: stay in idle 2.
      state = 7
      if (self.pause_exit_state == 3 and self.armed and self.driver_paused and self.feedback_state == 5 and
          (previous_state == 5 or (previous_state == 3 and self.exit_since is not None and
                                   now_us-self.exit_since < cfg.PAUSE_EXIT_US))):
        # 0.4.6 experiment: take the MDPS out of 5 with request 3 and the
        # measured angle. Only while it still reports 5 and for PAUSE_EXIT_US
        # at most; then 7, as before.
        if previous_state == 5:
          self.exit_since = now_us
        state, exiting = 3, True
    if not self.bootstrap_ready(now_us):
      if previous_state in (3, 4, 5, 7):
        state, exiting = 7, False
      else:
        return []
    if not exiting:
      self.exit_since = None
    if state != 5 or not self.driver_paused or requested:
      self.following = False
      self.follow_hold = None
    if state != previous_state:
      self.command_since = now_us
    if state != 5:
      self.slew_credit = 0
      self.ramp_since = None
      self.command_speed = self.command_direction = self.rate_limit = 0
      self.stall_since = None
      self.lead_limited = False
    self.last_angle, self.last_command_state = angle, state
    self.last_active = self.armed and state == 5 and self.feedback_state == 5 and not self.paused
    if self.armed:
      self.reason = ("driver_follow" if self.following else "driver_pause") if self.driver_paused else ("active" if self.last_active else f"handshake_request_{state}_feedback_{self.feedback_state}")
    self.last_step, self.tx_started = now_us, True
    self.next_due = max((self.next_due or now_us)+PERIOD_US, now_us+cfg.HOST_MIN_INTERVAL_US)
    frames = [Frame(0x390, pack_spas(state, self.last_angle, self.sequence))]
    self.sequence = (self.sequence+1) & 255
    return frames
