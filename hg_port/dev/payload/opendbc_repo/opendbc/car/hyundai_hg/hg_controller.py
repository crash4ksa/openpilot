"""HG request state machine used by the live CarController and local runner.

Experimental settings, not validated physical MDPS limits. The standard card
process owns transmission; this module computes bounded CAN commands.
"""

from dataclasses import dataclass
import math
from opendbc.car.hyundai_hg import beta_config as cfg
from opendbc.car.hyundai_hg.values import MDPS_BUS


MAX_TORQUE = cfg.STEER_MAX  # firmware limit; driver_bound() mirrors the firmware
REQUEST_CAP = cfg.HOST_TORQUE_CAP  # 0.3.14: largest request the host sends (replaces hg_cap.py)
MAX_ANGLE_DEG = cfg.MAX_ANGLE_DEG
MAX_ANGLE_FRAMES = cfg.MAX_ANGLE_FRAMES
MAX_ANGLE_CUT_FRAMES = cfg.MAX_ANGLE_CUT_FRAMES
STANDBY_ANGLE_DEG = cfg.STANDBY_ANGLE_DEG
# 0.3.16: low-speed standby and the floor pause. Wheel speeds are compared raw
# (1/32 km/h, max of the four 0x4B0 wheels), exactly as the Panda does.
STANDBY_LOW_SPEED_RAW = int(cfg.STANDBY_LOW_SPEED_KPH * 32)  # comma enters standby below this
FLOOR_PAUSE_RAW = int(cfg.FLOOR_PAUSE_MAX_KPH * 32)  # Panda HG_FLOOR_PAUSE_MAX_SPEED_RAW (1280)
FLOOR_SETTLE_US = int(cfg.STANDBY_FLOOR_SETTLE_S * 1e6)
# Mirrors of the Panda's own rules, with margins on the comma's side.
PANDA_RELEASE_US = 200_000  # Panda driver pause ends 200 ms under DRIVER_RESUME
PANDA_GRACE_US = 450_000  # Panda allows standby 500 ms after its pause ends
PANDA_STANDBY_ANGLE_DEG = 82.  # Panda: 80 degrees
PANDA_STANDBY_LOW_SPEED_RAW = 46 * 32  # Panda: below 48 km/h (1536)
# 0.3.19: angle pause (beta_config.ANGLE_PAUSE_DEG). The Panda's arm wait runs
# only under 80 degrees; mirrored here.
ANGLE_PAUSE_DEG = cfg.ANGLE_PAUSE_DEG
ANGLE_RESUME_DEG = cfg.ANGLE_RESUME_DEG
PANDA_ANGLE_WAIT_DEG = 80.
# 0.3.17: floor only while engaged; settle after arming below this speed.
ARM_SETTLE_MAX_SPEED_RAW = int(cfg.ARM_SETTLE_MAX_KPH * 32)
BRAKE_DISAGREE_US = int(cfg.BRAKE_DISAGREE_S * 1e6)  # Panda HG_BRAKE_DISAGREE_US
RATE_UP = cfg.STEER_DELTA_UP
RATE_DOWN = cfg.STEER_DELTA_DOWN
RATE_DOWN_FIRMWARE = cfg.STEER_DELTA_DOWN_FIRMWARE
MIN_SPEED_KPH = cfg.MIN_ACTIVE_SPEED_KPH
MIN_ENGAGE_SPEED_KPH = cfg.MIN_ENGAGE_SPEED_KPH
MAX_SPEED_KPH = cfg.MAX_DEVELOPMENT_SPEED_KPH
DRIVER_ALLOWANCE = 50
DRIVER_MULTIPLIER = 2
DRIVER_CANCEL = 150
DRIVER_RESUME = 100
DRIVER_RELEASE_US = 300_000
PERIOD_US = 10_000
TX_MIN_US = 8_000
TX_TIMEOUT_US = 100_000
RT_INTERVAL_US = 250_000
RT_DELTA = 150  # 0.3.15 (was 104); upstream checks before resetting a strictly-greater-than window
ARM_WAIT_US = 500_000
TORQUE_MASK = 0x7FF
REQUEST_MASK = 1 << 12
COUNTER_MASK = 15 << 14
COMMAND_MASK = TORQUE_MASK | REQUEST_MASK | COUNTER_MASK
# Camera bit 13 is not a passive reserved bit. In the recorded HG route it
# rises after our independent engagement; copying it into our command precedes
# MDPS FailStat by ~27 ms in all three attempts. The exact OEM field name is
# inferred. Own this command bit here; never mask MDPS feedback faults.
CAMERA_FLAG13_MASK = 1 << 13
RESERVED_MASK = 0xFFFFFF ^ (COMMAND_MASK | CAMERA_FLAG13_MASK)
NEUTRAL_TEMPLATE = bytes.fromhex("00040004")


def driver_bound(torque, driver):
  """Largest magnitude the firmware driver limiter allows in torque's direction.

  Mirrors opendbc driver_limit_check(): MAX + (ALLOWANCE + driver) * FACTOR for a
  driver pushing against the torque. The firmware uses the most lenient of its
  last six driver samples, so a bound from one recent sample is never looser.
  """
  if torque * driver < 0:
    return max(0, MAX_TORQUE - max(0, abs(driver) - DRIVER_ALLOWANCE) * DRIVER_MULTIPLIER)
  return MAX_TORQUE


def release_step(previous, driver):
  """Counts per frame to release torque: RATE_DOWN, or the firmware rate when the
  driver-limited bound is below what RATE_DOWN would leave (firmware rule:
  above the bound the torque must fall by at least max_rate_down per frame)."""
  if abs(previous) - RATE_DOWN <= driver_bound(previous, driver):
    return RATE_DOWN
  return RATE_DOWN_FIRMWARE

# Conservative receive deadlines for this prototype, pending a comma route replay.
RECEIVE = {
  (0, 0x250): (4, 100_000), (0, 0x2B0): (5, 100_000),
  (0, 0x316): (8, 100_000), (0, 0x4B0): (8, 100_000), (0, 0x329): (8, 150_000),
  (0, 0x430): (8, 150_000), (0, 0x59B): (8, 300_000),
  (0, 0x690): (8, 300_000), (0, 0x050): (4, 600_000),
  (0, 0x4F0): (8, 100_000),
}


def checksum_ok(address, data):
  if address in (0x248, 0x250):
    return len(data) == 4 and data[3] == sum(data[:3]) % 256
  if address == 0x2B0:
    if len(data) != 5:
      return False
    value = 0
    for byte in data:
      value ^= byte & 15
      value ^= byte >> 4
    return value == 0
  return True


def counter(address, data):
  if address == 0x248:
    return (int.from_bytes(data, "little") >> 14) & 15
  if address == 0x4F0:
    return (int.from_bytes(data[:3], "little") >> 17) & 127
  if address == 0x250:
    return data[2] & 15
  if address == 0x2B0:
    return data[4] & 15
  return None


def steering_angle(data):
  """SAS11 0x2B0 SteeringAngle: signed 16 bits, 0.1 degree, positive left."""
  return int.from_bytes(data[:2], "little", signed=True) / 10


def angle_cut(over_limit, request, above_frames):
  """opendbc common_fault_avoidance() with the HG's own frame count: count frames
  over the angle limit while requesting; past MAX_ANGLE_FRAMES (75) clear the
  request bit for MAX_ANGLE_CUT_FRAMES (2). Returns (above_frames, request_bit)."""
  above_frames = above_frames + 1 if (request and over_limit) else 0
  if above_frames > MAX_ANGLE_FRAMES:
    request = False
  if above_frames >= MAX_ANGLE_FRAMES + MAX_ANGLE_CUT_FRAMES:
    above_frames = 0
  return above_frames, request


def pack_request(template, torque, active, sequence, cut=False):
  if len(template) != 4 or not checksum_ok(0x248, template):
    raise ValueError("A valid 0x248 format template is required")
  if not isinstance(torque, int) or not -MAX_TORQUE <= torque <= MAX_TORQUE:
    raise ValueError("Torque outside the experimental +/-384-count envelope")
  # 0.3.14: only a 90-degree request cut may carry torque with the bit clear.
  if not 0 <= sequence <= 15 or (not active and torque and not cut):
    raise ValueError("Invalid counter or nonzero inactive request")
  raw = int.from_bytes(template[:3], "little") & RESERVED_MASK
  raw |= torque + 1024
  raw |= int(bool(active)) << 12
  raw |= sequence << 14
  data = raw.to_bytes(3, "little")
  return data + bytes([sum(data) % 256])


@dataclass(frozen=True)
class Frame:
  address: int
  data: bytes
  bus: int = MDPS_BUS


class Controller:
  """Independent button arming, input gating, encoding and bounded output.

  feed() accepts timestamped raw received frames; step() accepts an upstream
  lateral-enable signal and a requested torque in counts. All returned frames
  are inert Python data; this module cannot send them anywhere.
  """

  def __init__(self):
    self.samples = {}
    self.counters = {}
    self.valid = {}
    self.button_down = True  # held-at-start must first be released
    self.armed = False
    self.armed_since = 0
    self.arm_settle_us = 0  # 0.3.17
    self.arm_settles = 0
    self.last_arm_settle = False
    self.active_since = 0
    self.last_torque = 0
    self.last_active = False
    self.sequence = 0
    self.tx_started = False
    self.last_step = None
    self.rt_torque = 0
    self.rt_time = 0
    self.reason = "not_armed"
    self.driver_paused = False
    self.driver_release_since = None
    self.driver_resume_at = None
    self.brake_disagreement_since = None
    self.panda_tx_rejections_seen = 0
    self.last_panda_tx_rejected_us = None
    self.last_panda_tx_rejected_data = None
    self.angle_frames = 0  # 0.3.14: frames requesting at or past MAX_ANGLE_DEG
    self.last_request_bit = False
    self.angle_cuts = 0
    self.last_standby = False  # 0.3.15: request bit cleared while the driver steers past 85 deg
    self.standbys = 0
    # 0.3.16: mirror of the Panda's driver pause and MDPS speed floor.
    self.panda_paused = False
    self.panda_release_since = None
    self.panda_pause_end = None
    self.floor_paused = False
    self.floor_restored_at = None
    self.floor_pauses = 0
    self.floor_settles = 0
    # 0.3.19: angle pause.
    self.angle_paused = False
    self.arm_wait_since = 0
    self.angle_waits = 0
    self.angle_pauses = 0
    self.last_angle_wait = False
    self.last_angle_pause = False
    # Dual port (0.4.0). dual_controller.py sets these; alone, this controller
    # behaves exactly as in the LKAS-only port (v0.3.19).
    self.latch_external = False  # the coordinator owns the LKAS-button latch
    self.dual = False  # ToiUnavail (0x250 bit 12) waits instead of failing ready()
    self.arm_wait_us = ARM_WAIT_US  # the coordinator allows longer after a switch
    self.toi_waits = 0

  def panda_tx_rejected(self, data, now_us):
    # Source 194 is Panda's rejected-TX echo for physical MDPS bus 2. Cancel immediately;
    # otherwise the old host kept requesting torque until MDPS timed out.
    if len(data) != 4:
      return
    self.armed = False
    self.reason = "panda_tx_rejected"
    self.panda_tx_rejections_seen += 1
    self.last_panda_tx_rejected_us = now_us
    self.last_panda_tx_rejected_data = bytes(data).hex()

  def feed(self, address, data, bus, now_us):
    key = bus, address
    if key not in RECEIVE:
      return
    length, _ = RECEIVE[key]
    valid = len(data) == length and checksum_ok(address, data)
    previous = self.samples.get(key)
    if previous and now_us < previous[0]:
      valid = False
    if valid and address == 0x4F0:
      valid = ((int.from_bytes(data[:3], "little") >> 8) & 511) != 511
    if valid:
      count = counter(address, data)
      if count is not None:
        mask = 127 if address == 0x4F0 else 15
        if key in self.counters and ((count - self.counters[key]) & mask) != 1:
          valid = False
        self.counters[key] = count
    self.valid[key] = valid
    if not valid:
      self.armed = False
      self.reason = "invalid_receive"
      return
    self.samples[key] = (now_us, bytes(data))
    if key == (0, 0x250):
      driver = (int.from_bytes(data[:2], "little") & 0x7FF) - 1024
      if abs(driver) >= DRIVER_CANCEL:
        self.driver_paused = True
        self.driver_release_since = None
        self.driver_resume_at = None
      elif self.driver_paused:
        if abs(driver) >= DRIVER_RESUME:
          self.driver_release_since = None
        else:
          if self.driver_release_since is None:
            self.driver_release_since = now_us
          if now_us - self.driver_release_since >= DRIVER_RELEASE_US:
            self.driver_paused = False
            self.driver_resume_at = now_us
      # 0.3.16: the Panda's pause (ends after 200 ms) decides when 51 km/h returns.
      if abs(driver) >= DRIVER_CANCEL:
        self.panda_paused = True
        self.panda_release_since = None
        self.panda_pause_end = None
      elif self.panda_paused:
        if abs(driver) >= DRIVER_RESUME:
          self.panda_release_since = None
        else:
          if self.panda_release_since is None:
            self.panda_release_since = now_us
          if now_us - self.panda_release_since >= PANDA_RELEASE_US:
            self.panda_paused = False
            self.panda_pause_end = now_us
    if key in ((0, 0x329), (0, 0x430)) and (0, 0x329) in self.samples and (0, 0x430) in self.samples:
      engine = (self.samples[0, 0x329][1][4] & 3) == 2
      brake_abs = bool(self.samples[0, 0x430][1][5] & 64)
      if engine != brake_abs:
        if self.brake_disagreement_since is None:
          self.brake_disagreement_since = now_us
      else:
        self.brake_disagreement_since = None
    if key == (0, 0x050):
      down = bool(data[3] & 16)
      if down and not self.button_down and not self.latch_external:
        self.armed = not self.armed and self.ready(now_us)
        self.armed_since = now_us
        self.arm_wait_since = now_us
        # 0.3.17: the Panda starts sending 51 km/h to the MDPS now; below
        # ARM_SETTLE_MAX_KPH the MDPS had the real speed, so let it settle.
        self.arm_settle_us = FLOOR_SETTLE_US if self.max_wheel_raw() < ARM_SETTLE_MAX_SPEED_RAW else 0
      self.button_down = down
    if self.armed and not self.ready(now_us):
      self.armed = False

  def bootstrap_ready(self, now_us):
    # Only an inactive zero request may start without MDPS feedback. Never
    # fabricate a receive sample or claim canValid to break the startup cycle.
    for key, (_, deadline) in RECEIVE.items():
      if key == (0, 0x250):
        continue
      item = self.samples.get(key)
      if not item or not self.valid.get(key) or not 0 <= now_us-item[0] <= deadline:
        return False
    ems = self.samples[0,0x316][1]
    return (ems[0]&3 == 1 and ems[6] != 255 and int.from_bytes(ems[2:4],"little") > 0 and
            self.samples[0,0x2B0][1][3] == 7)

  def max_wheel_raw(self):
    item = self.samples.get((0, 0x4B0))
    if not item:
      return 0x3FFF
    wheels = item[1]
    return max(int.from_bytes(wheels[i:i + 2], "little") & 0x3FFF for i in (0, 2, 4, 6))

  def ready(self, now_us):
    for key, (_, deadline) in RECEIVE.items():
      item = self.samples.get(key)
      if not item or not self.valid.get(key) or not 0 <= now_us - item[0] <= deadline:
        self.reason = "missing_stale_or_invalid_receive"
        return False
    raw = {key: item[1] for key, item in self.samples.items()}
    mdps = raw[0, 0x250]
    driver = (int.from_bytes(mdps[:2], "little") & 0x7FF) - 1024
    wheels = raw[0, 0x4B0]
    speeds = [(int.from_bytes(wheels[i:i + 2], "little") & 0x3FFF) for i in (0, 2, 4, 6)]
    engine = raw[0, 0x329]
    body = raw[0, 0x690]
    ems = raw[0, 0x316]
    checks = (
      (raw[0, 0x59B][1] == 5, "not_drive"),
      (bool(ems[0] & 1) and not ems[0] & 2 and ems[6] != 255 and
       int.from_bytes(ems[2:4], "little") > 0, "invalid_ems11_or_engine_off"),
      (min(speeds) >= int((MIN_SPEED_KPH if self.armed else MIN_ENGAGE_SPEED_KPH) * 32) and
       max(speeds) <= int(MAX_SPEED_KPH * 32), "outside_development_speed_window"),
      ((engine[4] & 3) in (1, 2), "invalid_brake_switch"),
      (self.brake_disagreement_since is None or now_us - self.brake_disagreement_since <= BRAKE_DISAGREE_US,
       "brake_signals_disagree"),
      (not body[0] & 64 and not body[2] & 1, "door_or_belt"),
      # dual: ToiUnavail (0x10) is handled in step(): no request while it is set.
      (not mdps[1] & (0xC8 if self.dual else 0xD8), "mdps_status_fault"),
      (abs(driver) < 1000, "invalid_driver_torque"),
      (raw[0, 0x2B0][3] == 7, "angle_status"),
    )
    for okay, reason in checks:
      if not okay:
        self.reason = reason
        return False
    self.reason = "ready"
    return True

  def toi_unavailable(self):
    item = self.samples.get((0, 0x250))
    return bool(self.dual and item and item[1][1] & 0x10)

  def latch(self, now_us, settle_us=None, wait_us=ARM_WAIT_US):
    """dual: the coordinator's latch now steers through LKAS. As a button press
    here: the arm settle (default: the speed rule) and the arm wait start now."""
    self.armed = True
    self.armed_since = self.arm_wait_since = now_us
    self.arm_settle_us = (FLOOR_SETTLE_US if self.max_wheel_raw() < ARM_SETTLE_MAX_SPEED_RAW else 0) \
      if settle_us is None else settle_us
    self.arm_wait_us = wait_us
    self.reason = "armed"

  def resume(self, now_us):
    """dual: the 0x248 stream starts again (the Panda restarts its LKAS timing)."""
    self.last_step = None
    self.last_torque = 0
    self.last_active = self.last_request_bit = self.last_standby = False
    self.last_arm_settle = self.last_angle_wait = self.last_angle_pause = False
    self.angle_frames = 0
    self.rt_torque, self.rt_time = 0, now_us
    self.floor_paused, self.floor_restored_at = False, None

  def step(self, requested_torque, lateral_enabled, now_us, controls_enabled=None):
    # Session enable is separate from latActive during a driver override.
    # No fault, button cancel or loss of overall enable may use this pause path.
    if controls_enabled is None:
      controls_enabled = lateral_enabled
    if self.last_step is not None:
      elapsed = now_us - self.last_step
      if elapsed < 0 or elapsed > TX_TIMEOUT_US:
        self.armed = False
      elif elapsed < TX_MIN_US:
        return []
    self.last_step = now_us
    inputs_ready = self.ready(now_us)
    finite = isinstance(requested_torque, (int, float)) and math.isfinite(requested_torque)
    resume_wait = (self.driver_resume_at is not None and
                   0 <= now_us - self.driver_resume_at < ARM_WAIT_US)
    pause_session = controls_enabled and (self.driver_paused or resume_wait)
    if not inputs_ready or not finite or (self.last_active and
        (not controls_enabled or (not lateral_enabled and not pause_session))):
      self.armed = False
      if not finite:
        self.reason = "invalid_control_request"
      elif inputs_ready and not lateral_enabled:
        self.reason = "controls_inactive"
    # 0.3.19: angle pause, with hysteresis: past ANGLE_PAUSE_DEG until back under
    # ANGLE_RESUME_DEG.
    pause_angle = abs(steering_angle(self.samples[0, 0x2B0][1])) if (0, 0x2B0) in self.samples else 0.
    if pause_angle >= ANGLE_PAUSE_DEG:
      self.angle_paused = True
    elif pause_angle < ANGLE_RESUME_DEG:
      self.angle_paused = False
    # As the Panda: armed with no request yet, the wait only runs under 80 degrees.
    if self.armed and not self.last_active and pause_angle >= PANDA_ANGLE_WAIT_DEG:
      self.arm_wait_since = now_us
    if self.armed and not self.last_active and now_us - self.arm_wait_since > self.arm_wait_us:
      self.armed = False
      if self.latch_external:
        self.reason = "arm_wait_timeout"
    # dual: the MDPS says LKAS is unavailable (0x250 ToiUnavail). The Panda
    # refuses a request then: end a session at once with the request bit off,
    # and do not start one until it clears (the arm wait still runs).
    toi_unavail = self.toi_unavailable()
    toi_end = bool(toi_unavail and self.last_active)
    if toi_end:
      self.armed = False
      self.reason = "mdps_lkas_unavailable"
    active = bool(self.armed and controls_enabled and (lateral_enabled or pause_session) and inputs_ready and finite)
    toi_wait = bool(active and not self.last_active and toi_unavail)
    if toi_wait:
      active = False
      self.toi_waits += 1
    # 0.3.17: arm settle. Right after arming below 55 km/h the MDPS has just
    # been given 51 km/h; send neutral frames (request bit off, zero torque)
    # for FLOOR_SETTLE_US before the session's first request. The Panda allows
    # 500 ms from arming to the first request.
    arm_settle = bool(active and not self.last_active and 0 <= now_us - self.armed_since < self.arm_settle_us)
    if arm_settle:
      active = False
      if not self.last_arm_settle:
        self.arm_settles += 1
    self.last_arm_settle = arm_settle
    # 0.3.19: armed past ANGLE_PAUSE_DEG: wait with the request bit off (no
    # session yet) until the wheel is back under ANGLE_RESUME_DEG.
    angle_wait = bool(active and not self.last_active and self.angle_paused)
    if angle_wait:
      active = False
      if not self.last_angle_wait:
        self.angle_waits += 1
    self.last_angle_wait = angle_wait
    if lateral_enabled and not self.driver_paused:
      self.driver_resume_at = None
    if active and not self.last_active:
      self.active_since = now_us
    if not self.tx_started:
      if not self.bootstrap_ready(now_us):
        self.last_torque = 0
        self.last_active = False
        return []
      self.sequence = 0
      self.tx_started = True
    # 0.3.16: floor settle. After 51 km/h returned to the MDPS (a low-speed
    # standby ended: Panda pause over, or 40 km/h reached), keep standby with
    # zero torque for FLOOR_SETTLE_US before the request bit returns, as long
    # as the Panda still allows standby. The MDPS then re-enables LKAS before
    # it is asked to steer.
    angle = steering_angle(self.samples[0, 0x2B0][1]) if (0, 0x2B0) in self.samples else 0.
    wheel_raw = self.max_wheel_raw()
    # The Panda's floor state right now: its standby flag is our last frame's.
    floor_now = self.last_standby and self.panda_paused and wheel_raw < FLOOR_PAUSE_RAW
    if floor_now and not self.floor_paused:
      self.floor_pauses += 1
    if self.floor_paused and not floor_now:
      self.floor_restored_at = now_us
      self.floor_settles += 1
    self.floor_paused = floor_now
    settling = self.floor_restored_at is not None and 0 <= now_us - self.floor_restored_at < FLOOR_SETTLE_US
    panda_window = self.panda_paused or (self.panda_pause_end is not None and
                                         0 <= now_us - self.panda_pause_end < PANDA_GRACE_US)
    panda_allows = panda_window and (abs(angle) >= PANDA_STANDBY_ANGLE_DEG or wheel_raw < PANDA_STANDBY_LOW_SPEED_RAW)
    hold = bool(active and self.last_active and self.last_standby and settling and panda_allows)
    torque = 0
    if active and self.last_active and lateral_enabled and not self.driver_paused and not hold:
      # 0.3.14: never ask for more than the host cap (MDPS faults at >=256).
      target = max(-REQUEST_CAP, min(REQUEST_CAP, round(requested_torque)))
      if self.angle_paused:
        target = 0  # 0.3.19: release at the normal rate, then pause (standby below)
      driver_data = self.samples[0, 0x250][1]
      driver = (int.from_bytes(driver_data[:2], "little") & 0x7FF) - 1024
      if target * driver < 0:
        bound = max(0, MAX_TORQUE - max(0, abs(driver) - DRIVER_ALLOWANCE) * DRIVER_MULTIPLIER)
        target = max(-bound, min(bound, target))
      previous = self.last_torque
      down = release_step(previous, driver)
      if previous and target * previous <= 0:
        torque = (1 if previous > 0 else -1) * max(0, abs(previous) - down)
      else:
        sign = -1 if target < 0 or (not target and previous < 0) else 1
        magnitude = max(abs(previous) - down, min(abs(target), abs(previous) + RATE_UP))
        torque = sign * magnitude
    torque = max(min(self.rt_torque, 0) - RT_DELTA, min(torque, max(self.rt_torque, 0) + RT_DELTA))
    if torque == 0 or now_us - self.rt_time > RT_INTERVAL_US:
      self.rt_torque = torque
      self.rt_time = now_us
    # On shutdown, one zero-torque active frame precedes inactive zero frames.
    # dual: not when the MDPS reports LKAS unavailable (the Panda refuses it).
    request_bit = active or (self.last_active and not toi_end)
    # 0.3.14: 90-degree rule. Only inside an established session (this frame
    # and the last both active, last bit set or already cutting) is the bit
    # cleared; the firmware accepts this cut and keeps the session.
    cut = False
    if active and self.last_active and (self.last_request_bit or self.angle_frames > MAX_ANGLE_FRAMES):
      angle = steering_angle(self.samples[0, 0x2B0][1])
      self.angle_frames, request_bit = angle_cut(abs(angle) >= MAX_ANGLE_DEG, True, self.angle_frames)
      cut = not request_bit
      if cut and self.angle_frames == MAX_ANGLE_FRAMES + 1:
        self.angle_cuts += 1
    else:
      self.angle_frames = 0
    # 0.3.15: standby. While the driver steers (driver pause, zero torque) with
    # the wheel at STANDBY_ANGLE_DEG or more, clear the request bit until the
    # angle is back under it or the pause ends. The MDPS then has no request to
    # time; the firmware keeps the session during the pause (+500 ms).
    # 0.3.16: also below STANDBY_LOW_SPEED_KPH at any angle (low-speed standby),
    # and while settling after the floor returned (hold, above).
    standby = False
    if active and self.last_active and torque == 0:
      low_speed = wheel_raw < STANDBY_LOW_SPEED_RAW
      if self.driver_paused and (abs(angle) >= STANDBY_ANGLE_DEG or low_speed):
        standby = True
      elif hold:
        standby = True
      # 0.3.19: angle pause, with or without the driver; the Panda allows it past 80.
      elif self.angle_paused:
        standby = True
      # Never let the request return while the Panda is still showing the real speed.
      elif floor_now:
        standby = True
      if standby:
        request_bit, cut = False, False
        self.angle_frames = 0
    if standby and not self.last_standby:
      self.standbys += 1
    angle_pause = bool(standby and self.angle_paused)
    if angle_pause and not self.last_angle_pause:
      self.angle_pauses += 1
    self.last_angle_pause = angle_pause
    self.last_standby = standby
    frames = [Frame(0x248, pack_request(NEUTRAL_TEMPLATE, torque, request_bit, self.sequence, cut=cut))]
    self.sequence = (self.sequence + 1) & 15
    self.last_torque = torque
    self.last_active = active
    self.last_request_bit = request_bit
    if active and self.driver_paused:
      self.reason = "driver_pause"
    elif active and hold:
      self.reason = "floor_settle"
    elif arm_settle:
      self.reason = "arm_settle"
    elif active and not lateral_enabled:
      self.reason = "driver_resume_wait"
    elif active and self.angle_paused:
      self.reason = "angle_pause"
    elif angle_wait:
      self.reason = "angle_wait"
    elif toi_wait:
      self.reason = "lkas_unavailable_wait"
    return frames
