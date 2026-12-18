"""HG request state machine used by the live CarController and local runner.

Experimental settings, not validated physical MDPS limits. The standard card
process owns transmission; this module computes bounded CAN commands.
"""

from dataclasses import dataclass
import math
from opendbc.car.hyundai_hg import beta_config as cfg
from opendbc.car.hyundai_hg.values import CAMERA_BUS, MDPS_BUS


MAX_TORQUE = cfg.STEER_MAX
RATE_UP = cfg.STEER_DELTA_UP
RATE_DOWN = cfg.STEER_DELTA_DOWN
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
RT_DELTA = 104  # upstream checks before resetting a strictly-greater-than window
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

# Conservative receive deadlines for this prototype, pending a comma route replay.
RECEIVE = {
  (0, 0x250): (4, 100_000), (0, 0x2B0): (5, 100_000),
  (0, 0x316): (8, 100_000), (0, 0x4B0): (8, 100_000), (0, 0x329): (8, 150_000),
  (0, 0x430): (8, 150_000), (0, 0x59B): (8, 300_000),
  (0, 0x690): (8, 300_000), (0, 0x050): (4, 600_000),
  (CAMERA_BUS, 0x248): (4, 100_000), (CAMERA_BUS, 0x508): (5, 300_000),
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
  if address == 0x250:
    return data[2] & 15
  if address == 0x2B0:
    return data[4] & 15
  return None


def pack_request(template, torque, active, sequence):
  if len(template) != 4 or not checksum_ok(0x248, template):
    raise ValueError("A valid stock-camera 0x248 template is required")
  if not isinstance(torque, int) or not -MAX_TORQUE <= torque <= MAX_TORQUE:
    raise ValueError("Torque outside the experimental +/-384-count envelope")
  if not 0 <= sequence <= 15 or (not active and torque):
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
    if valid:
      count = counter(address, data)
      if count is not None:
        if key in self.counters and ((count - self.counters[key]) & 15) != 1:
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
      if down and not self.button_down:
        self.armed = not self.armed and self.ready(now_us)
        self.armed_since = now_us
      self.button_down = down
    if self.armed and not self.ready(now_us):
      self.armed = False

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
      (self.brake_disagreement_since is None or now_us - self.brake_disagreement_since <= 50_000,
       "brake_signals_disagree"),
      (not body[0] & 64 and not body[2] & 1, "door_or_belt"),
      (not mdps[1] & 0xD8, "mdps_status_fault"),
      (abs(driver) < 1000, "invalid_driver_torque"),
      (raw[0, 0x2B0][3] == 7, "angle_status"),
    )
    for okay, reason in checks:
      if not okay:
        self.reason = reason
        return False
    self.reason = "ready"
    return True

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
    if self.armed and not self.last_active and now_us - self.armed_since > ARM_WAIT_US:
      self.armed = False
    active = bool(self.armed and controls_enabled and (lateral_enabled or pause_session) and inputs_ready and finite)
    if lateral_enabled and not self.driver_paused:
      self.driver_resume_at = None
    if active and not self.last_active:
      self.active_since = now_us
    template = self.samples.get((CAMERA_BUS, 0x248))
    if template is None:
      self.last_torque = 0
      self.last_active = False
      return []
    if not self.tx_started:
      self.sequence = (counter(0x248, template[1]) + 1) & 15
      self.tx_started = True
    torque = 0
    if active and self.last_active and lateral_enabled and not self.driver_paused:
      target = max(-MAX_TORQUE, min(MAX_TORQUE, round(requested_torque)))
      driver_data = self.samples[0, 0x250][1]
      driver = (int.from_bytes(driver_data[:2], "little") & 0x7FF) - 1024
      if target * driver < 0:
        bound = max(0, MAX_TORQUE - max(0, abs(driver) - DRIVER_ALLOWANCE) * DRIVER_MULTIPLIER)
        target = max(-bound, min(bound, target))
      previous = self.last_torque
      if previous and target * previous <= 0:
        torque = (1 if previous > 0 else -1) * max(0, abs(previous) - RATE_DOWN)
      else:
        sign = -1 if target < 0 or (not target and previous < 0) else 1
        magnitude = max(abs(previous) - RATE_DOWN, min(abs(target), abs(previous) + RATE_UP))
        torque = sign * magnitude
    torque = max(min(self.rt_torque, 0) - RT_DELTA, min(torque, max(self.rt_torque, 0) + RT_DELTA))
    if torque == 0 or now_us - self.rt_time > RT_INTERVAL_US:
      self.rt_torque = torque
      self.rt_time = now_us
    # On shutdown, one zero-torque active frame precedes inactive zero frames.
    request_bit = active or self.last_active
    frames = [Frame(0x248, pack_request(template[1], torque, request_bit, self.sequence))]
    self.sequence = (self.sequence + 1) & 15
    self.last_torque = torque
    self.last_active = active
    if active and self.driver_paused:
      self.reason = "driver_pause"
    elif active and not lateral_enabled:
      self.reason = "driver_resume_wait"
    return frames
