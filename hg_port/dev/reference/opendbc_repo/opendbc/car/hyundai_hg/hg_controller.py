"""HG steering prototype. Pure computation: no CAN socket or device access.

Experimental settings, not validated physical MDPS limits. Integration into
sunnypilot and a matching, tested Panda firmware are separate release steps.
"""

from dataclasses import dataclass
import math


MAX_TORQUE = 200
RATE_UP = 4
RATE_DOWN = 6
MIN_SPEED_KPH = 1.0
MAX_TEST_SPEED_KPH = 10.0
DRIVER_ALLOWANCE = 50
DRIVER_MULTIPLIER = 2
DRIVER_CANCEL = 150
PERIOD_US = 10_000
TX_MIN_US = 8_000
TX_TIMEOUT_US = 100_000
RT_INTERVAL_US = 250_000
RT_DELTA = 104  # upstream checks before resetting a strictly-greater-than window
ARM_WAIT_US = 500_000
MAX_ACTIVE_US = 2_000_000  # bounded manual actuator probe, not lane tracking
TORQUE_MASK = 0x7FF
REQUEST_MASK = 1 << 12
COUNTER_MASK = 15 << 14
COMMAND_MASK = TORQUE_MASK | REQUEST_MASK | COUNTER_MASK
RESERVED_MASK = 0xFFFFFF ^ COMMAND_MASK

# Conservative receive deadlines for this prototype, pending a comma route replay.
RECEIVE = {
  (0, 0x250): (4, 100_000), (0, 0x2B0): (5, 100_000),
  (0, 0x4B0): (8, 100_000), (0, 0x329): (8, 150_000),
  (0, 0x430): (8, 150_000), (0, 0x59B): (8, 300_000),
  (0, 0x690): (8, 300_000), (0, 0x050): (4, 600_000),
  (2, 0x248): (4, 100_000), (2, 0x508): (5, 300_000),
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
    raise ValueError("Torque outside the experimental +/-200-count envelope")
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
  bus: int = 0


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
    checks = (
      (raw[0, 0x59B][1] == 5, "not_drive"),
      (min(speeds) >= 32 and max(speeds) <= 320, "outside_1_to_10_kph_test_window"),
      ((engine[4] & 3) == 1 and not raw[0, 0x430][5] & 64, "brake_or_invalid_switch"),
      (not body[0] & 64 and not body[2] & 1, "door_or_belt"),
      (not mdps[1] & 0xD8 and abs(driver) < DRIVER_CANCEL, "mdps_fault_or_driver_override"),
      (raw[0, 0x2B0][3] == 7, "angle_status"),
    )
    for okay, reason in checks:
      if not okay:
        self.reason = reason
        return False
    self.reason = "ready"
    return True

  def step(self, requested_torque, lateral_enabled, now_us):
    if self.last_step is not None:
      elapsed = now_us - self.last_step
      if elapsed < 0 or elapsed > TX_TIMEOUT_US:
        self.armed = False
      elif elapsed < TX_MIN_US:
        return []
    self.last_step = now_us
    inputs_ready = self.ready(now_us)
    finite = isinstance(requested_torque, (int, float)) and math.isfinite(requested_torque)
    if not inputs_ready or not finite or (self.last_active and not lateral_enabled):
      self.armed = False
    if self.armed and not self.last_active and now_us - self.armed_since > ARM_WAIT_US:
      self.armed = False
    if self.last_active and now_us - self.active_since > MAX_ACTIVE_US:
      self.armed = False
    active = bool(self.armed and lateral_enabled and inputs_ready and finite)
    if active and not self.last_active:
      self.active_since = now_us
    template = self.samples.get((2, 0x248))
    if template is None:
      self.last_torque = 0
      self.last_active = False
      return []
    if not self.tx_started:
      self.sequence = (counter(0x248, template[1]) + 1) & 15
      self.tx_started = True
    torque = 0
    if active and self.last_active:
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
    return frames
