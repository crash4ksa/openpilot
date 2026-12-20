"""Dual SPAS + LKAS coordinator (0.4.0): one latch, one protocol at a time.

The LKAS controller (hg_controller.py, v0.3.19) and the SPAS controller
(spas_controller.py, SPAS 0.4.6.1) keep their own rules. This module owns the
LKAS-button latch, decides which one transmits, and hands the wheel from one
to the other (dual_config.py). It returns inert frames; card transmits them.

Switching, engaged (Panda rules in hyundai_hg.h, "dual"):
  LKAS -> SPAS  torque to zero at the release rate, one zero frame with the
                request bit and one without (the Panda keeps the latch for a
                switch), then request 2 until the MDPS's SPAS side rests,
                then the 3 -> 4 -> 5 handshake.
  SPAS -> LKAS  request 7 until the MDPS leaves 3..5, then neutral 0x248 under
                the 51 km/h floor for 500 ms, then the LKAS request.
Not engaged, the protocol simply changes with the speed.

0.4.1: the LKAS button acts on release, and a 5 s hold switches the mode:
Auto (above) -> LKAS only -> SPAS only -> Auto. Engaged, the new mode takes over
at the next straight inside the Panda's band, otherwise at the next engagement.
"""
from opendbc.car.hyundai_hg import dual_config as dcfg
from opendbc.car.hyundai_hg.hg_controller import Controller as LkasController, PANDA_GRACE_US, steering_angle
from opendbc.car.hyundai_hg.spas_controller import Controller as SpasController

LKAS, SPAS = "lkas", "spas"
AUTO = "auto"
SPAS_BELOW_RAW = int(dcfg.SPAS_BELOW_KPH * 32)
LKAS_FROM_RAW = int(dcfg.LKAS_FROM_KPH * 32)
# Engaged switches stay inside the Panda's band (under 45 km/h to SPAS, from
# 40 km/h to LKAS). An LKAS -> SPAS release in progress gives up at 44 km/h.
BAND_TO_SPAS_BELOW_RAW = int(dcfg.BAND_TO_SPAS_BELOW_KPH * 32)
BAND_TO_LKAS_FROM_RAW = int(dcfg.BAND_TO_LKAS_FROM_KPH * 32)
RELEASE_SPEED_MARGIN_RAW = 2 * 32
# No LKAS -> SPAS switch this soon after a driver pause ended: the Panda's
# standby window (500 ms) would make the cancel a standby frame.
PAUSE_CLEAR_US = PANDA_GRACE_US + 150_000
# Engaged, the SPAS idle wait ends at this age at the latest (Panda: 1 s of 2).
SPAS_WAIT_LIMIT_US = 900_000


class DualController:
  def __init__(self):
    self.lkas = LkasController()
    self.lkas.latch_external = True
    self.lkas.dual = True
    self.spas = SpasController()
    self.spas.latch_external = True
    self.mode = LKAS
    self.mode_since = 0
    self.phase = None
    self.phase_since = 0
    self.latched = False
    self.button_down = True  # held at start must first be released
    self.button_press_seen = False
    self.button_frames = 0
    self.preference = AUTO  # 0.4.1: Auto, LKAS only or SPAS only; every drive starts in Auto
    self.preference_changes = 0
    self.preference_announce = None  # read (and cleared) by carstate for the screen message
    self.reason = "not_armed"
    self.spas_allowed = True  # False: LKAS only (tests of the v0.3.19 behaviour)
    self.wake_since = None  # first 0x248 of this drive
    # 0.4.1: not engaged, a missing feedback message is woken with its own
    # protocol's idle frames for WAKE_US, once per drive and protocol, at any
    # speed (e.g. a drive that starts above 46 km/h never sent 0x390).
    self.woken = {LKAS: False, SPAS: False}
    self.wake_target, self.wake_target_since = None, 0
    self.switches = {"lkas_to_spas": 0, "spas_to_lkas": 0, "idle_to_spas": 0, "idle_to_lkas": 0}
    self.handover_aborts = 0
    self.panda_tx_rejections_seen = 0
    self.last_panda_tx_rejected_us = None
    self.last_panda_tx_rejected_data = None
    self._built = True

  # --- what carstate / carcontroller read -----------------------------------
  def __getattr__(self, name):
    # Read-only view of the protocol in use (counters, reasons, timing) for
    # tools and tests written against the single-protocol controllers.
    if name in ("lkas", "spas", "mode") or name.startswith("__"):
      raise AttributeError(name)
    return getattr(self.active_controller, name)

  def __setattr__(self, name, value):
    # Writes to a protocol field must name the controller (hg.lkas.x = ...);
    # a write here would only shadow it.
    if self.__dict__.get("_built") and name not in self.__dict__ and not hasattr(type(self), name) and \
       (hasattr(self.lkas, name) or hasattr(self.spas, name)):
      raise AttributeError(f"set {name} on hg.lkas or hg.spas")
    super().__setattr__(name, value)

  @property
  def active_controller(self):
    return self.lkas if self.mode == LKAS else self.spas

  @property
  def armed(self):
    return self.latched

  @property
  def driver_paused(self):
    return self.active_controller.driver_paused

  @property
  def last_active(self):
    return bool(self.latched and self.active_controller.last_active)

  @property
  def tx_started(self):
    return self.lkas.tx_started or self.spas.tx_started

  @property
  def last_torque(self):
    return self.lkas.last_torque if self.mode == LKAS else 0

  @property
  def samples(self):
    return {**self.spas.samples, **self.lkas.samples}

  def measured_angle(self):
    item = self.lkas.samples.get((0, 0x2B0))
    return steering_angle(item[1]) if item else 0.

  def wheel_raw(self):
    """(fastest, slowest) wheel in 1/32 km/h, or None before 0x4B0."""
    item = self.lkas.samples.get((0, 0x4B0))
    if not item:
      return None
    speeds = [int.from_bytes(item[1][i:i + 2], "little") & 0x3FFF for i in (0, 2, 4, 6)]
    return max(speeds), min(speeds)

  # --- receive ---------------------------------------------------------------
  def feed(self, address, data, bus, now_us):
    self.lkas.feed(address, data, bus, now_us)
    self.spas.feed(address, data, bus, now_us)
    if bus == 0 and address == 0x050 and len(data) == 4:
      down = bool(data[3] & 16)
      if down:
        if not self.button_down:
          self.button_press_seen, self.button_frames = True, 0
        self.button_frames = min(self.button_frames + 1, 255)
        if self.button_press_seen and self.button_frames == dcfg.HOLD_FRAMES:
          self.next_preference()
      elif self.button_down and self.button_press_seen:
        # Released: the same frame count as the Panda decides.
        self.button_press_seen = False
        if self.latched:
          if self.button_frames < dcfg.HOLD_FRAMES:
            self.disarm("physical_button_cancel")
        elif self.button_frames <= dcfg.TAP_FRAMES:
          self.try_arm(now_us)
      self.button_down = down
    self.check(now_us)

  def next_preference(self):
    if not self.spas_allowed:
      return  # LKAS-only test stack
    self.preference = dcfg.MODES[(dcfg.MODES.index(self.preference) + 1) % len(dcfg.MODES)]
    self.preference_changes += 1
    self.preference_announce = self.preference

  def panda_tx_rejected(self, data, now_us):
    if len(data) not in (4, 7):
      return
    self.lkas.panda_tx_rejected(data, now_us) if len(data) == 4 else self.spas.panda_tx_rejected(data, now_us)
    self.disarm("panda_tx_rejected")
    self.panda_tx_rejections_seen += 1
    self.last_panda_tx_rejected_us = now_us
    self.last_panda_tx_rejected_data = bytes(data).hex()

  def feedback_fresh(self, now_us):
    """The Panda drops steering when 0x250 or 0x392 is missing for 1 s."""
    for controller, key in ((self.lkas, (0, 0x250)), (self.spas, (0, 0x392))):
      item = controller.samples.get(key)
      if item is None or not 0 <= now_us - item[0] <= dcfg.FEEDBACK_MAX_AGE_US:
        return f"mdps_feedback_missing_0x{key[1]:03X}"
    return None

  def try_arm(self, now_us):
    missing = self.feedback_fresh(now_us) if self.spas_allowed else None
    if missing:
      self.reason = missing
    elif self.mode == LKAS:
      if self.lkas.ready(now_us) and not self.lkas.toi_unavailable():
        self.latched = True
        self.lkas.latch(now_us)
        self.reason = "armed"
      else:
        self.reason = "lkas_unavailable" if self.lkas.toi_unavailable() else self.lkas.reason
    else:
      if self.spas.ready(now_us) and self.spas.arm_stable(now_us):
        self.latched = True
        self.spas.latch(now_us)
        self.reason = "armed"
      else:
        self.reason = self.spas.reason if not self.spas.ready(now_us) else "spas_feedback_not_resting"

  def disarm(self, reason):
    was = self.latched
    self.latched = False
    self.lkas.armed = False
    if self.spas.armed:
      self.spas.disarm(reason)
    if self.phase is not None:
      self.handover_aborts += int(was)
    self.phase = None
    self.reason = reason

  def expects_armed(self):
    """Which controller must still hold the latch in this phase."""
    if self.mode == LKAS:
      return self.lkas if self.phase != "lkas_shutdown" else None
    return self.spas

  def check(self, now_us):
    if not self.latched:
      return
    missing = self.feedback_fresh(now_us) if self.spas_allowed else None
    if missing:
      self.disarm(missing)
      return
    controller = self.expects_armed()
    if controller is not None and not controller.armed:
      self.disarm(controller.reason)

  # --- transmit ---------------------------------------------------------------
  def feedback_missing(self, protocol, now_us):
    controller, key = (self.lkas, (0, 0x250)) if protocol == LKAS else (self.spas, (0, 0x392))
    item = controller.samples.get(key)
    return item is None or not 0 <= now_us - item[0] <= dcfg.FEEDBACK_MAX_AGE_US

  def wanted_mode(self, now_us):
    if not self.spas_allowed or self.wake_since is None or now_us - self.wake_since < dcfg.WAKE_US:
      return LKAS
    if not self.latched:
      if self.wake_target is not None and now_us - self.wake_target_since >= dcfg.WAKE_US:
        self.wake_target = None
      if self.wake_target is None:
        for protocol in (SPAS, LKAS):
          if not self.woken[protocol] and self.feedback_missing(protocol, now_us):
            self.woken[protocol] = True
            self.wake_target, self.wake_target_since = protocol, now_us
            break
      if self.wake_target is not None:
        return self.wake_target
    if self.preference != AUTO:
      return self.preference
    speeds = self.wheel_raw()
    if speeds is None:
      return self.mode
    fastest, slowest = speeds
    if fastest < SPAS_BELOW_RAW:
      return SPAS
    if slowest >= LKAS_FROM_RAW:
      return LKAS
    return self.mode

  def set_mode(self, mode, now_us):
    self.mode, self.mode_since = mode, now_us
    if mode == SPAS:
      self.spas.resume(now_us)
    else:
      self.lkas.resume(now_us)

  def idle_switch_ok(self):
    if self.mode == LKAS:
      return not self.lkas.last_active and not self.lkas.last_request_bit and self.lkas.last_torque == 0
    return self.spas.last_command_state not in (3, 4, 5) and self.spas.feedback_state not in (3, 4, 5)

  def near_straight(self):
    return abs(self.measured_angle()) < dcfg.SWITCH_MAX_ANGLE_DEG

  def lkas_release_ok(self, now_us, enabled, controls_enabled):
    lk = self.lkas
    speeds = self.wheel_raw()
    pause_clear = not lk.panda_paused and (lk.panda_pause_end is None or now_us - lk.panda_pause_end >= PAUSE_CLEAR_US)
    return bool(enabled and controls_enabled and lk.armed and lk.last_active and lk.last_request_bit and
                not lk.driver_paused and pause_clear and not lk.angle_paused and not lk.last_standby and
                not lk.toi_unavailable() and self.near_straight() and speeds is not None and
                speeds[0] < BAND_TO_SPAS_BELOW_RAW + RELEASE_SPEED_MARGIN_RAW and
                (self.phase == "lkas_release" or speeds[0] < BAND_TO_SPAS_BELOW_RAW))

  def spas_release_ok(self, enabled, controls_enabled):
    sp = self.spas
    speeds = self.wheel_raw()
    return bool(enabled and controls_enabled and sp.armed and sp.last_active and not sp.paused and
                sp.feedback_state == 5 and self.near_straight() and speeds is not None and
                speeds[1] >= BAND_TO_LKAS_FROM_RAW)

  def step(self, requested_torque, lateral_enabled, now_us, controls_enabled=None, target_angle=0.):
    if controls_enabled is None:
      controls_enabled = lateral_enabled
    self.check(now_us)
    if self.wake_since is not None and self.mode == LKAS:
      self.woken[LKAS] = True  # the drive's first second is LKAS's wake
    want = self.wanted_mode(now_us)
    if not self.latched:
      self.phase = None
      if want != self.mode and self.idle_switch_ok():
        self.switches["idle_to_spas" if want == SPAS else "idle_to_lkas"] += 1
        self.set_mode(want, now_us)
    elif self.phase is None and want != self.mode:
      if self.mode == LKAS and self.lkas_release_ok(now_us, lateral_enabled, controls_enabled):
        self.phase, self.phase_since = "lkas_release", now_us
      elif self.mode == SPAS and self.spas_release_ok(lateral_enabled, controls_enabled):
        self.phase, self.phase_since = "spas_release", now_us

    # SPAS -> LKAS completes once a 7 has gone out and the MDPS has left 3..5.
    if self.phase == "spas_release" and self.spas.last_command_state == 7 and self.spas.feedback_state not in (3, 4, 5):
      self.spas.armed = False
      self.spas.reason = "handover_to_lkas"
      self.set_mode(LKAS, now_us)
      self.lkas.latch(now_us, settle_us=dcfg.LKAS_HANDOVER_SETTLE_US, wait_us=dcfg.LKAS_HANDOVER_WAIT_US)
      self.phase, self.phase_since = "lkas_settle", now_us
      self.switches["spas_to_lkas"] += 1

    frames = self.step_lkas(requested_torque, lateral_enabled, now_us, controls_enabled) if self.mode == LKAS \
      else self.step_spas(target_angle, lateral_enabled, now_us, controls_enabled)
    self.check(now_us)
    if self.latched and self.phase is None:
      self.reason = self.active_controller.reason
    return frames

  def step_lkas(self, torque, enabled, now_us, controls_enabled):
    lk = self.lkas
    if self.phase == "lkas_release":
      if not self.lkas_release_ok(now_us, enabled, controls_enabled) or \
         now_us - self.phase_since > dcfg.LKAS_RELEASE_TIMEOUT_US:
        self.phase = None  # the switch waits; LKAS steers on
        self.handover_aborts += 1
      elif lk.last_torque == 0:
        # Released: one zero frame with the request bit (as every LKAS
        # shutdown), then the cancel below. The latch stays with us.
        self.phase = "lkas_shutdown"
        return lk.step(0, False, now_us, controls_enabled)
      else:
        return lk.step(0, True, now_us, controls_enabled)
    if self.phase == "lkas_shutdown":
      frames = lk.step(0, False, now_us, controls_enabled)  # request off, zero: the Panda's cancel
      self.set_mode(SPAS, now_us)
      self.spas.latch(now_us, control_seen=True)
      self.phase, self.phase_since = "spas_wait", now_us
      self.switches["lkas_to_spas"] += 1
      return frames
    frames = lk.step(torque, enabled, now_us, controls_enabled)
    if frames and self.wake_since is None:
      self.wake_since = now_us
    if self.phase == "lkas_settle" and (lk.last_active or not lk.armed):
      self.phase = None
    return frames

  def step_spas(self, target_angle, enabled, now_us, controls_enabled):
    sp = self.spas
    if self.phase == "spas_release":
      if now_us - self.phase_since > dcfg.SPAS_RELEASE_TIMEOUT_US:
        self.disarm("spas_release_timeout")  # the SPAS controller cancels with 7 as usual
      else:
        return sp.step(target_angle, False, now_us, controls_enabled, handover=True)
    if self.phase == "spas_wait":
      if now_us - self.phase_since > SPAS_WAIT_LIMIT_US:
        self.disarm("spas_handover_timeout")
      elif now_us - self.phase_since >= dcfg.SPAS_HANDOVER_WAIT_US and sp.feedback_state in (2, 3, 7) \
           and not sp.paused and enabled and controls_enabled:
        self.phase = None
      else:
        return sp.step(target_angle, False, now_us, controls_enabled, handover=True)
    return sp.step(target_angle, enabled, now_us, controls_enabled)
