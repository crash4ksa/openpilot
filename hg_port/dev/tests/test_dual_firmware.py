"""Dual SPAS + LKAS firmware (0.4.0): protocol switching, handover and the
SPAS rules inside the dual image. Native C safety, synthetic frames only."""
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "opendbc_repo"))
from bench_stack import NativeSafety, synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg.hg_controller import NEUTRAL_TEMPLATE, pack_request  # noqa: E402
from opendbc.car.hyundai_hg.spas_controller import pack_spas  # noqa: E402
from tests.test_bus_topology import hardware_forward_idle  # noqa: E402,F401  (fixture)
from tests.test_v0314 import clu_to_mdps, ems_to_mdps  # noqa: E402

FW = (ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h").read_text()


class Dual:
  """Native dual safety, 10 ms receive ticks; 0x248 every tick, 0x390 every other."""

  def __init__(self, native=None, speed=20., wake=True):
    self.s = native if native is not None else NativeSafety()
    self.lib = self.s.lib
    self.now, self.i, self.seq248, self.seq390 = 3_000_000, 0, 0, 0
    self.speed, self.angle, self.driver, self.spas_driver = speed, 0., 0, 0
    self.fb, self.toi = 2, False  # MDPS 0x392 state, 0x250 ToiUnavail
    if wake:
      for _ in range(5):
        assert self.tick248(0, False)

  def rx(self, **kw):
    self.now += 10_000
    self.lib.set_timer(self.now)
    for key, value in (("speed_kph", self.speed), ("angle_deg", self.angle), ("driver", self.driver),
                       ("spas_state", self.fb), ("spas_driver", self.spas_driver), ("toi_unavail", self.toi)):
      kw.setdefault(key, value)
    for f in synthetic_inputs(self.i, **kw):
      if f.src in (0, 1, 2):
        self.lib.safety_rx_hook(self.s.packet(f.address, f.dat, f.src))
    self.i += 1

  def tx248(self, torque, request):
    data = pack_request(NEUTRAL_TEMPLATE, torque, request, self.seq248, cut=not request and torque != 0)
    self.seq248 = (self.seq248 + 1) & 15
    return bool(self.lib.safety_tx_hook(self.s.packet(0x248, data, 2)))

  def tx390(self, state, angle=None):
    data = pack_spas(state, self.angle if angle is None else angle, self.seq390)
    self.seq390 = (self.seq390 + 1) & 255
    return bool(self.lib.safety_tx_hook(self.s.packet(0x390, data, 2)))

  def tx4f4(self):
    return bool(self.lib.safety_tx_hook(self.s.packet(0x4F4, bytes(8), 2)))

  def tick248(self, torque, request, **kw):
    self.rx(**kw)
    return self.tx248(torque, request)

  def tick390(self, state, angle=None, **kw):
    self.rx(**kw)
    ok = self.tx390(state, angle)
    self.rx(**kw)
    return ok

  @property
  def allowed(self):
    return bool(self.lib.get_controls_allowed())

  @property
  def spas_mode(self):
    return bool(self.lib.hg_host_test_spas_mode())

  @property
  def handover(self):
    return bool(self.lib.hg_host_test_handover())

  # --- sessions --------------------------------------------------------------
  def lkas_session(self, torque=40, frames=100):
    value = 0
    for _ in range(frames):
      assert self.tick248(value, True), (self.i, value)
      value = min(torque, value + 5)
    return value

  def lkas_release(self, torque):
    while torque:
      torque = max(0, torque - 5)
      assert self.tick248(torque, True)

  def to_spas_idle(self):
    """Not armed: 0x390 state 2 switches; then the MDPS rests 600 ms."""
    assert self.tick390(2) and self.spas_mode
    for _ in range(30):
      assert self.tick390(2)

  def spas_handshake(self):
    self.fb = 2
    assert self.tick390(3)
    self.fb = 3
    assert self.tick390(4)
    self.fb = 4
    assert self.tick390(5)
    self.fb = 5
    for _ in range(10):
      assert self.tick390(5)


def armed_lkas(speed=35.):
  d = Dual(speed=speed)
  d.rx(button=True)
  assert d.tx248(0, False) and not d.allowed      # 0.4.1: the button acts on release
  d.rx()
  assert d.tx248(0, False) and d.allowed and not d.spas_mode
  return d


def armed_spas(speed=20.):
  d = Dual(speed=speed)
  d.to_spas_idle()
  d.rx(button=True)
  assert d.tx390(2) and not d.allowed             # 0.4.1: the button acts on release
  d.rx()
  assert d.allowed and d.spas_mode
  d.rx()
  return d


# --- identity and protocol selection ------------------------------------------
def test_dual_identity():
  assert "#define HG_ZERO_SPEED_PARAM 0x5180U" in FW
  assert 'BUILDER = "HG-DUAL-SPAS-LKAS-v0.4.' in (ROOT / "panda/SConscript").read_text()


@pytest.mark.parametrize("param", [0x3180, 0x4007, 384])
def test_other_images_parameters_send_nothing(param):
  s = NativeSafety()
  s.lib.select_hg_for_host_test(param)
  d = Dual(s, wake=False)
  assert not d.tick248(0, False) and not d.tick390(2)


def test_starts_in_lkas_mode_and_idle_frames_switch_both_ways():
  d = Dual()
  assert not d.spas_mode
  assert d.tick390(2) and d.spas_mode           # LKAS idle: 0x390 state 2 switches
  assert d.tick390(2)
  assert d.tick248(0, False) and not d.spas_mode  # SPAS idle: neutral 0x248 switches back
  assert d.tick390(7) and d.spas_mode           # 7 may also open SPAS


@pytest.mark.parametrize("state", [3, 4, 5])
def test_spas_cannot_start_with_a_command(state):
  d = Dual()
  assert not d.tick390(state) and not d.spas_mode


@pytest.mark.parametrize("torque,req", [(0, True), (5, False)])
def test_lkas_switch_frame_must_be_neutral(torque, req):
  d = Dual()
  d.to_spas_idle()
  assert not d.tick248(torque, req) and d.spas_mode


def test_spas12_only_in_spas_mode():
  d = Dual()
  d.rx()
  assert not d.tx4f4()
  d.to_spas_idle()
  assert d.tx4f4()
  d.rx(); d.rx(); d.rx()
  assert not d.tx4f4()                           # 40 ms apart at least
  d.rx()
  assert d.tx4f4()


def test_switch_refused_while_the_other_protocol_steers():
  d = armed_lkas()
  d.lkas_session()
  assert not d.tick390(2) and not d.allowed       # LKAS requesting: no switch, and the latch drops
  d = armed_spas()
  d.spas_handshake()
  assert not d.tick248(0, False) and not d.allowed  # MDPS in 5: no switch


# --- arming -----------------------------------------------------------------
def test_spas_arming_needs_the_mdps_resting_500_ms():
  d = Dual()
  assert d.tick390(2) and d.spas_mode
  for _ in range(5):
    assert d.tick390(2)
  d.rx(button=True)
  assert d.tx390(2)
  d.rx()
  assert not d.allowed                            # 180 ms of feedback: refused
  for _ in range(30):
    assert d.tick390(2)
  d.rx(button=True)
  assert d.tx390(2)
  d.rx()
  assert d.allowed


def test_lkas_arming_refused_while_toi_unavailable():
  d = Dual()
  d.toi = True
  d.rx(button=True)
  assert d.tx248(0, False)
  d.rx()
  assert d.tx248(0, False) and not d.allowed
  d.toi = False
  d.rx(button=True)
  assert d.tx248(0, False)
  d.rx()
  assert d.tx248(0, False) and d.allowed


# --- LKAS -> SPAS ------------------------------------------------------------
def test_engaged_lkas_to_spas_keeps_the_latch():
  d = armed_lkas(35.)
  t = d.lkas_session()
  d.lkas_release(t)
  assert d.tick248(0, True) and d.allowed
  assert d.tick248(0, False) and d.allowed and d.handover   # cancel in the band: latch kept
  assert d.tick390(2) and d.allowed and d.spas_mode and not d.handover
  for _ in range(15):
    assert d.tick390(2) and d.allowed
  d.spas_handshake()
  assert d.allowed
  for k in range(20):
    assert d.tick390(5, angle=k * .2) and d.allowed
    d.angle = k * .2


@pytest.mark.parametrize("speed,angle", [(46., 0.), (60., 0.), (35., 21.), (35., -25.)])
def test_lkas_cancel_outside_the_band_is_v0319(speed, angle):
  d = armed_lkas(speed)
  d.angle = angle
  t = d.lkas_session()
  d.lkas_release(t)
  assert d.tick248(0, True)
  for _ in range(2):                                      # v0.3.19: two tolerated cut frames
    assert d.tick248(0, False) and d.allowed and not d.handover
  assert d.tick248(0, False) and not d.allowed and not d.handover   # then an ordinary cancel


def test_lkas_cancel_during_a_driver_pause_is_not_a_handover():
  d = armed_lkas(35.)
  d.lkas_session()
  for _ in range(5):
    assert d.tick248(0, True, driver=300)
  for _ in range(2):
    assert d.tick248(0, False, driver=300) and d.allowed and not d.handover   # the v0.3.19 cuts
  assert d.tick248(0, False, driver=300) and d.allowed and not d.handover     # then standby


def test_handover_window_times_out():
  d = armed_lkas(35.)
  t = d.lkas_session()
  d.lkas_release(t)
  assert d.tick248(0, True) and d.tick248(0, False) and d.handover
  for _ in range(38):
    assert d.tick248(0, False)
  assert d.allowed
  for _ in range(4):
    d.tick248(0, False)
  assert not d.allowed and not d.handover


@pytest.mark.parametrize("torque", [0, 5])
def test_no_lkas_request_inside_the_window(torque):
  d = armed_lkas(35.)
  t = d.lkas_session()
  d.lkas_release(t)
  assert d.tick248(0, True) and d.tick248(0, False) and d.handover
  assert not d.tick248(torque, True) and not d.allowed


def test_no_spas_command_before_the_switch_frame():
  d = armed_lkas(35.)
  t = d.lkas_session()
  d.lkas_release(t)
  assert d.tick248(0, True) and d.tick248(0, False)
  assert not d.tick390(3) and not d.allowed


def test_spas_after_switch_idles_out_after_1s_of_state_2():
  d = armed_lkas(35.)
  t = d.lkas_session()
  d.lkas_release(t)
  assert d.tick248(0, True) and d.tick248(0, False) and d.tick390(2)
  for _ in range(48):
    d.tick390(2)
  assert d.allowed
  for _ in range(4):
    d.tick390(2)
  assert not d.allowed


# --- SPAS -> LKAS ------------------------------------------------------------
def test_engaged_spas_to_lkas_keeps_the_latch():
  d = armed_spas(20.)
  d.spas_handshake()
  d.speed = 50.
  for _ in range(5):
    assert d.tick390(5) and d.allowed
  assert d.tick390(7) and d.allowed and d.handover       # cancel in the band: latch kept
  d.fb = 7
  d.rx()
  assert d.tick248(0, False) and d.allowed and not d.spas_mode and not d.handover
  for _ in range(50):                                     # 500 ms neutral under the floor
    assert d.tick248(0, False) and d.allowed
  t = 0
  for _ in range(100):
    assert d.tick248(t, True) and d.allowed
    t = min(60, t + 5)


def test_spas_to_lkas_waits_for_the_mdps_to_leave_5():
  d = armed_spas(20.)
  d.spas_handshake()
  d.speed = 50.
  assert d.tick390(7) and d.handover
  assert not d.tick248(0, False) and not d.allowed        # still 5: refused, latch dropped


@pytest.mark.parametrize("speed,angle", [(38., 0.), (50., 22.)])
def test_spas_cancel_outside_the_band_disarms(speed, angle):
  d = armed_spas(20.)
  d.spas_handshake()
  d.speed, d.angle = speed, angle
  for _ in range(3):
    d.rx()
  assert d.tick390(7) and not d.allowed


def test_lkas_after_switch_must_request_within_1s():
  d = armed_spas(20.)
  d.spas_handshake()
  d.speed = 50.
  assert d.tick390(7)
  d.fb = 7
  assert d.tick248(0, False) and d.allowed
  for _ in range(98):
    assert d.tick248(0, False)
  assert d.allowed
  for _ in range(4):
    d.tick248(0, False)
  assert not d.allowed


def test_toi_unavailable_after_switch_blocks_the_request_only():
  d = armed_spas(20.)
  d.spas_handshake()
  d.speed = 50.
  assert d.tick390(7)
  d.fb, d.toi = 7, True
  assert d.tick248(0, False) and d.allowed                  # tolerated before a request
  for _ in range(50):
    assert d.tick248(0, False) and d.allowed
  assert not d.tick248(0, True) and not d.allowed


def test_toi_unavailable_clears_then_lkas_steers():
  d = armed_spas(20.)
  d.spas_handshake()
  d.speed = 50.
  assert d.tick390(7)
  d.fb, d.toi = 7, True
  for _ in range(60):
    assert d.tick248(0, False) and d.allowed
  d.toi = False
  assert d.tick248(0, False) and d.tick248(0, True) and d.tick248(5, True) and d.allowed


# --- SPAS rules inside the dual image ------------------------------------------
def test_request_2_is_the_driver_override_exit():
  d = armed_spas(20.)
  d.spas_handshake()
  d.spas_driver = 200
  d.rx(); d.rx()
  assert d.tick390(2) and d.allowed                       # the pause's cancellation: request 2
  for _ in range(10):
    assert d.tick390(2) and d.allowed
  d.spas_driver = 0
  for _ in range(40):                                     # firmware release 200 ms, host waits longer
    assert d.tick390(2) and d.allowed
  d.spas_handshake()
  assert d.allowed


def test_spas_cancel_without_a_pause_and_back_to_2_disarms():
  d = armed_spas(20.)
  d.spas_handshake()
  assert d.tick390(7) and not d.allowed                   # 20 km/h: outside the band


def test_spas_command_without_latch_rejected():
  d = Dual()
  d.to_spas_idle()
  assert not d.tick390(3)


def test_spas_envelope_still_applies():
  d = armed_spas(20.)
  d.spas_handshake()
  assert not d.tick390(5, angle=40.) and not d.allowed   # 40 deg ahead of the wheel


# --- what the MDPS is shown --------------------------------------------------------
def test_speed_copy_follows_the_protocol(hardware_forward_idle):  # noqa: F811
  d = Dual(hardware_forward_idle, speed=30.)
  assert ems_to_mdps(d.s, 30) == 30                       # not armed: real speed
  d.rx(button=True)
  assert d.tx248(0, False)
  d.rx()
  assert d.tx248(0, False) and d.allowed
  assert ems_to_mdps(d.s, 30) == 51 and clu_to_mdps(d.s, 30) == 102   # LKAS armed: 51
  d = Dual(hardware_forward_idle, speed=30.)
  hardware_forward_idle.lib.set_controls_allowed(False)
  d.to_spas_idle()
  assert ems_to_mdps(d.s, 30) == 30
  d.rx(button=True)
  assert d.tx390(2)
  d.rx()
  assert d.allowed
  assert ems_to_mdps(d.s, 30) == 1 and clu_to_mdps(d.s, 30) == 2      # SPAS armed: 1 km/h


def test_spas_mode_needs_fresh_0x392_and_lkas_mode_does_not():
  d = armed_spas(20.)
  d.spas_handshake()
  for _ in range(12):
    d.rx(spas_state=None)
  assert not d.lib.hg_host_test_ready()
  d = armed_lkas(35.)
  for _ in range(12):
    d.rx(spas_state=None)
  assert d.lib.hg_host_test_ready()


@pytest.mark.parametrize("missing", ["0x250", "0x392"])
def test_arming_needs_both_mdps_feedbacks(missing):
  d = Dual()
  d.to_spas_idle()
  drop = {"lkas_feedback": False} if missing == "0x250" else {"spas_state": None}
  for _ in range(46):                                       # 920 ms without it, 0x390 still sent
    d.tick390(2, **drop)
  d.rx(button=True, **drop)
  assert d.tx390(2)
  d.rx(**drop)
  assert not d.allowed
  for _ in range(3):
    assert d.tick390(2)
  d.rx(button=True)
  assert d.tx390(2)
  d.rx()
  assert d.allowed                                          # back: the next press arms
