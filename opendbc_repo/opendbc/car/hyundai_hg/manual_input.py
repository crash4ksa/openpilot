"""Fresh manual input only; never translate model/planner output into HG torque."""

import math


TEST_CAR = "HYUNDAI_AZERA_HG_STEER_TEST"
MAX_AGE_NS = 200_000_000


def test_mode_requested():
  try:
    from openpilot.common.params import Params
    return Params().get_bool("JoystickDebugMode")
  except (ImportError, OSError, KeyError):
    return False


def decode_manual(message, now_nanos):
  if message is None or not message.valid:
    return None
  if not 0 <= now_nanos - message.logMonoTime <= MAX_AGE_NS:
    return None
  axes = message.testJoystick.axes
  buttons = message.testJoystick.buttons
  if len(axes) != 2 or len(buttons) != 1 or buttons[0]:
    return None
  if not all(math.isfinite(x) for x in axes) or axes[0] != 0 or abs(axes[1]) > 1:
    return None
  return float(axes[1]) * 200.


class ManualInput:
  def __init__(self):
    self.socket = None
    self.message = None

  def read(self, now_nanos):
    from cereal import messaging
    if self.socket is None:
      self.socket = messaging.sub_sock("testJoystick", conflate=True)
    incoming = messaging.recv_one_or_none(self.socket)
    if incoming is not None:
      self.message = incoming
    return decode_manual(self.message, now_nanos)
