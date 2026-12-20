import math

from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.hyundai_hg.parser import HGCanParser
from opendbc.car.hyundai_hg.values import DBC_NAME, decode_buses
from opendbc.car.hyundai_hg.beta_config import BETA_CAR, BRAKE_DISAGREE_S, GEAR_UNKNOWN_HOLD_S
from opendbc.car.hyundai_hg.dual_controller import DualController, SPAS


# 0.4.1: steering mode -> number of altButton2 events announcing it.
MODE_ANNOUNCE_EVENTS = {"auto": 1, "lkas": 2, "spas": 3}

# Read-only display threshold. Beta uses the 150-count driver-pause latch.
DRIVER_PRESSED_DISPLAY_COUNTS = 50


class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.previous_lkas_button = False
    self.previous_angle = None
    self.previous_angle_time = 0
    self.angle_rate = 0.
    self.brake_disagreement_since = None
    self.diagnostics = {}
    self.hg = DualController()
    self.hg_hud_external_seen = False
    self.previous_armed = False
    self.enable_edge = False
    self.last_known_gear = None
    self.gear_unknown_since = None

  def update(self, can_parsers):
    cp, body = (can_parsers[bus] for bus in (Bus.pt, Bus.body))
    cam = can_parsers.get(Bus.cam)
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    wheel = cp.vl["AZERA_WHEEL_SPEEDS_4B0"]
    speeds = [wheel[name] for name in ("WheelSpeedFL", "WheelSpeedFR", "WheelSpeedRL", "WheelSpeedRR")]
    self.parse_wheel_speeds(ret, *speeds)
    for field, speed in zip(("fl", "fr", "rl", "rr"), speeds, strict=True):
      setattr(ret.wheelSpeeds, field, float(speed * CV.KPH_TO_MS))
    ret.standstill = max(speeds) < 0.1

    angle = cp.vl["AZERA_STEER_ANGLE_2B0"]
    ret.steeringAngleDeg = float(angle["SteeringAngle"])
    angle_time = cp.ts_nanos["AZERA_STEER_ANGLE_2B0"]["SteeringAngle"]
    if angle_time > self.previous_angle_time:
      if self.previous_angle is not None and self.previous_angle_time:
        dt = (angle_time - self.previous_angle_time) * 1e-9
        self.angle_rate = (ret.steeringAngleDeg - self.previous_angle) / dt
      self.previous_angle = ret.steeringAngleDeg
      self.previous_angle_time = angle_time
    # The DBC SteeringRate field is unsigned; derive a signed rate from angle.
    ret.steeringRateDeg = float(self.angle_rate)
    mdps = cp.vl["AZERA_MDPS_STATUS_250"]
    ret.steeringTorque = float(mdps["DriverTorque"])
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > DRIVER_PRESSED_DISPLAY_COUNTS, 5)
    if self.CP.carFingerprint == BETA_CAR:
      ret.steeringPressed = self.hg.driver_paused
    ret.steerFaultTemporary = bool(mdps["ToiFault"] or mdps["FailStat"])
    if self.CP.carFingerprint == BETA_CAR and self.hg.mode == SPAS:
      # dual: while SPAS steers, its own status decides (as SPAS 0.4.6.1).
      ret.steerFaultTemporary = self.hg.spas.feedback_state in (6, 8)
    ret.stockLkas = bool(mdps["ToiActive"])
    # MotorOutputRaw has an uncalibrated unit and is retained in diagnostics.
    ret.yawRate = float(cp.vl["AZERA_ESC_DYNAMICS_220"]["YawRate"] * CV.DEG_TO_RAD)

    engine = cp.vl["AZERA_ENGINE_329"]
    brake_switch = int(engine["BrakeSwitch"])
    brake_abs = bool(cp.vl["AZERA_BRAKE_STATUS_430"]["BrakePressedCandidate"])
    ret.brakePressed = brake_switch == 2 or brake_abs
    ret.gasPressed = bool(engine["AcceleratorPedal"] > 0 or cp.vl["AZERA_ENGINE_260"]["GasPressedRaw"])
    now = cp._last_update_nanos
    if (brake_switch == 2) != brake_abs:
      if self.brake_disagreement_since is None:
        self.brake_disagreement_since = now
    else:
      self.brake_disagreement_since = None
    # 0.3.17: same window as the Panda and the controller (was 50 ms; on release the
    # ABS bit drops about 50 ms before the engine switch).
    brake_disagrees = (self.brake_disagreement_since is not None and
                       now - self.brake_disagreement_since > int(BRAKE_DISAGREE_S * 1e9))

    ret.gearShifter = self.parse_gear_shifter({0: "P", 7: "R", 6: "N", 5: "D"}.get(int(cp.vl["AZERA_GEAR_59B"]["GearRaw"])))
    # 0.3.14: a gear value outside P/R/N/D appears for a moment while shifting
    # out of N. Keep the last known gear for up to GEAR_UNKNOWN_HOLD_S before
    # reporting "unknown" (which raises vehicleSensorsInvalid).
    if ret.gearShifter != structs.CarState.GearShifter.unknown:
      self.last_known_gear = ret.gearShifter
      self.gear_unknown_since = None
    elif self.last_known_gear is not None:
      if self.gear_unknown_since is None:
        self.gear_unknown_since = now
      if now - self.gear_unknown_since <= GEAR_UNKNOWN_HOLD_S * 1e9:
        ret.gearShifter = self.last_known_gear
    switches = body.vl["AZERA_SWITCHES_050"]
    state = body.vl["AZERA_BODY_690"]
    lamp = int(state["TurnLampRaw"])
    left, right = self.update_blinker_from_lamp(50, bool(lamp & 1), bool(lamp & 2))
    ret.leftBlinker = bool(left or switches["LeftStalk"] or state["HazardSwitch"])
    ret.rightBlinker = bool(right or switches["RightStalk"] or state["HazardSwitch"])
    ret.doorOpen = bool(state["DriverDoorOpen"])
    ret.seatbeltUnlatched = bool(state["SeatbeltUnlatched"])

    lkas_button = bool(switches["LkasButton"])
    ret.buttonEvents = create_button_events(int(lkas_button), int(self.previous_lkas_button), {1: structs.CarState.ButtonEvent.Type.lkas})
    self.previous_lkas_button = lkas_button
    cruise_raw = int(cp.vl["AZERA_CRUISE_DISPLAY_420"]["CruiseDisplayStateRaw"])
    # 0.3.13 (same fix as SPAS 0.4.6.1): 0x30, 0x68 and 0x70 were also seen
    # (cruise buttons pressed while stopped). Bit 0x20 is set whenever the cruise
    # main switch is on.
    ret.cruiseState.available = bool(cruise_raw & 0x20)
    ret.cruiseState.enabled = cruise_raw == 0x28
    ret.cruiseState.nonAdaptive = True
    ret.blockPcmEnable = True
    ret.vehicleSensorsInvalid = bool(angle["SensorStatus"] != 7 or brake_switch not in (1, 2) or brake_disagrees or
                                     abs(ret.steeringTorque) >= 1000 or ret.gearShifter == structs.CarState.GearShifter.unknown)
    # 0.3.13: an unrecognised cruise display value is no longer a sensor fault. It
    # was, and using cruise disengaged steering with "TAKE CONTROL IMMEDIATELY".

    self.diagnostics = {
      "accelerator_percent": float(engine["AcceleratorPedal"]),
      "brake_pressure_raw": float(cp.vl["AZERA_ESC_DYNAMICS_220"]["BrakePressureRaw"]),
      "driver_torque_inverted_nm_candidate": float(cp.vl["AZERA_MDPS_TORQUE_165"]["DriverTorqueInverted"]),
      "motor_output_raw": float(cp.vl["AZERA_MDPS_TORQUE_165"]["MotorOutputRaw"]),
      "steering_rate_unsigned": float(angle["SteeringRate"]),
      "request": dict(cam.vl["AZERA_LKAS_REQUEST_248"]) if cam is not None else {},
      "cluster": dict(cam.vl["AZERA_LKAS_CLUSTER_508"]) if cam is not None else {},
      "mdps": dict(mdps),
      "spas": dict(cp.vl["HG_S_MDPS11_392"]),
      "steering_protocol": self.hg.mode,
    }
    if self.CP.carFingerprint == BETA_CAR:
      self.enable_edge = self.hg.armed and not self.previous_armed
      if self.previous_armed and not self.hg.armed:
        event = structs.CarState.ButtonEvent()
        event.type = structs.CarState.ButtonEvent.Type.cancel
        event.pressed = True
        ret.buttonEvents = list(ret.buttonEvents) + [event]
      self.previous_armed = self.hg.armed
      # 0.4.1: a 5 s LKAS hold changed the steering mode. Announced to
      # selfdrived (car_specific.py: the on-screen message) as 1, 2 or 3
      # altButton2 events for Auto, LKAS only, SPAS only; nothing else uses it.
      if self.hg.preference_announce is not None:
        count = MODE_ANNOUNCE_EVENTS[self.hg.preference_announce]
        event = structs.CarState.ButtonEvent()
        event.type = structs.CarState.ButtonEvent.Type.altButton2
        event.pressed = True
        ret.buttonEvents = list(ret.buttonEvents) + [event] * count
        self.hg.preference_announce = None
    return ret, ret_sp

  def update_button_enable(self, buttonEvents):
    if self.CP.carFingerprint == BETA_CAR:
      return self.enable_edge
    return super().update_button_enable(buttonEvents)

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    main, body, camera = decode_buses(CP.flags)
    # Zero means learn the frequency. Only measured rates are specified here.
    # NaN marks optional monitoring messages; they do not gate CAN validity.
    parsers = {
      Bus.pt: HGCanParser(DBC_NAME, [
        # dual: 0x250 and 0x392 each appear only after the MDPS has seen its
        # protocol; dual_controller.py requires both fresh to arm and to steer.
        ("AZERA_MDPS_STATUS_250", math.nan), ("HG_S_MDPS11_392", math.nan),
        ("AZERA_STEER_ANGLE_2B0", 100),
        ("AZERA_WHEEL_SPEEDS_4B0", 0), ("AZERA_ENGINE_329", 0),
        ("AZERA_BRAKE_STATUS_430", 0), ("AZERA_GEAR_59B", 0),
        ("AZERA_CRUISE_DISPLAY_420", 0),
        ("AZERA_MDPS_TORQUE_165", math.nan), ("AZERA_ESC_DYNAMICS_220", math.nan),
        ("AZERA_ENGINE_260", math.nan), ("AZERA_MDPS_LAMP_5E4", math.nan),
      ], main),
      Bus.body: HGCanParser(DBC_NAME, [("AZERA_SWITCHES_050", 5), ("AZERA_BODY_690", 0)], body),
    }
    if CP.carFingerprint != BETA_CAR:
      parsers[Bus.cam] = HGCanParser(DBC_NAME, [
        ("AZERA_LKAS_REQUEST_248", math.nan), ("AZERA_LKAS_CLUSTER_508", math.nan),
        ("AZERA_CAMERA_3A0", math.nan), ("AZERA_CAMERA_53E", math.nan),
      ], camera)
    return parsers
