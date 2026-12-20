from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.hyundai_hg.carcontroller import CarController
from opendbc.car.hyundai_hg.carstate import CarState
from opendbc.car.hyundai_hg.values import encode_buses, HGRxRouter, CAMERA_BUS, MDPS_BUS
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg import beta_config as cfg
from opendbc.car.hyundai_hg.selection import selected_gain_profile


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.hg_rx_router = HGRxRouter()

  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs):
    ret.brand = "hyundai_hg"
    ret.flags = encode_buses(fingerprint)
    ret.dashcamOnly = True
    ret.passive = True
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
    ret.openpilotLongitudinalControl = False
    ret.alphaLongitudinalAvailable = False
    ret.pcmCruise = False
    ret.radarUnavailable = True
    ret.autoResumeSng = False
    ret.enableBsm = False
    ret.maxLateralAccel = 0.
    # Inert values needed by consumers of CarParams. Not a steering tune.
    ret.steerActuatorDelay = 0.1
    ret.lateralTuning.init("pid")
    ret.lateralTuning.pid.kpBP = [0.]
    ret.lateralTuning.pid.kpV = [0.]
    ret.lateralTuning.pid.kiBP = [0.]
    ret.lateralTuning.pid.kiV = [0.]
    ret.lateralTuning.pid.kf = 0.
    if candidate == cfg.BETA_CAR:
      ret.flags = CAMERA_BUS << 4  # car=0, camera=1; isolated MDPS=2 is routed internally
      ret.dashcamOnly = False
      ret.passive = False
      ret.minSteerSpeed = cfg.MIN_ACTIVE_SPEED_KPH / 3.6
      ret.minEnableSpeed = cfg.MIN_ENGAGE_SPEED_KPH / 3.6
      ret.steerAtStandstill = True
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiHgExperimental, cfg.SAFETY_PARAM)]
      ret.steerActuatorDelay = cfg.STEER_ACTUATOR_DELAY_S
      ret.steerLimitTimer = 0.4
      ret.maxLateralAccel = 2.5
      # Development gain profiles, not a calibrated HG tune (beta_config.py).
      # 0.3.14: scaled for the 250-count PID output (same counts per degree).
      gains = cfg.loaded_gains(selected_gain_profile())
      ret.lateralTuning.pid.kpBP = cfg.PID_SPEED_BP_MS
      ret.lateralTuning.pid.kpV = gains["kp"]
      ret.lateralTuning.pid.kiBP = cfg.PID_SPEED_BP_MS
      ret.lateralTuning.pid.kiV = gains["ki"]
      ret.lateralTuning.pid.kf = gains["kf"]
    return ret

  def update(self, can_packets):
    if self.CP.carFingerprint == cfg.BETA_CAR:
      rejected = []
      routed_packets = []
      for timestamp, frames in can_packets:
        routed = []
        for address, data, bus in frames:
          if address == 0x3A0 and bus == 0:
            self.CS.hg_hud_external_seen = True
          if address in (0x248, 0x390) and bus == 192 + MDPS_BUS:  # dual: both command streams
            rejected.append((data, timestamp // 1000))
          logical_bus = self.hg_rx_router.source(address, bus, timestamp // 1000, self.CS.hg.armed)
          if logical_bus is not None:
            self.CS.hg.feed(address, data, logical_bus, timestamp // 1000)
            routed.append(CanData(address, data, logical_bus))
        routed_packets.append((timestamp, routed))
      can_packets = routed_packets
      # Rejection dominates all input in this batch, including a button edge.
      # A new physical press in a later batch is required to re-arm.
      for data, timestamp_us in rejected:
        self.CS.hg.panda_tx_rejected(data, timestamp_us)
    return super().update(can_packets)
