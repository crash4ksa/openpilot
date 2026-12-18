from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.hyundai_hg.carcontroller import CarController
from opendbc.car.hyundai_hg.carstate import CarState
from opendbc.car.hyundai_hg.values import encode_buses
from opendbc.car.hyundai_hg.manual_input import TEST_CAR


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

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
    if candidate == TEST_CAR:
      ret.flags = 2 << 4  # main=0, body=0, camera=2 after interception
      ret.dashcamOnly = False
      ret.passive = False
      ret.minSteerSpeed = 1. / 3.6
      ret.minEnableSpeed = 1. / 3.6
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiHgExperimental, 200)]
      # Normal lane-controller gains remain zero. The CC accepts fresh manual
      # test input only, gated by selfdrived, the physical LKAS button and Panda.
    return ret

  def update(self, can_packets):
    if self.CP.carFingerprint == TEST_CAR:
      for timestamp, frames in can_packets:
        for address, data, bus in frames:
          self.CS.hg.feed(address, data, bus, timestamp // 1000)
    return super().update(can_packets)
