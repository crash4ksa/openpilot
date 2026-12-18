from opendbc.car import structs
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.manual_input import ManualInput, TEST_CAR


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.manual = ManualInput()

  def update(self, CC, CC_SP, CS, now_nanos):
    self.frame += 1
    applied = structs.CarControl.Actuators()
    if self.CP.carFingerprint != TEST_CAR:
      return applied, []
    request = self.manual.read(now_nanos)
    enabled = bool(CC.enabled and CC.latActive and CS.out.canValid and not CS.out.canTimeout and
                   not CS.out.vehicleSensorsInvalid and request is not None)
    frames = CS.hg.step(request if request is not None else 0, enabled, now_nanos // 1000)
    applied.torque = CS.hg.last_torque / 200.
    applied.torqueOutputCan = CS.hg.last_torque
    return applied, [CanData(f.address, f.data, f.bus) for f in frames]
