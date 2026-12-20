from opendbc.car import Bus, CarSpecs, PlatformConfig, Platforms
from opendbc.car.hyundai_hg import beta_config as cfg


DBC_NAME = "hyundai_azera_hg_receive_only"
READ_ONLY_BUILD = True
# These are framework placeholders copied from MOCK, NOT HG control parameters.
# No steering dynamics or torque tuning has been validated by this package.
READ_ONLY_SPECS = CarSpecs(mass=1700., wheelbase=2.70, steerRatio=13.)


class CAR(Platforms):
  HYUNDAI_AZERA_HG_READ_ONLY = PlatformConfig(
    [], READ_ONLY_SPECS, {Bus.pt: DBC_NAME, Bus.body: DBC_NAME, Bus.cam: DBC_NAME},
  )
  HYUNDAI_AZERA_HG_LATERAL_BETA = PlatformConfig(
    [], CarSpecs(mass=cfg.MASS_KG, wheelbase=cfg.WHEELBASE_M, steerRatio=cfg.STEER_RATIO,
                 centerToFrontRatio=cfg.CENTER_TO_FRONT_RATIO, tireStiffnessFactor=cfg.TIRE_STIFFNESS_FACTOR),
    {Bus.pt: DBC_NAME, Bus.body: DBC_NAME},
  )


DBC = CAR.create_dbc_map()

# Protocol signature only; intentionally not registered as a production CAN or
# firmware fingerprint. Read-only discovery may select this on a matching bus.
CORE_SIGNATURE = {0x316: 8, 0x4B0: 8, 0x329: 8, 0x430: 8, 0x59B: 8, 0x4F0: 8}
BODY_SIGNATURE = {0x050: 4, 0x690: 8}
CAMERA_SIGNATURE = {0x248: 4, 0x508: 5}
PHYSICAL_BUSES = (0, 1, 2)

# v0.3.11: CAR0 <-> MDPS2; CAN1 is unused. The relay joins 0/2 when
# released. CAMERA_BUS remains a legacy diagnostic constant, never an input gate.
CAR_BUS, CAMERA_BUS, MDPS_BUS = 0, 1, 2
MDPS_MESSAGES = frozenset((0x165, 0x250, 0x392, 0x5E4))  # dual: SPAS feedback 0x392 too
CAMERA_MESSAGES = frozenset((0x248, 0x508, 0x3A0, 0x53E))


class HGRxRouter:
  """Present isolated MDPS feedback to the existing logical powertrain parser.

  This does not transmit or modify raw CAN logs. SAS 0x2B0 may be a separate
  ECU on CAR or travel with MDPS; select one physical source, never blend two
  sources/counters. Source changes require expiry and an unarmed controller.
  """
  def __init__(self):
    self.angle_bus = None
    self.angle_time_us = None

  def source(self, address, bus, now_us, armed=False):
    if bus not in PHYSICAL_BUSES:
      return None
    if address == 0x2B0:
      if bus not in (CAR_BUS, MDPS_BUS):
        return None
      if self.angle_bus != bus:
        if self.angle_bus is not None and (armed or now_us - self.angle_time_us <= 100_000):
          return None
        self.angle_bus = bus
      self.angle_time_us = now_us
      return CAR_BUS
    if address in MDPS_MESSAGES:
      return CAR_BUS if bus == MDPS_BUS else None
    if address in CAMERA_MESSAGES:
      return None  # v0.3.11 has no stock-camera input or forwarding dependency
    return CAR_BUS if bus == CAR_BUS else None


def matching_bus(fingerprint, signature, fallback=None):
  for bus in PHYSICAL_BUSES:
    observed = fingerprint.get(bus, {})
    if all(observed.get(address) == length for address, length in signature.items()):
      return bus
  return fallback


def encode_buses(fingerprint):
  main = matching_bus(fingerprint, CORE_SIGNATURE, 0)
  body = matching_bus(fingerprint, BODY_SIGNATURE, main)
  camera = matching_bus(fingerprint, CAMERA_SIGNATURE, main)
  return main | (body << 2) | (camera << 4)


def decode_buses(flags):
  buses = (flags & 3, (flags >> 2) & 3, (flags >> 4) & 3)
  if any(bus not in PHYSICAL_BUSES for bus in buses):
    raise ValueError("Invalid HG read-only CAN bus selection")
  return buses
