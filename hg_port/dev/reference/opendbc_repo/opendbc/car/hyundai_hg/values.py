from opendbc.car import Bus, CarSpecs, PlatformConfig, Platforms


DBC_NAME = "hyundai_azera_hg_receive_only"
READ_ONLY_BUILD = True
# These are framework placeholders copied from MOCK, NOT HG control parameters.
# No steering dynamics or torque tuning has been validated by this package.
READ_ONLY_SPECS = CarSpecs(mass=1700., wheelbase=2.70, steerRatio=13.)


class CAR(Platforms):
  HYUNDAI_AZERA_HG_READ_ONLY = PlatformConfig(
    [], READ_ONLY_SPECS, {Bus.pt: DBC_NAME, Bus.body: DBC_NAME, Bus.cam: DBC_NAME},
  )
  # Manual actuator acceptance only. These inert dynamics are not a lane tune.
  HYUNDAI_AZERA_HG_STEER_TEST = PlatformConfig(
    [], READ_ONLY_SPECS, {Bus.pt: DBC_NAME, Bus.body: DBC_NAME, Bus.cam: DBC_NAME},
  )


DBC = CAR.create_dbc_map()

# Protocol signature only; intentionally not registered as a production CAN or
# firmware fingerprint. Read-only discovery may select this on a matching bus.
CORE_SIGNATURE = {0x250: 4, 0x2B0: 5, 0x4B0: 8, 0x329: 8, 0x59B: 8}
BODY_SIGNATURE = {0x050: 4, 0x690: 8}
CAMERA_SIGNATURE = {0x248: 4, 0x508: 5}
PHYSICAL_BUSES = (0, 1, 2)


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
