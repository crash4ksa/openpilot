"""Passive discovery: never query VIN, firmware, or send diagnostic frames."""

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai_hg.values import CAR, CORE_SIGNATURE, PHYSICAL_BUSES, matching_bus
from opendbc.car.vin import VIN_UNKNOWN
from opendbc.car.hyundai_hg.manual_input import test_mode_requested


def fingerprint_read_only(can_recv):
  finger = gen_empty_fingerprint()
  packet_count = 0
  while packet_count < 200:
    packets = can_recv(wait_for_one=True)
    packet_count += len(packets)
    for packet in packets:
      for frame in packet:
        if frame.src in PHYSICAL_BUSES:
          finger[frame.src][frame.address] = len(frame.dat)

  main_bus = matching_bus(finger, CORE_SIGNATURE)
  candidate = CAR.HYUNDAI_AZERA_HG_READ_ONLY if main_bus is not None else "MOCK"
  if candidate != "MOCK" and test_mode_requested():
    # Relay-open routing is explicit in the test interface: vehicle 0, camera 2.
    candidate = CAR.HYUNDAI_AZERA_HG_STEER_TEST
  carlog.warning("Azera HG passive discovery: candidate=%s main_bus=%s; no diagnostic TX", candidate, main_bus)
  # A protocol signature does not establish an exact hardware/firmware match.
  return candidate, finger, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, False
