"""Passive HG discovery independent of camera and initial MDPS responses.

This is a protocol signature, not an OEM hardware/firmware identification.
The lateral beta is on by default since 0.3.18; a selection record that is not
"enabled": true keeps the car read-only (selection.py). No diagnostic TX or forced match.
"""
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai_hg.values import CAR, CORE_SIGNATURE, BODY_SIGNATURE, PHYSICAL_BUSES
from opendbc.car.hyundai_hg.selection import beta_selected
from opendbc.car.vin import VIN_UNKNOWN


def bootstrap_match(latest, counts):
  # These CAR0 inputs exist without 0x248, 0x508 or 0x250. Gear, speed and
  # brake position do not identify a vehicle; operational gates live elsewhere.
  required = {(0,a):n for a,n in (CORE_SIGNATURE | BODY_SIGNATURE).items()}
  if any(len(latest.get(key,b'')) != length or counts.get(key,0) < 2
         for key,length in required.items()):
    return False
  from opendbc.car.hyundai_hg.hg_controller import checksum_ok
  return any(counts.get((bus,0x2B0),0) >= 2 and
             checksum_ok(0x2B0,latest.get((bus,0x2B0),b'')) and
             latest[bus,0x2B0][3] == 7 for bus in (0,2))


def fingerprint_read_only(can_recv):
  finger = gen_empty_fingerprint()
  packet_count, latest, counts = 0, {}, {}
  while packet_count < 200:
    packets = can_recv(wait_for_one=True)
    packet_count += len(packets)
    for packet in packets:
      for frame in packet:
        if frame.src in PHYSICAL_BUSES:
          finger[frame.src][frame.address] = len(frame.dat)
          latest[frame.src,frame.address] = bytes(frame.dat)
          key = frame.src,frame.address
          counts[key] = counts.get(key,0)+1
  match = bootstrap_match(latest,counts)
  candidate = "MOCK"
  if match:
    candidate = CAR.HYUNDAI_AZERA_HG_LATERAL_BETA if beta_selected() else CAR.HYUNDAI_AZERA_HG_READ_ONLY
  carlog.warning("HG passive camera-independent discovery: candidate=%s; no diagnostic TX",candidate)
  # Missing MDPS feedback cannot be replaced by this discovery result. The
  # controller and native policy independently require live valid CAN2 0x250.
  return candidate,finger,VIN_UNKNOWN,[],structs.CarParams.FingerprintSource.can,False
