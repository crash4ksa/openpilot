"""Passive discovery: never query VIN, firmware, or send diagnostic frames."""

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai_hg.values import CAR, CORE_SIGNATURE, BODY_SIGNATURE, CAMERA_SIGNATURE, PHYSICAL_BUSES, matching_bus
from opendbc.car.hyundai_hg.selection import beta_selected
from opendbc.car.vin import VIN_UNKNOWN


def fingerprint_read_only(can_recv):
  finger = gen_empty_fingerprint()
  packet_count = 0
  latest = {}
  counts = {}
  while packet_count < 200:
    packets = can_recv(wait_for_one=True)
    packet_count += len(packets)
    for packet in packets:
      for frame in packet:
        if frame.src in PHYSICAL_BUSES:
          finger[frame.src][frame.address] = len(frame.dat)
          latest[frame.src, frame.address] = bytes(frame.dat)
          counts[frame.src, frame.address] = counts.get((frame.src, frame.address), 0) + 1

  main_bus = matching_bus(finger, CORE_SIGNATURE)
  split = (all(finger[0].get(a) == n for a, n in ({0x4B0: 8, 0x329: 8, 0x59B: 8} | BODY_SIGNATURE).items()) and
           finger[2].get(0x250) == 4 and any(finger[b].get(0x2B0) == 5 for b in (0, 2)))
  candidate = CAR.HYUNDAI_AZERA_HG_READ_ONLY if main_bus is not None or split else "MOCK"
  intercepted = split and all(finger[1].get(a) == n for a, n in CAMERA_SIGNATURE.items())
  selected = beta_selected()
  # MDPS can withhold 0x250 until camera messages reach it. Explicit selection
  # plus a stationary independent signature may start the zero-output gateway.
  # This does not satisfy controller/native RX checks or arm steering: both
  # continue requiring fresh, valid physical CAN2 0x250 before a button press.
  if selected and bootstrap_match(latest, counts):
    candidate = CAR.HYUNDAI_AZERA_HG_LATERAL_BETA
  elif candidate != "MOCK" and intercepted and selected:
    candidate = CAR.HYUNDAI_AZERA_HG_LATERAL_BETA
  carlog.warning("Azera HG passive discovery: candidate=%s main_bus=%s; no diagnostic TX", candidate, main_bus)
  # A protocol signature does not establish an exact hardware/firmware match.
  return candidate, finger, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, False


def bootstrap_match(latest, counts):
  required = {(0,0x316):8, (0,0x4B0):8, (0,0x329):8, (0,0x430):8,
              (0,0x59B):8, (0,0x050):4, (0,0x690):8, (1,0x248):4, (1,0x508):5}
  if any(len(latest.get(key,b'')) != length or counts.get(key,0) < 2
         for key,length in required.items()):
    return False
  from opendbc.car.hyundai_hg.hg_controller import checksum_ok
  sas = [latest.get((b,0x2B0)) for b in (0,2)]
  if not any(d is not None and checksum_ok(0x2B0,d) and d[3] == 7 for d in sas):
    return False
  ems, wheels, engine = latest[0,0x316], latest[0,0x4B0], latest[0,0x329]
  return (all(int.from_bytes(wheels[i:i+2],'little') & 0x3fff == 0 for i in (0,2,4,6)) and
          latest[0,0x59B][1] == 0 and engine[4]&3 == 2 and engine[6] == 0 and
          bool(latest[0,0x430][5]&64) and ems[0]&3 == 1 and
          int.from_bytes(ems[2:4],'little') > 0 and ems[6] != 255 and
          checksum_ok(0x248,latest[1,0x248]))
