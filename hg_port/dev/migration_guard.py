"""Independent parked HG evidence for upgrading an unidentified passive session.

Pure decoding of subscribed physical CAN. No Panda API, Params writes or TX.
The inactive relay must join CAR0 and MDPS2; verify required signals on both.
This guard authorizes installation only, never beta selection/engagement.
"""
from collections import Counter


class MigrationGate:
  VEHICLE = {0x250:(4,.10), 0x2B0:(5,.10), 0x4B0:(8,.10),
             0x329:(8,.15), 0x430:(8,.15), 0x59B:(8,.30),
             0x050:(4,.60), 0x690:(8,.30)}
  EXPECTED = {(bus,addr):spec for addr,spec in VEHICLE.items() for bus in (0,2)}
  EXPECTED.update({(1,0x248):(4,.10),(1,0x508):(5,.30)})
  INTERESTING = frozenset(addr for _,addr in EXPECTED)

  def __init__(self):
    self.latest = {}
    self.counts = Counter()
    self.lengths = {}
    self.counters = {}
    self.integrity_errors = {}
    self.update_error = None

  @staticmethod
  def _counter(address,data):
    if address == 0x250:
      return data[2] & 15
    if address == 0x2B0:
      return data[4] & 15
    if address == 0x248:
      return (int.from_bytes(data[:3],'little') >> 14) & 15
    return None

  @staticmethod
  def _payload_error(address,data):
    if address in (0x248,0x250) and data[3] != sum(data[:3]) & 255:
      return 'checksum'
    if address == 0x2B0:
      check = 0
      for byte in data:
        check ^= (byte & 15) ^ (byte >> 4)
      if check:
        return 'checksum'
      if data[3] != 7:
        return 'SAS quality'
    if address == 0x250:
      if data[1] & 0xD8:
        return 'MDPS fault/unavailable flags'
      if abs((int.from_bytes(data[:2],'little') & 0x7ff)-1024) >= 1000:
        return 'invalid driver torque'
    if address == 0x4B0 and any(int.from_bytes(data[i:i+2],'little') & 0x3fff for i in (0,2,4,6)):
      return 'wheel speed is not zero'
    if address == 0x59B and data[1] != 0:
      return 'gear is not P'
    if address == 0x430 and not data[5] & 0x40:
      return 'ABS brake is not held'
    if address == 0x329 and ((data[4] & 3) != 2 or data[6] != 0):
      return 'engine brake is not held or accelerator is pressed'
    return None

  def update(self,address,data,bus,stamp):
    self.update_error = None
    if bus not in (0,1,2) or address not in self.INTERESTING:
      return
    key = bus,address
    data = bytes(data)
    self.counts[key] += 1
    self.lengths.setdefault(key,set()).add(len(data))
    self.latest[key] = stamp,data
    if key not in self.EXPECTED:
      return
    expected,_ = self.EXPECTED[key]
    error = 'DLC' if len(data) != expected else self._payload_error(address,data)
    if len(data) == expected:
      count = self._counter(address,data)
      if count is not None:
        previous = self.counters.get(key)
        if previous is not None and not 1 <= ((count-previous) & 15) <= 4:
          error = error or 'frozen/jumped counter'
        self.counters[key] = count
    if error:
      self.update_error = f'CAN{bus} 0x{address:03X}: {error}; data={data.hex()}'
      self.integrity_errors[key] = self.update_error
    else:
      self.integrity_errors.pop(key,None)

  def reason(self,now):
    for (bus,addr),(length,deadline) in self.EXPECTED.items():
      key = bus,addr
      if key not in self.latest:
        return f'Missing physical CAN{bus} 0x{addr:03X}; inactive relay must join CAN0/CAN2, camera is CAN1'
      stamp,data = self.latest[key]
      if len(data) != length or not 0 <= now-stamp <= deadline:
        return f'Stale/invalid physical CAN{bus} 0x{addr:03X}'
      if key in self.integrity_errors:
        return self.integrity_errors[key]
    # Both ports independently confirmed zero real wheel speed, P and brakes.
    # Do not compare whole payloads: counters can be one message apart.
    return None

  def snapshot(self,now):
    return {'expected_layout':'inactive relay: CAR0 joined to MDPS2; camera1 isolated',
            'reason':self.reason(now),
            'observed':{str(bus):{f'0x{addr:03X}':{'count':self.counts[bus,addr],
              'dlc':sorted(self.lengths[bus,addr]),
              'age_ms':round((now-self.latest[bus,addr][0])*1000,1),
              'last':self.latest[bus,addr][1].hex()}
              for b,addr in sorted(self.latest) if b==bus} for bus in (0,1,2)},
            'integrity_errors':list(self.integrity_errors.values()),'can_tx_by_guard':0}
