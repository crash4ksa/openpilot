"""DBC decoding plus explicitly implemented HG receive integrity checks."""

from collections import Counter
from functools import reduce
from operator import xor

from opendbc.can import CANParser


def checksum_ok(address, data):
  if address in (0x248, 0x250):
    return len(data) == 4 and data[3] == (sum(data[:3]) & 0xFF)
  if address == 0x392:
    return len(data) == 8 and data[7] == sum(data[:7]) % 256
  if address == 0x165:
    return len(data) == 8 and data[7] == reduce(xor, data[:7], 0)
  if address == 0x2B0:
    return len(data) == 5 and reduce(xor, (n for b in data for n in (b & 15, b >> 4)), 0) == 0
  return True


def rolling_counter(address, data):
  if address == 0x248:
    return (int.from_bytes(data, "little") >> 14) & 15
  if address == 0x250:
    return data[2] & 15
  if address == 0x392:
    return data[5]
  if address == 0x165:
    return data[6] & 15
  if address == 0x2B0:
    return data[4] & 15
  return None


class HGCanParser(CANParser):
  def __init__(self, dbc_name, messages, bus):
    super().__init__(dbc_name, messages, bus)
    self.integrity_errors = {}
    self.error_counts = Counter()
    self.last_counter = {}
    self.last_raw = {}

  @property
  def can_valid(self):
    return super().can_valid and not self.integrity_errors

  def update(self, packets, sendcan=False):
    filtered = []
    for timestamp, frames in packets:
      accepted = []
      for address, data, bus in frames:
        if bus != self.bus or address not in self.message_states:
          continue
        error = None
        if len(data) != self.message_states[address].size:
          error = "length"
        elif not checksum_ok(address, data):
          error = "checksum"
        else:
          counter = rolling_counter(address, data)
          if counter is not None:
            previous = self.last_counter.get(address)
            # Permit up to three lost frames, but reject frozen or large jumps.
            if previous is not None and not 1 <= ((counter - previous) & (255 if address == 0x392 else 15)) <= 4:
              error = "counter"
            # Resynchronization is for diagnostics only; it never enables TX.
            self.last_counter[address] = counter
        if error is not None:
          self.integrity_errors[address] = error
          self.error_counts[(address, error)] += 1
        else:
          self.integrity_errors.pop(address, None)
          self.last_raw[address] = (timestamp, bytes(data))
          accepted.append((address, data, bus))
      filtered.append((timestamp, accepted))
    return super().update(filtered, sendcan)
