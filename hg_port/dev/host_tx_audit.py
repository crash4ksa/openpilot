"""Observe parked host requests and their TXOK echoes; never transmit CAN.

The sendcan and can subscriptions have independent drain order. Matching uses
their monotonic event timestamps, full payload and destination, consuming each
echo once. A successful audit establishes observed controller TX completion,
not MDPS application-level acceptance or the cause of aggregate TX counters.
"""
from collections import defaultdict, deque


def require_inactive_request(address, data, bus, include_hud=False):
  data = bytes(data)
  if include_hud and address == 0x3A0:
    if bus != 0 or data != b'\x01'+bytes(7):
      raise RuntimeError('Expected idle-only host display CAN0 0x3A0/DLC8 during parked check')
    return
  if (address, bus, len(data)) != (0x248, 2, 4):
    raise RuntimeError(f'Unexpected host TX CAN{bus} 0x{address:03X}/DLC{len(data)} during parked check')
  if data[3] != sum(data[:3]) % 256:
    raise RuntimeError('Host 0x248 checksum invalid during parked check')
  raw = int.from_bytes(data, 'little')
  if raw & 0x7ff != 1024 or raw & 0x3000:
    raise RuntimeError('Host 0x248 is nonzero or active during parked check')


class HostTxAudit:
  DEADLINE = .100  # observer bound only; native control/pacing is unchanged

  def __init__(self, start, duration, include_hud=False):
    self.start, self.end = start, start + duration
    self.pending = defaultdict(deque)
    self.early = defaultdict(deque)
    self.expected = self.matched = 0
    self.include_hud = include_hud
    self.hud_expected = self.hud_matched = 0
    self.latest_send = None
    self.latest_hud = None
    self.maximum_delay_ms = 0.
    self.failures = []

  def _matched(self, sent, echoed, hud=False):
    self.matched += 1
    self.hud_matched += int(hud)
    self.maximum_delay_ms = max(self.maximum_delay_ms, (echoed-sent)*1000.)

  def feed_send(self, address, data, bus, stamp):
    require_inactive_request(address, data, bus, self.include_hud)
    if not self.start <= stamp < self.end:
      return
    data = bytes(data)
    previous = self.latest_hud if address == 0x3A0 else self.latest_send
    if previous is not None and stamp < previous:
      raise RuntimeError('Host sendcan timestamps went backwards')
    if address == 0x3A0:
      self.latest_hud = stamp
      self.hud_expected += 1
    else:
      self.latest_send = stamp
    self.expected += 1
    echoes = self.early.get(data)
    while echoes and echoes[0] < stamp:
      echoes.popleft()
    if echoes and 0 <= echoes[0]-stamp <= self.DEADLINE:
      self._matched(stamp, echoes.popleft(),address==0x3A0)
      if not echoes:
        self.early.pop(data, None)
    else:
      self.pending[data].append(stamp)

  def feed_can(self, address, data, source, stamp):
    if stamp < self.start:
      return
    if source in (192,193,194):
      raise RuntimeError(f'Rejected TX echo CAN{source-192} 0x{address:03X}; data={bytes(data).hex()}')
    if address not in ((0x248,0x3A0) if self.include_hud else (0x248,)) or source not in (128,129,130):
      return
    require_inactive_request(address, data, source-128, self.include_hud)
    data = bytes(data)
    queue = self.pending.get(data)
    if queue and 0 <= stamp-queue[0] <= self.DEADLINE:
      self._matched(queue.popleft(), stamp,address==0x3A0)
      if not queue:
        self.pending.pop(data, None)
    else:
      self.early[data].append(stamp)

  def check(self, now):
    for data, queue in tuple(self.early.items()):
      while queue and now-queue[0] > self.DEADLINE:
        queue.popleft()
      if not queue:
        self.early.pop(data, None)
    expired = [{'id':'0x3A0' if len(data)==8 else '0x248','data': data.hex(),
                'counter': None if len(data)==8 else (int.from_bytes(data,'little') >> 14) & 15,
                'age_ms': round((now-queue[0])*1000,2), 'pending_same_payload': len(queue)}
               for data,queue in self.pending.items() if queue and now-queue[0] > self.DEADLINE]
    if expired:
      self.failures = expired[:20]
      f=expired[0]
      return f"No host {f['id']} TX echo within 100 ms; data={f['data']}"
    last = self.start if self.latest_send is None else self.latest_send
    if min(now,self.end)-last > self.DEADLINE:
      return 'Missing/stale inactive host sendcan stream (0x248 CAN2)'
    if self.include_hud and min(now,self.end)-(self.start if self.latest_hud is None else self.latest_hud) > self.DEADLINE:
      return 'Missing/stale idle cluster host stream (0x3A0 CAN0)'
    if now >= self.end+self.DEADLINE:
      if not self.expected or self.pending or self.expected != self.matched:
        return 'Host 0x248 TX-echo audit is incomplete'
    return None

  def done(self, now):
    return now >= self.end+self.DEADLINE and self.check(now) is None

  def report(self):
    return {'expected': self.expected, 'matched': self.matched,
            'pending': sum(map(len,self.pending.values())),
            'maximum_observed_echo_delay_ms': round(self.maximum_delay_ms,3),
            'hud_expected':self.hud_expected,'hud_matched':self.hud_matched,
            'deadline_ms': 100, 'missing_echoes': self.failures,
            'request_filter': 'CAN2 0x248, valid checksum, torque=0, active=0, flag13=0'}
