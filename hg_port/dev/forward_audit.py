"""Passive one-to-one forwarding/TX-echo accounting for the HG F4 gateway.

This observes the existing ``can`` stream only. Successful F4 transmissions
appear with source 128+destination. An echo is evidence of controller TXOK,
not ECU application-level acceptance. Missing echoes remain a blocking result.
No CAN publisher, Panda API, parameter writes, or changes to firmware behavior.
"""
from collections import Counter, defaultdict, deque


class ForwardAudit:
  DEADLINE = .100  # observation bound, never a change to a control RX deadline
  EARLY_TOLERANCE = 0.  # allow reordered entries only within the SAME host batch
  CAMERA = frozenset((0x508,0x3A0,0x53E))
  BLOCKED = frozenset((0x248,0x340,0x390,0x164))

  def __init__(self, parameter, start, duration, firmware_revision=9):
    if parameter not in (384,4480,20864):
      raise ValueError('Unsupported HG audit profile')
    self.parameter = parameter
    if firmware_revision not in (7,8,9,10,11,14,15,16,17,19):
      raise ValueError('Unsupported HG forwarding revision')
    self.firmware_revision = firmware_revision
    # v0.3.14 firmware: floor 51 km/h, suspended during the driver pause. The
    # audit does not model the pause timers; while driver effort on 0x250 was
    # 100 or more within the last PAUSE_SKIP seconds, EMS11/CLU1 copies to the
    # MDPS are not audited (either payload is legitimate then).
    self.last_effort = None
    # v0.3.17: 51 km/h only while engaged. A 0x248 echo with the request bit set
    # (source 130) marks a session; within REQUEST_SKIP of one either payload is
    # legitimate, otherwise (parked, not engaged) the copy carries the real speed.
    self.last_request = None
    # v0.3.19: armed with the wheel past 85 (angle pause, or waiting after LKAS)
    # there may be no request for any length of time while 51 km/h applies. The
    # cluster status 0x3A0 (source 128 echo) reads 2 or 6 while the comma is
    # engaged or armed; within REQUEST_SKIP of one either payload is legitimate.
    self.last_engaged = None
    self.start, self.end = start, start+duration
    self.pending = defaultdict(deque)
    self.early = defaultdict(deque)
    self.expected = Counter()
    self.matched = Counter()
    self.max_echo_delay_ms = 0.
    self.failures = []

  PAUSE_SKIP = .5
  REQUEST_SKIP = 1.

  def floor_uncertain(self, stamp):
    # v0.3.14: paused for the whole driver pause; v0.3.15: never paused; v0.3.16:
    # paused only in an armed low-speed standby, which needs the driver pause;
    # v0.3.17: applied only while engaged.
    if self.firmware_revision >= 19 and self.last_engaged is not None and stamp-self.last_engaged <= self.REQUEST_SKIP:
      return True
    if self.firmware_revision >= 17:
      return self.last_request is not None and stamp-self.last_request <= self.REQUEST_SKIP
    return (self.firmware_revision in (14, 16) and self.last_effort is not None and
            stamp-self.last_effort <= self.PAUSE_SKIP)

  def destinations(self, bus, address):
    if self.firmware_revision >= 11:
      dual = self.parameter == 20864  # dual SPAS + LKAS: host 0x4F4, MDPS 0x392
      if address in (0x248,0x340,0x390,0x3A0) or (dual and address == 0x4F4):
        return ()
      if address == 0x164:
        return (2,) if bus == 0 else ()
      if bus == 0:
        return () if address in self.CAMERA | {0x250,0x165,0x5E4} | ({0x392} if dual else set()) else (2,)
      if bus == 2:
        return () if address in self.CAMERA | {0x4B0,0x316,0x4F0} else (0,)
      return ()
    if self.firmware_revision >= 9 and address == 0x3A0:
      return ()
    if address == 0x164:
      return (1,2) if self.firmware_revision >= 9 and bus == 0 else ()
    if address in self.BLOCKED:
      return ()
    if bus == 0:
      return () if address in self.CAMERA | {0x250,0x165,0x5E4} else (1,2)
    if bus == 2:
      forbidden = self.CAMERA | {0x4B0}
      if self.firmware_revision >= 8:
        forbidden = forbidden | {0x316}
      return () if address in forbidden else (0,1)
    if bus == 1 and address in self.CAMERA:
      return (0,2)
    return ()

  def copied_data(self, address, data, source, destination):
    data = bytes(data)
    if self.firmware_revision >= 17:
      return data  # not engaged: real speed (engaged copies are skipped)
    ems_floor = 51 if self.firmware_revision >= 14 else 60
    if (self.parameter in (4480,20864) and address == 0x316 and source == 0 and destination == 2 and
        len(data) == 8 and data[0]&3 == 1 and int.from_bytes(data[2:4],'little') > 0 and data[6] < ems_floor):
      data = data[:6] + bytes([ems_floor]) + data[7:]
    if (self.parameter == 20864 and self.firmware_revision >= 11 and address == 0x4F0 and
        source == 0 and destination == 2 and len(data) == 8):
      raw = (int.from_bytes(data[:3],'little') >> 8) & 511
      if self.firmware_revision >= 14:
        floor = 64 if data[0] & 64 else 102
      else:
        floor = 76 if data[0] & 64 else 120
      if raw < floor:
        data = data[:1]+bytes([floor,(data[2]&254)|(floor>>8)])+data[3:]
    return data

  def match(self, source, address, destination, rx_time, echo_time):
    self.matched[source,address,destination] += 1
    self.max_echo_delay_ms = max(self.max_echo_delay_ms, (echo_time-rx_time)*1000.)

  def feed(self, address, data, source, stamp):
    data = bytes(data)
    if address == 0x248 and source == 130 and len(data) == 4 and data[1] & 16:
      self.last_request = stamp
    if address == 0x3A0 and source == 128 and len(data) == 8 and data[0] in (2, 6):
      self.last_engaged = stamp
    if source in (128,129,130):
      if stamp < self.start-self.EARLY_TOLERANCE:
        return
      destination = source-128
      key = destination,address,data
      queue = self.pending.get(key)
      if queue and -self.EARLY_TOLERANCE <= stamp-queue[0][0] <= self.DEADLINE:
        rx_time,origin = queue.popleft()
        if not queue:
          self.pending.pop(key,None)
        self.match(origin,address,destination,rx_time,stamp)
      else:
        self.early[key].append(stamp)
      return
    if address == 0x250 and source == 2 and len(data) == 4:
      effort = (int.from_bytes(data[:2],'little') & 0x7FF) - 1024
      if abs(effort) >= 100:
        self.last_effort = stamp
    if source not in (0,1,2) or not self.start <= stamp < self.end:
      return
    if address in (0x316,0x4F0) and source == 0 and self.floor_uncertain(stamp):
      return
    for destination in self.destinations(source,address):
      self.expected[source,address,destination] += 1
      copied = self.copied_data(address,data,source,destination)
      key = destination,address,copied
      echoes = self.early.get(key)
      while echoes and stamp-echoes[0] > self.EARLY_TOLERANCE:
        echoes.popleft()
      if echoes and -self.EARLY_TOLERANCE <= echoes[0]-stamp <= self.DEADLINE:
        echo_time = echoes.popleft()
        if not echoes:
          self.early.pop(key,None)
        self.match(source,address,destination,stamp,echo_time)
      else:
        self.pending[key].append((stamp,source))

  def check(self, now):
    for key,queue in tuple(self.early.items()):
      while queue and now-queue[0] > self.DEADLINE+self.EARLY_TOLERANCE:
        queue.popleft()
      if not queue:
        self.early.pop(key,None)
    expired=[]
    for (destination,address,data),queue in self.pending.items():
      if queue and now-queue[0][0] > self.DEADLINE:
        stamp,source=queue[0]
        expired.append({'source':source,'destination':destination,'id':f'0x{address:03X}',
                        'data':data.hex(),'age_ms':round((now-stamp)*1000,2),
                        'unmatched_same_payload':len(queue)})
    if expired:
      self.failures = expired[:20]
      f = expired[0]
      return f"No TX echo CAN{f['source']} -> CAN{f['destination']} {f['id']} within 100 ms; data={f['data']}"
    if now >= self.end+self.DEADLINE:
      # All expected frames inside the bounded audit window must have echoes;
      # new traffic after the window must not keep it pending indefinitely.
      if self.pending:
        return 'Forwarding audit has unmatched frames at the end of its window'
      # Ensure actual observation of all six forwarding paths used by HG.
      pairs = {(s,d) for (s,a,d),count in self.matched.items() if count > 0}
      required = {(0,2),(2,0)} if self.firmware_revision >= 11 else {(0,1),(0,2),(2,0),(2,1),(1,0),(1,2)}
      if not required <= pairs:
        return 'Missing forwarding TX-echo paths: '+str(sorted(required-pairs))
    return None

  def done(self, now):
    return now >= self.end+self.DEADLINE and self.check(now) is None

  def report(self):
    return {'expected':sum(self.expected.values()),'matched':sum(self.matched.values()),
            'pending':sum(map(len,self.pending.values())),
            'maximum_observed_echo_delay_ms':round(self.max_echo_delay_ms,3),
            'deadline_ms':100,'missing_echoes':self.failures,
            'paths':{f'CAN{s}:0x{a:03X}->CAN{d}':{'expected':n,'matched':self.matched[s,a,d]}
                     for (s,a,d),n in sorted(self.expected.items())}}
