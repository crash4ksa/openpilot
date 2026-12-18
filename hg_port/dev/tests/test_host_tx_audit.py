"""Read-only host/echo correlation using the actual HG idle encoder."""
import pytest
from host_tx_audit import HostTxAudit, require_inactive_request
from opendbc.car.hyundai_hg.hg_controller import pack_request


def idle(sequence=0):
  return pack_request(bytes.fromhex('00040004'),0,False,sequence)


def complete(echo_first=False):
  a=HostTxAudit(10,.5)
  for i in range(50):
    sent=10+i*.01;echoed=sent+.007;d=idle(i%16)
    if echo_first:
      a.feed_can(0x248,d,130,echoed)
      a.feed_send(0x248,d,2,sent)
    else:
      a.feed_send(0x248,d,2,sent)
      a.feed_can(0x248,d,130,echoed)
    assert a.check(echoed) is None
  return a


@pytest.mark.parametrize('echo_first',[False,True])
def test_complete_parked_requests_match_despite_independent_subscription_order(echo_first):
  a=complete(echo_first)
  assert a.done(10.601)
  assert a.report()['expected']==a.report()['matched']==50
  assert a.report()['pending']==0


@pytest.mark.parametrize('data',[
  bytes.fromhex('00040005'),
  pack_request(bytes.fromhex('00040004'),0,True,0),
  pack_request(bytes.fromhex('00040004'),1,True,0),
  bytes.fromhex('01040005'),  # nonzero inactive, valid checksum
  bytes.fromhex('00240024'),  # bit13, valid checksum
  bytes(8)])
def test_invalid_or_active_commands_block_send_and_echo(data):
  with pytest.raises(RuntimeError):require_inactive_request(0x248,data,2)
  a=HostTxAudit(0,1)
  with pytest.raises(RuntimeError):a.feed_send(0x248,data,2,.1)
  with pytest.raises(RuntimeError):a.feed_can(0x248,data,130,.11)


@pytest.mark.parametrize('address,bus',[(0x248,0),(0x248,1),(0x316,2),(0x6ff,2)])
def test_other_host_traffic_is_not_allowed(address,bus):
  with pytest.raises(RuntimeError):require_inactive_request(address,idle(),bus)


@pytest.mark.parametrize('source',[128,129,192,193,194])
def test_wrong_output_port_or_rejection_stops(source):
  a=HostTxAudit(0,1)
  with pytest.raises(RuntimeError):a.feed_can(0x248,idle(),source,.1)


def test_missing_echo_is_not_hidden_by_later_counters_or_extra_echoes():
  a=HostTxAudit(0,1)
  a.feed_send(0x248,idle(0),2,.01)
  for i in range(1,12):
    a.feed_send(0x248,idle(i),2,.01+i*.01)
    a.feed_can(0x248,idle(i),130,.011+i*.01)
  assert 'No host 0x248 TX echo' in a.check(.121)
  assert a.report()['missing_echoes'][0]['counter']==0
  assert a.report()['pending']==1


def test_one_echo_does_not_match_two_equal_sends():
  a=HostTxAudit(0,1)
  a.feed_send(0x248,idle(),2,.01);a.feed_send(0x248,idle(),2,.02)
  a.feed_can(0x248,idle(),130,.03)
  assert a.report()['matched']==1 and a.report()['pending']==1
  assert a.check(.121)


def test_old_or_late_echo_cannot_acknowledge_current_command():
  for echo in (.005,.111):
    a=HostTxAudit(0,1)
    a.feed_can(0x248,idle(),130,echo)
    a.feed_send(0x248,idle(),2,.01)
    assert a.report()['matched']==0 and a.check(.112)


def test_missing_or_stalled_host_publication_cannot_pass_with_forwarding_only():
  a=HostTxAudit(0,1)
  assert 'Missing/stale' in a.check(.101)
  a.feed_send(0x248,idle(),2,.01);a.feed_can(0x248,idle(),130,.02)
  assert 'Missing/stale' in a.check(.111)
  assert not a.done(1.2)


def test_end_boundary_does_not_include_new_requests_or_mask_last_pending_one():
  a=complete()
  a.feed_send(0x248,idle(2),2,10.5)
  assert a.done(10.601) and a.report()['expected']==50
  a=HostTxAudit(10,.5)
  a.feed_send(0x248,idle(),2,10.49)
  a.feed_send(0x248,idle(1),2,10.51)
  a.feed_can(0x248,idle(1),130,10.52)
  assert not a.done(10.601)


def test_equal_counter_after_wrap_cannot_hide_an_expired_request():
  a=HostTxAudit(0,1)
  a.feed_send(0x248,idle(),2,.01)
  a.feed_send(0x248,idle(),2,.17)
  a.feed_can(0x248,idle(),130,.18)
  assert a.report()['matched']==0 and a.check(.18)
