from contextlib import nullcontext
import json

import pytest
import deploy
import installer_core as core
from tests.test_upgrade import installed_previous, assert_previous


@pytest.fixture
def running_previous(installed_previous, monkeypatch):
  root,state_dir,old,new=installed_previous
  core.save_json(state_dir/'selection.json', {'build_id':deploy.OLD_BUILD_ID,'enabled':True})
  monkeypatch.setattr(deploy.install,'require_loaded_firmware',lambda *a:None)
  monkeypatch.setattr(core,'hold_updates',lambda *a:nullcontext())
  return root,state_dir,old,new


def test_successful_upgrade_selects_new_profile_only_after_both_live_checks(running_previous,monkeypatch):
  root,state_dir,old,new=running_previous
  checks=[]
  def guard(root,seconds,expected_param,firmware_revision):
    assert firmware_revision==10
    checks.append((seconds,expected_param,json.loads((state_dir/'selection.json').read_text())))
  monkeypatch.setattr(deploy.live_check,'observe',guard)
  deploy.apply(root,state_dir,new)
  assert checks[0]==(8,4480,{'build_id':deploy.OLD_BUILD_ID,'enabled':True})
  assert checks[1]==(3,4480,{'build_id':deploy.BUILD_ID,'enabled':False})
  assert json.loads((state_dir/'selection.json').read_text())=={'build_id':deploy.BUILD_ID,'enabled':True}
  core.require_installed(root,state_dir)
  state=json.loads((state_dir/'state.json').read_text())
  from pathlib import Path
  assert json.loads((Path(state['upgrade_snapshot'])/'prior_selection.json').read_text())['build_id']==deploy.OLD_BUILD_ID


@pytest.mark.parametrize('fail_at',[1,2])
def test_any_live_guard_failure_preserves_installed_v037_and_selection(running_previous,monkeypatch,fail_at):
  root,state_dir,old,new=running_previous
  calls=[]
  def guard(*a,**kw):
    calls.append(1)
    if len(calls)==fail_at:
      raise RuntimeError('CAN1.totalTxLostCnt: 1 -> 2')
  monkeypatch.setattr(deploy.live_check,'observe',guard)
  with pytest.raises(RuntimeError,match='totalTxLostCnt'):
    deploy.apply(root,state_dir,new)
  assert_previous(root,state_dir,old)
  assert json.loads((state_dir/'selection.json').read_text())=={'build_id':deploy.OLD_BUILD_ID,'enabled':True}


def test_smoke_failure_rolls_back_runtime_and_selection(running_previous,monkeypatch):
  root,state_dir,old,new=running_previous
  monkeypatch.setattr(deploy.live_check,'observe',lambda *a,**kw:None)
  def fail(root): raise RuntimeError('verification failed')
  monkeypatch.setattr(core,'run_smoke',fail)
  with pytest.raises(RuntimeError,match='verification failed'):
    deploy.apply(root,state_dir,new)
  assert_previous(root,state_dir,old)
  assert json.loads((state_dir/'selection.json').read_text())=={'build_id':deploy.OLD_BUILD_ID,'enabled':True}
