#!/usr/bin/env python3
"""Exact v0.3.10 to v0.3.11 permanent dual-speed-floor, camera-independent beta, parked and inactive.

--apply preserves the existing experimental EMS11 profile for the next boot.
No live CAN commands or safety-mode changes are sent by this installer.
"""
import argparse
import fcntl
import json
from pathlib import Path
import sys

import installer_core as core
import install
import live_check
import upgrade

BUILD_ID = 'HG-LATERAL-BETA-0.3.11'
OLD_BUILD_ID = 'HG-LATERAL-BETA-0.3.10'


def apply(root, state_dir, new):
  upgrade.preflight(root, state_dir, new)
  # The currently loaded image must match the installed OLD application.
  install.require_loaded_firmware(root, new)
  path = state_dir / 'selection.json'
  old_selection = path.read_bytes()
  if json.loads(old_selection) != {'build_id': OLD_BUILD_ID, 'enabled': True}:
    raise RuntimeError('Start the installed v0.3.10 beta first; park in P with brake held')
  live_check.observe(root, seconds=8, expected_param=4480, firmware_revision=10)
  # Stage a fail-closed selection before touching installed runtime files.
  core.save_json(path, {'build_id': BUILD_ID, 'enabled': False})
  try:
    with core.hold_updates(root, state_dir):
      upgrade.apply(root, state_dir, new,
                    lambda: live_check.observe(root, seconds=3, expected_param=4480, firmware_revision=10))
    state = json.loads((state_dir / 'state.json').read_text())
    snapshot = Path(state['upgrade_snapshot'])
    core.atomic_write(snapshot / 'prior_selection.json', old_selection)
    core.save_json(path, {'build_id': BUILD_ID, 'enabled': True})
  except BaseException:
    # If rollback completed or nothing changed, preserve the prior selection.
    state = json.loads((state_dir / 'state.json').read_text())
    if state.get('package_version') == '0.3.10' and state.get('status') == 'installed':
      core.atomic_write(path, old_selection)
    raise
  print('HG_CAMERA_FREE_BETA_INSTALLED: v0.3.11; reboot once while parked.')
  print('EMS11 0x316 and CLU1 0x4F0: permanent MDPS2-only speed floor 60 km/h.')
  print('CAN1 is unused after reboot. Power the car OFF before disconnecting the stock camera.')


def recover(root, state_dir, data, completed=False):
  # Recovery is a file rollback, not an attempt to continue steering with faults.
  # Require raw, fresh P/brake/zero and inactive controls; no fault-clear or TX.
  install.require_parked(root)
  sys.path[:0] = [str(root), str(root.parent)]
  import cereal.messaging as messaging
  sm = messaging.SubMaster(['pandaStates', 'selfdriveState'])
  for _ in range(25):
    sm.update(200)
    if all(sm.seen[s] and sm.alive[s] and sm.valid[s] for s in sm.services):
      break
  if (not all(sm.seen[s] and sm.alive[s] and sm.valid[s] for s in sm.services) or
      len(sm['pandaStates']) != 1 or sm['pandaStates'][0].controlsAllowed or sm['selfdriveState'].enabled):
    raise RuntimeError('Rollback requires fresh inactive controls and Panda state')
  state = json.loads((state_dir / 'state.json').read_text())
  if completed:
    core.require_installed(root, state_dir)
    state['status'] = 'upgrading'
  elif state.get('status') != 'upgrading':
    raise RuntimeError('No interrupted upgrade to recover')
  # Build identity prevents the old host from accidentally selecting the zero profile.
  core.save_json(state_dir / 'selection.json', {'build_id': BUILD_ID, 'enabled': False})
  with core.hold_updates(root, state_dir):
    core.save_json(state_dir / 'state.json', state)
    upgrade.recover(root, state_dir, data)
  core.save_json(state_dir / 'selection.json', {'build_id': OLD_BUILD_ID, 'enabled': True})
  print('RESTORED: exact v0.3.10 including temporary CLU1 test support; reconnect the stock camera powered OFF, then reboot parked.')


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('--root', type=Path, default=Path('/data/openpilot'))
  group = p.add_mutually_exclusive_group(required=True)
  for name in ('apply','rollback','recover','status','check-buses'):
    group.add_argument('--'+name, action='store_true')
  p.add_argument('--seconds', type=int, default=8, choices=range(3,61))
  args = p.parse_args()
  root = args.root.resolve()
  state_dir = root.parent / 'azera-hg-beta-state'
  data = core.manifest()
  if args.status:
    print((state_dir/'state.json').read_text())
    print((state_dir/'selection.json').read_text())
    return
  if args.check_buses:
    # Works before installation too; no changes to code/parameters/CAN.
    params = core.device_params(root)
    sys.path[:0] = [str(root), str(root.parent)]
    from cereal import car
    raw = params.get('CarParams')
    if not raw:
      raise RuntimeError('No CarParams')
    with car.CarParams.from_bytes(raw) as cp:
      param = int(cp.safetyConfigs[0].safetyParam) if len(cp.safetyConfigs) == 1 else -1
    if param not in (4480,20864):
      raise RuntimeError('Start an HG beta session first')
    state=json.loads((state_dir/'state.json').read_text())
    revision={'0.3.10':10,'0.3.11':11}.get(state.get('package_version'))
    if revision is None:
      raise RuntimeError('Expected installed v0.3.10 or v0.3.11 for this reader')
    install.require_loaded_firmware(root,data)
    live_check.observe(root,args.seconds,param,firmware_revision=revision)
    return
  with (state_dir/'install.lock').open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if args.apply:
      apply(root, state_dir, data)
    else:
      recover(root, state_dir, data, args.rollback)


if __name__ == '__main__':
  try:
    main()
  except (RuntimeError,OSError,ValueError) as error:
    print('ERROR:',error,file=sys.stderr)
    raise SystemExit(1)
