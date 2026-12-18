"""Use sunnypilot PID with an explicit integrator reset on cancellation."""
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID


class LatControlHG(LatControlPID):
  def reset(self):
    super().reset()
    if hasattr(self, "pid"):
      self.pid.reset()

  def update(self, active, CS, VM, params, steer_limited_by_safety,
             desired_curvature, calibrated_pose, curvature_limited):
    if not active:
      self.reset()
    return super().update(active, CS, VM, params, steer_limited_by_safety,
                          desired_curvature, calibrated_pose, curvature_limited)
