"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.fork.lateral_own_pid import lateral_own_pid_enabled
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.nnlc import NeuralNetworkLateralControl
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext_override import LatControlTorqueExtOverride


class LatControlTorqueExt(NeuralNetworkLateralControl, LatControlTorqueExtOverride):
  def __init__(self, lac_torque, CP, CP_SP, CI):
    NeuralNetworkLateralControl.__init__(self, lac_torque, CP, CP_SP, CI)
    LatControlTorqueExtOverride.__init__(self, CP)
    # fork (FORK.md row 209): upstream's own PID for this extension (#2125) is opt-in; by default it shares the main controller's
    self._own_pid = lateral_own_pid_enabled()
    cloudlog.info(f"fork: torque extension PID {'OWN (/data/lateral_own_pid_on)' if self._own_pid else 'shared with the main controller (default)'}")

  def log_own_pid(self, pid_log):
    """Own PID ON only: torqueState.p/i/d/f become the terms that steer. The main controller's, logged just before, do not steer then."""
    if self._own_pid and (self._jerk_aware_enabled or self._nnlc_enabled):
      pid_log.p = float(self._pid.p)
      pid_log.i = float(self._pid.i)
      pid_log.d = float(self._pid.d)
      pid_log.f = float(self._pid.f)

  def update(self, CS, VM, pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
             desired_lateral_accel, actual_lateral_accel, lateral_accel_deadzone, gravity_adjusted_lateral_accel,
             desired_curvature, actual_curvature, steer_limited_by_safety, output_torque):
    self._ff = ff
    if not self._own_pid:
      self._pid = pid
    self._pid_log = pid_log
    self._setpoint = setpoint
    self._measurement = measurement
    self._roll_compensation = roll_compensation
    self._lateral_accel_deadzone = lateral_accel_deadzone
    self._desired_lateral_accel = desired_lateral_accel
    self._actual_lateral_accel = actual_lateral_accel
    self._desired_curvature = desired_curvature
    self._actual_curvature = actual_curvature
    self._gravity_adjusted_lateral_accel = gravity_adjusted_lateral_accel
    self._steer_limited_by_safety = steer_limited_by_safety
    self._output_torque = output_torque

    self.update_calculations(CS, VM, desired_lateral_accel)
    self.update_jerk_aware_torque_control(CS, roll_compensation, gravity_adjusted_lateral_accel)
    self.update_neural_network_feedforward(CS, params, calibrated_pose)

    return self._pid_log, self._output_torque
