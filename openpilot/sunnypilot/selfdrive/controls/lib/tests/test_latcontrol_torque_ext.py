"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import numpy as np

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.common.mock.generators import generate_deviceMotion
from openpilot.sunnypilot.fork import lateral_own_pid
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.test import OpenpilotTestCase


def _make_controller(enhanced=False, nnlc=False):
  params = Params()
  params.put_bool("EnforceTorqueControl", True, block=True)
  params.put_bool("LateralJerkTorqueController", enhanced, block=True)
  params.put_bool("NeuralNetworkLateralControl", nnlc, block=True)

  car_name = HONDA.HONDA_CIVIC
  CarInterface = interfaces[car_name]
  CP = CarInterface.get_non_essential_params(car_name)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
  CI = CarInterface(CP, CP_SP)
  sunnypilot_interfaces.setup_interfaces(CI, params)
  CP_SP = convert_to_capnp(CP_SP)
  VM = VehicleModel(CP)
  controller = LatControlTorque(CP.as_reader(), CP_SP.as_reader(), CI, DT_CTRL)
  return controller, VM, CP


def _make_model_v2():
  model = messaging.new_message('modelV2')
  position = log.XYZTData.new_message()
  position.x = [float(x) for x in 30.0 * np.array(ModelConstants.T_IDXS)]
  model.modelV2.position = position
  orientation = log.XYZTData.new_message()
  orientation.x = [0.0 for _ in ModelConstants.T_IDXS]
  orientation.y = [0.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.orientation = orientation
  velocity = log.XYZTData.new_message()
  velocity.x = [30.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.velocity = velocity
  acceleration = log.XYZTData.new_message()
  acceleration.x = [0.0 for _ in ModelConstants.T_IDXS]
  acceleration.y = [0.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.acceleration = acceleration
  return model


def _run_update(controller, VM, v_ego=30, desired_curvature=0.5):
  CS = car.CarState.new_message()
  CS.vEgo = v_ego
  CS.steeringPressed = False
  lp = generate_deviceMotion()
  pose = Pose.from_device_motion(lp.deviceMotion)
  params = log.VehicleParameters.new_message()
  model_v2 = _make_model_v2().modelV2
  controller.extension.update_model_v2(model_v2)
  controller.extension.update_lateral_lag(0.2)
  return controller.update(True, CS, VM, params, False, desired_curvature, pose, False, 0.2)


def _own_pid_switch_on(mocker):
  """fork (FORK.md row 209): upstream's own PID is behind a file switch; point the switch at a file that exists."""
  mocker.patch.object(lateral_own_pid, "SWITCH_FILE", __file__)


class TestLatControlTorqueExt(OpenpilotTestCase):
  def test_init_enhanced_only(self):
    controller, _, _ = _make_controller(enhanced=True, nnlc=False)
    assert controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled  # NNLC disabled

  def test_init_nnlc_only(self):
    controller, _, _ = _make_controller(enhanced=False, nnlc=True)
    assert not controller.extension._jerk_aware_enabled
    assert controller.extension.enabled

  def test_init_neither(self):
    controller, _, _ = _make_controller(enhanced=False, nnlc=False)
    assert not controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled

  def test_init_both_no_crash(self):
    controller, _, _ = _make_controller(enhanced=True, nnlc=True)
    assert not controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled

  def test_update_enhanced_only(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=False)
    _, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_update_neither(self):
    controller, VM, _ = _make_controller(enhanced=False, nnlc=False)
    _, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_update_both_no_crash(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=True)
    _, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_low_speed_gain_bounded(self, mocker):
    _own_pid_switch_on(mocker)
    for kwargs in ({"nnlc": True}, {"enhanced": True}):
      controller, VM, _ = _make_controller(**kwargs)
      one_degree = -VM.calc_curvature(math.radians(1.0), 2.0, 0.0)
      output_torque, _, _ = _run_update(controller, VM, v_ego=2.0, desired_curvature=one_degree)
      assert controller.extension._nnlc_enabled or controller.extension._jerk_aware_enabled
      assert controller.extension._pid is not controller.pid
      assert abs(output_torque) < 0.3, kwargs

  def test_default_shares_the_main_pid(self):
    for kwargs in ({"nnlc": True}, {"enhanced": True}):
      controller, VM, _ = _make_controller(**kwargs)
      one_degree = -VM.calc_curvature(math.radians(1.0), 2.0, 0.0)
      _, _, pid_log = _run_update(controller, VM, v_ego=2.0, desired_curvature=one_degree)
      assert controller.extension._nnlc_enabled or controller.extension._jerk_aware_enabled
      assert controller.extension._pid is controller.pid
      assert controller.extension._pid.k_p == 65, kwargs  # the main controller's gain at 2 m/s; upstream's own PID has 1.0
      assert pid_log.p == np.float32(controller.pid.p) and pid_log.f == np.float32(controller.pid.f), kwargs

  def test_own_pid_is_the_one_logged(self, mocker):
    _own_pid_switch_on(mocker)
    for kwargs in ({"nnlc": True}, {"enhanced": True}, {}):
      controller, VM, _ = _make_controller(**kwargs)
      for _ in range(30):  # longer than the 0.2 s request delay, so there is an error; small enough not to clip the integrators
        _, _, pid_log = _run_update(controller, VM, v_ego=10.0, desired_curvature=0.001)
      own, main = controller.extension._pid, controller.pid
      steers = own if kwargs else main  # with neither extension active the main controller steers
      assert own is not main
      assert own.p != main.p and own.i != main.i and own.f != main.f, kwargs
      assert [pid_log.p, pid_log.i, pid_log.d, pid_log.f] == [np.float32(x) for x in (steers.p, steers.i, steers.d, steers.f)], kwargs

  def test_own_pid_switch(self, mocker):
    assert lateral_own_pid.SWITCH_FILE == "/data/lateral_own_pid_on"
    assert not lateral_own_pid.lateral_own_pid_enabled(__file__ + ".missing")
    assert lateral_own_pid.lateral_own_pid_enabled(__file__)
    controller, VM, _ = _make_controller(enhanced=True)
    _own_pid_switch_on(mocker)  # read once, when the controller is built: no change while it runs
    _run_update(controller, VM)
    assert controller.extension._pid is controller.pid
