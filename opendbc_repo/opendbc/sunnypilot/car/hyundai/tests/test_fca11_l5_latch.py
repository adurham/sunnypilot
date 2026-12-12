"""
L5 (2026-12-12): the FCA11 braking-unavailable latch in the car layer.

A (unconditional): it is an ENGAGEMENT INTERLOCK (selfdrived, car_specific.py) and here
  * an ACTUATOR GATE: while fca11_unavailable is set the pedal command is exactly 0 on the very frame it rises, before
    selfdrived's interlock has dropped longitudinal (the panda's cut never refuses GAS_COMMAND: compiled-libsafety
    probe, 20/20 accepted while latched);
  * restore_session_latch(): a card restarted inside the onroad session gets the latch back (fork/fca11_latch_hook.py)
    as the SAME sources, so it clears exactly like the original - and the deployed surfacing is untouched: the
    proof-heal (an accepted actuating echo) still clears it, bit for bit as before.

Route d7 (000001d7, 2026-12-11): one STATE-3 pedal frame at 31:27.105 in Park latched the mirror for 54.3 min with nothing
to stop a RES press from engaging pedal long; route 1a0 did engage, 3.7 s with 187/187 brake frames refused.
"""
import unittest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai import fca11_long as fl
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS, _cam
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAR_UNDER_TEST = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
BASE_FINGERPRINT = {0x260: 8, 0x371: 8, 0x386: 8, 0x394: 8, 0x251: 8, 0x4F1: 4, 0x340: 8}
STD = {0x201: 6}


def _cc(accel=-2.0, engaged=True, long_active=True):
  cc = structs.CarControl()
  cc.enabled = engaged
  cc.longActive = long_active
  cc.actuators.accel = accel
  return cc


def _brake(fca11=True):
  cp_sp = structs.CarParamsSP()
  cp_sp.fca11Brake = fca11
  cp_sp.enableGasInterceptor = True
  return fl.Fca11LongBrake(structs.CarParams(), cp_sp)


def _act(dec=9):
  return bytes([0x00, dec] + [0] * 6)


class TestDeployedSurfacingKept(unittest.TestCase):
  """Flag-off is today's car layer: the latch is the OR of the two sources and the proof-heal clears it."""

  def test_pedal_latch_heals_on_an_accepted_actuating_echo(self):
    b = _brake()
    b.update(_cc(), _CS(state=3, cam=_cam()), 0)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL, b.fca11_cut_source)
    b.observe_echo([(128, _act())])
    b.update(_cc(), _CS(state=0, cam=_cam()), 1)
    self.assertFalse(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_NONE, b.fca11_cut_source)


class TestRestore(unittest.TestCase):
  def test_restore_raises_it_as_the_pedal_source(self):
    b = _brake()
    self.assertTrue(b.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL))
    self.assertTrue(b.fca11_unavailable, "visible before the first frame")
    self.assertTrue(b._pedal_cut)
    for f in range(100):
      b.update(_cc(), _CS(state=0, cam=_cam()), f)
      self.assertTrue(b.fca11_unavailable, f"frame {f}: a clean pedal does not clear it")
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL, b.fca11_cut_source)

  def test_a_restored_latch_clears_like_the_original(self):
    b = _brake()
    b.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL | fl.FCA11_CUT_SOURCE_REFUSED)
    b.update(_cc(), _CS(cam=_cam()), 0)
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL | fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)
    b.observe_echo([(128, _act())])            # proof the panda takes our actuating frames: both sources clear
    b.update(_cc(), _CS(cam=_cam()), 1)
    self.assertFalse(b.fca11_unavailable)

  def test_restore_keeps_the_stored_source_and_defaults_to_pedal(self):
    b = _brake()
    b.restore_session_latch(fl.FCA11_CUT_SOURCE_REFUSED)
    b.update(_cc(), _CS(cam=_cam()), 0)
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)
    b2 = _brake()
    b2.restore_session_latch(0)               # an unreadable source still latches (fail-closed), as the pedal cut
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL, b2.fca11_cut_source)

  def test_restore_is_inert_when_the_feature_is_off(self):
    b = _brake(fca11=False)
    self.assertFalse(b.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL))
    b.update(_cc(), _CS(cam=_cam()), 0)
    self.assertFalse(b.fca11_unavailable)


def _get_ci_fca11(fca11="1"):
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **STD}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": fca11}])
  return CarInterface(CP, CP_SP)


class _GasCS:
  """The CarState double create_gas_command reads (the pedal state is what latches the mirror)."""
  def __init__(self, v_ego=15., state=0):
    self.out = structs.CarState()
    self.out.vEgo = v_ego
    self.out.vCruise = 255.
    self.out.gearShifter = structs.CarState.GearShifter.drive
    self.interceptor_state = state
    self.interceptor_fault_seen = state not in (0, 4, 5)
    self.interceptor_fault_run = 1 if state not in (0, 4, 5) else 0
    self.fca11_cam_frame = _cam()
    self.fca11_now_nanos = 0
    self.fca11_lead_closing = False
    self.pedal_long_engaged = True
    self.pedal_fault_monitor = gi.PedalFaultMonitor()


def _gcc(accel):
  cc = structs.CarControl()
  cc.enabled = cc.latActive = cc.longActive = True
  cc.actuators.accel = accel
  return cc.as_reader()


def _pedal_frames(sends):
  # GAS_COMMAND on the standard (0x200) or remapped (0x700, the car's) address
  return [s for s in sends if s[0] in (0x200, 0x700)]


class TestActuatorGate(unittest.TestCase):
  def _engaged_throttle(self, ci, cs, frames=range(0, 160, 2)):
    for f in frames:
      ci.CC.create_gas_command(_gcc(1.5), cs, f, 0)
    return ci.CC.gas

  def test_control_engaged_positive_ask_throttles(self):
    ci = _get_ci_fca11()
    self.assertGreater(self._engaged_throttle(ci, _GasCS()), 0.)
    self.assertFalse(ci.CC.fca11_brake.fca11_unavailable)

  def test_the_latch_frame_itself_commands_zero_and_it_stays_zero(self):
    ci = _get_ci_fca11()
    cs = _GasCS()
    self.assertGreater(self._engaged_throttle(ci, cs), 0., "control: the pedal was commanding before the fault")
    cs_fault = _GasCS(state=3)                # ONE STATE-3 pedal frame (route d7's SCE)
    sends = ci.CC.create_gas_command(_gcc(1.5), cs_fault, 160, 0)
    self.assertTrue(ci.CC.fca11_brake.fca11_unavailable)
    self.assertEqual(0., ci.CC.gas, "the latch frame itself carries no throttle")
    self.assertEqual(1, len(_pedal_frames(sends)), "the pedal stream keeps flowing (a zero frame)")
    for f in range(162, 400, 2):              # the pedal is healthy again; the planner keeps asking for throttle
      sends = ci.CC.create_gas_command(_gcc(1.5), cs, f, 0)
      self.assertEqual(0., ci.CC.gas, f"frame {f}: no throttle while braking is unavailable")
      self.assertEqual(1, len(_pedal_frames(sends)))

  def test_a_restored_latch_gates_from_the_first_frame(self):
    ci = _get_ci_fca11()
    self.assertTrue(ci.CC.fca11_brake.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL))
    cs = _GasCS()
    for f in range(0, 200, 2):
      ci.CC.create_gas_command(_gcc(1.5), cs, f, 0)
      self.assertEqual(0., ci.CC.gas)

  def test_feature_off_is_untouched(self):
    ci = _get_ci_fca11("0")
    cs = _GasCS(state=3)                      # a fault frame with FCA11 braking off: no latch, the pedal law as before
    self.assertGreater(self._engaged_throttle(ci, cs), 0.)
    self.assertFalse(ci.CC.fca11_brake.fca11_unavailable)


if __name__ == "__main__":
  unittest.main()
