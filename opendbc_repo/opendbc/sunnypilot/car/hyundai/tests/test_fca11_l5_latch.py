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
from unittest import mock

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai import fca11_long as fl
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS, _cam
from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _sensor_frame_state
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


def _brake_guard(guard):
  cp_sp = structs.CarParamsSP()
  cp_sp.fca11Brake = True
  cp_sp.enableGasInterceptor = True
  cp_sp.fca11PedalGuard = guard
  return fl.Fca11LongBrake(structs.CarParams(), cp_sp)


def _wall(b, start=0):
  """Brake until the law is actuating, then FCA11_REFUSED_STREAK_CUT refused actuating echoes, then one update."""
  f = start
  for f in range(start, start + 30):
    b.update(_cc(), _CS(cam=_cam()), f)
  assert b._actuating, "control: refusals only count while braking"
  for _ in range(fl.FCA11_REFUSED_STREAK_CUT):
    b.observe_echo([(192, _act())])
  b.update(_cc(), _CS(cam=_cam()), f + 1)
  return f + 2


class TestReasonCode(unittest.TestCase):
  """L5 C: WHICH branch raised the latch and the frame data behind it, at the edges; log-only."""

  def test_pedal_state_fault_names_the_state_and_the_frames(self):
    b = _brake()
    cs = _CS(state=5, cam=_cam(), fault_seen=True)   # the window's last frame is clean; a STATE-6 frame sat inside it
    cs.interceptor_fault_state, cs.interceptor_fault_frames = 6, 2
    b.update(_cc(), cs, 0)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_LATCH_REASON_PEDAL, b.fca11_latch_reason)
    self.assertEqual((6 << 8) | 2, b.fca11_latch_detail)

  def test_route_d7_single_state3_frame(self):
    b = _brake()
    b.update(_cc(long_active=False, engaged=False), _CS(v_ego=0., state=3, cam=_cam(),
                                                         gear=structs.CarState.GearShifter.park), 0)
    self.assertEqual((fl.FCA11_LATCH_REASON_PEDAL, (3 << 8) | 1), (b.fca11_latch_reason, b.fca11_latch_detail))

  def test_guarded_pedal_fault_names_the_trailing_run(self):
    b = _brake_guard(fl.HYUNDAI_FCA11_PEDAL_GUARD_FRAMES)
    b.update(_cc(), _CS(state=3, cam=_cam(), fault_seen=True, fault_run=4), 0)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual((fl.FCA11_LATCH_REASON_PEDAL_GUARDED, (3 << 8) | 4), (b.fca11_latch_reason, b.fca11_latch_detail))

  def test_refusal_wall_names_the_streak(self):
    b = _brake()
    _wall(b)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual((fl.FCA11_LATCH_REASON_REFUSED, fl.FCA11_REFUSED_STREAK_CUT), (b.fca11_latch_reason, b.fca11_latch_detail))

  def test_the_heal_marks_the_clear_and_keeps_the_raise(self):
    b = _brake()
    b.update(_cc(), _CS(state=3, cam=_cam()), 0)
    for f in range(1, 4):
      b.update(_cc(), _CS(cam=_cam()), f)
      self.assertEqual(fl.FCA11_LATCH_REASON_PEDAL, b.fca11_latch_reason, "kept between the edges")
    b.observe_echo([(128, _act())])
    b.update(_cc(), _CS(cam=_cam()), 5)
    self.assertFalse(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_LATCH_REASON_PEDAL | fl.FCA11_LATCH_REASON_HEALED, b.fca11_latch_reason)
    self.assertEqual((3 << 8) | 1, b.fca11_latch_detail)

  def test_a_wall_given_back_to_the_camera_says_so(self):
    b = _brake()
    f = _wall(b)
    b._divergence_event()                     # the 0053 attribution gave the refusals to the panda's cam_brake
    b.update(_cc(), _CS(cam=_cam()), f)
    self.assertFalse(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_LATCH_REASON_REFUSED | fl.FCA11_LATCH_REASON_CAMERA, b.fca11_latch_reason)

  def test_a_new_latch_after_a_clear_overwrites_it(self):
    b = _brake()
    b.update(_cc(), _CS(state=3, cam=_cam()), 0)
    b.observe_echo([(128, _act())])
    b.update(_cc(), _CS(cam=_cam()), 1)
    b.update(_cc(), _CS(state=1, cam=_cam()), 2)
    self.assertEqual((fl.FCA11_LATCH_REASON_PEDAL, (1 << 8) | 1), (b.fca11_latch_reason, b.fca11_latch_detail))

  def test_restore_says_restored_and_raises_no_second_edge(self):
    b = _brake()
    b.restore_session_latch(fl.FCA11_CUT_SOURCE_REFUSED)
    b.update(_cc(), _CS(state=3, cam=_cam()), 0)
    self.assertEqual((fl.FCA11_LATCH_REASON_RESTORED, fl.FCA11_CUT_SOURCE_REFUSED),
                     (b.fca11_latch_reason, b.fca11_latch_detail))

  def test_feature_off_never_sets_a_reason(self):
    b = _brake(fca11=False)
    b.update(_cc(), _CS(state=3, cam=_cam()), 0)
    self.assertEqual((0, 0), (b.fca11_latch_reason, b.fca11_latch_detail))

  def test_it_is_log_only(self):
    """The same frames with the reason writer stubbed out: identical fca11_unavailable and cutSource on every frame."""
    def run(stub):
      b = _brake()
      if stub:
        b._latch_edges = lambda *a: None
      seq = []
      for f in range(60):
        state = 3 if f in (5, 40) else 0
        b.update(_cc(), _CS(state=state, cam=_cam()), f)
        if f == 20:
          b.observe_echo([(128, _act())])
        seq.append((b.fca11_unavailable, b.fca11_cut_source))
      return seq
    self.assertEqual(run(False), run(True))


PARK = structs.CarState.GearShifter.park
DRIVE = structs.CarState.GearShifter.drive


def _park_cs(state=0, v_ego=0., gear=PARK, fault_seen=False, gas=False, can_valid=True):
  cs = _CS(v_ego=v_ego, gear=gear, state=state, cam=_cam(), standstill=v_ego == 0., fault_seen=fault_seen, gas=gas)
  cs.out.canValid = can_valid
  return cs


def _off():
  return _cc(accel=0., engaged=False, long_active=False)


def _latched_rearm(guard=fl.HYUNDAI_FCA11_PEDAL_GUARD_REARM):
  """A flag-on controller latched by one STATE-3 frame in Park at frame 0 (route d7)."""
  b = _brake_guard(guard)
  b.update(_off(), _park_cs(state=3), 0)
  assert b.fca11_unavailable and b._pedal_cut
  return b


def _run(b, frames, cs_fn=_park_cs, cc_fn=_off):
  first = None
  for f in frames:
    b.update(cc_fn(), cs_fn(), f)
    if first is None and b.rearm_request:
      first = f
  return first


class TestRearm(unittest.TestCase):
  """L5 B+E (flag HyundaiFca11PedalGuard bit 2, default OFF): re-qualify only after 5 s healthy, parked, disengaged, and
  clear ONLY on the panda's ACK of that request."""

  def test_flag_off_never_requests_and_stays_latched(self):
    b = _brake()
    b.update(_off(), _park_cs(state=3), 0)
    self.assertIsNone(_run(b, range(1, 2000)))
    self.assertTrue(b.fca11_unavailable)
    self.assertFalse(b.rearm_enabled)

  def test_the_request_goes_out_after_exactly_5s_healthy(self):
    b = _latched_rearm()
    self.assertEqual(fl.FCA11_REARM_HEALTHY_FRAMES, _run(b, range(1, 700)), "frames 1..500 healthy -> request at 500")
    self.assertTrue(b.fca11_unavailable, "a request alone clears nothing")

  def test_the_ack_clears_the_latch_and_says_requalified(self):
    b = _latched_rearm()
    _run(b, range(1, fl.FCA11_REARM_HEALTHY_FRAMES + 1))
    req = b.rearm_request
    self.assertNotEqual(0, req)
    b.observe_rearm_ack(req)
    b.update(_off(), _park_cs(), 600)
    self.assertFalse(b.fca11_unavailable)
    self.assertEqual(0, b.rearm_request, "withdrawn once served")
    self.assertEqual(fl.FCA11_LATCH_REASON_PEDAL | fl.FCA11_LATCH_REASON_REQUALIFIED, b.fca11_latch_reason)
    b.update(_off(), _park_cs(state=3), 601)
    self.assertTrue(b.fca11_unavailable, "a new fault frame latches again at once")

  def test_no_ack_keeps_it_latched_and_retries(self):
    b = _latched_rearm()
    reqs = []
    for f in range(1, 2000):
      b.update(_off(), _park_cs(), f)
      reqs.append(b.rearm_request)
      self.assertTrue(b.fca11_unavailable, f"frame {f}: no ACK, no clear (a pandad without the re-arm)")
    on = [i for i in range(1, len(reqs)) if reqs[i] and not reqs[i - 1]]
    self.assertGreaterEqual(len(on), 2, "it asks again after the timeout and another healthy window")

  def test_never_while_moving_or_out_of_park(self):
    for v, gear in ((0.3, DRIVE), (2.0, DRIVE), (0., DRIVE), (0., structs.CarState.GearShifter.reverse),
                    (0., structs.CarState.GearShifter.neutral), (0.5, PARK)):
      b = _latched_rearm()
      self.assertIsNone(_run(b, range(1, 1500), cs_fn=lambda v=v, gear=gear: _park_cs(v_ego=v, gear=gear)), (v, gear))
      self.assertTrue(b.fca11_unavailable)

  def test_never_while_anything_is_engaged(self):
    def cc_lat():
      cc = _off()
      cc.latActive = True
      return cc
    for cc_fn in (lambda: _cc(accel=0., engaged=True, long_active=False), lambda: _cc(accel=0.), cc_lat):
      b = _latched_rearm()
      self.assertIsNone(_run(b, range(1, 1500), cc_fn=cc_fn))
      self.assertTrue(b.fca11_unavailable)

  def test_gas_or_invalid_can_hold_it_off(self):
    for cs_fn in (lambda: _park_cs(gas=True), lambda: _park_cs(can_valid=False)):
      b = _latched_rearm()
      self.assertIsNone(_run(b, range(1, 1500), cs_fn=cs_fn))

  def test_any_fault_frame_skip_or_gap_restarts_the_window(self):
    def cs_at(bad, f):
      def fn():
        cs = _park_cs()
        if fn.f == f:
          if bad == "fault":
            cs.interceptor_fault_seen = True
          elif bad == "skip":
            cs.interceptor_counter_skip = True
        if bad == "gap" and f - fl.FCA11_REARM_PEDAL_GAP_FRAMES <= fn.f <= f:
          cs.interceptor_frames = 0
        fn.f += 1
        return cs
      fn.f = 1
      return fn
    for bad in ("fault", "skip", "gap"):
      b = _latched_rearm()
      first = _run(b, range(1, 1200), cs_fn=cs_at(bad, 400))
      self.assertEqual(400 + fl.FCA11_REARM_HEALTHY_FRAMES, first, bad)

  def test_a_short_pedal_gap_is_tolerated(self):
    def fn():
      cs = _park_cs()
      if 100 <= fn.f < 100 + fl.FCA11_REARM_PEDAL_GAP_FRAMES:
        cs.interceptor_frames = 0
      fn.f += 1
      return cs
    fn.f = 1
    b = _latched_rearm()
    self.assertEqual(fl.FCA11_REARM_HEALTHY_FRAMES, _run(b, range(1, 700), cs_fn=fn))

  def test_motion_after_the_request_withdraws_it_and_a_late_ack_is_ignored(self):
    b = _latched_rearm()
    _run(b, range(1, fl.FCA11_REARM_HEALTHY_FRAMES + 1))
    req = b.rearm_request
    b.update(_off(), _park_cs(gear=DRIVE), 501)
    self.assertEqual(0, b.rearm_request)
    b.observe_rearm_ack(req)
    for f in range(502, 600):
      b.update(_off(), _park_cs(gear=DRIVE), f)
      self.assertTrue(b.fca11_unavailable)

  def test_a_fault_on_the_ack_frame_wins(self):
    b = _latched_rearm()
    _run(b, range(1, fl.FCA11_REARM_HEALTHY_FRAMES + 1))
    b.observe_rearm_ack(b.rearm_request)
    b.update(_off(), _park_cs(state=3), 501)
    self.assertTrue(b.fca11_unavailable, "the panda may have re-latched on that frame: the car layer stays latched")

  def test_a_stale_ack_never_counts(self):
    b = _latched_rearm()
    stale = 4242
    b.observe_rearm_ack(stale)
    with mock.patch.object(fl.time, "monotonic", return_value=stale / 1000.):   # the next request would be the stale
      _run(b, range(1, fl.FCA11_REARM_HEALTHY_FRAMES + 1))                      # value: it is bumped past it
    self.assertNotEqual(stale, b.rearm_request)
    b.update(_off(), _park_cs(), 501)
    self.assertTrue(b.fca11_unavailable, "an ACK that already held this value proves nothing")

  def test_e_foreign_src128_frame_never_heals_with_the_flag(self):
    foreign = bytes([0x19, 0x04, 0x18, 0x00, 0xe0, 0x7f, 0xfe, 0x61])   # a camera braking-class frame (DecCmd 4)
    for flag, healed in ((False, True), (True, False)):
      b = _brake_guard(fl.HYUNDAI_FCA11_PEDAL_GUARD_REARM if flag else 0)
      b.update(_cc(), _CS(state=3, cam=_cam()), 0)
      b.observe_echo([(128, foreign)])
      b.update(_cc(), _CS(cam=_cam()), 1)
      self.assertEqual(not healed, b.fca11_unavailable, f"flag={flag}: deployed heals on any src-128 actuating frame")

  def test_e_our_own_echo_still_heals_with_the_flag(self):
    b = _brake_guard(fl.HYUNDAI_FCA11_PEDAL_GUARD_REARM)
    sent = []
    for f in range(40):
      sends = b.update(_cc(), _CS(state=3 if f == 30 else 0, cam=_cam()), f)
      sent += [bytes(s.dat) for s in sends if s.address == fl.FCA11_ADDR and s.dat[1] != 0]
    self.assertTrue(b.fca11_unavailable)
    self.assertTrue(sent, "control: the law sent actuating frames")
    tampered = bytes([sent[-1][0] ^ 0x01]) + sent[-1][1:]
    b.observe_echo([(128, tampered)])
    b.update(_cc(), _CS(cam=_cam()), 40)
    self.assertTrue(b.fca11_unavailable, "one flipped bit is not our frame")
    b.observe_echo([(128, sent[-1])])
    b.update(_cc(), _CS(cam=_cam()), 41)
    self.assertFalse(b.fca11_unavailable, "our own accepted actuating frame is still the proof")

  def test_interfaces_carry_bit2_with_no_panda_bit(self):
    on = _get_ci_fca11(guard="5")
    off = _get_ci_fca11(guard="1")
    self.assertTrue(on.CC.fca11_brake.rearm_enabled)
    self.assertFalse(off.CC.fca11_brake.rearm_enabled)
    self.assertEqual(off.CP_SP.safetyParam, on.CP_SP.safetyParam, "the panda's safety param is identical")
    self.assertEqual(off.CC.fca11_brake.pedal_guard, on.CC.fca11_brake.pedal_guard, "the guards are unchanged")


def _get_ci_fca11(fca11="1", guard=None):
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **STD}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params = [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": fca11}]
  if guard is not None:
    params.append({"HyundaiFca11PedalGuard": guard})
  setup_interfaces(CarInterface, CP, CP_SP, params)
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


def _ci_remapped(fca11="1", extra=None):
  """The car's own pedal dialect (GAS_SENSOR_R 0x701) through the REAL CarInterface.update -> CarState -> CarStateExt."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, 0x701: 6}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": fca11}] + (extra or []))
  return CarInterface(CP, CP_SP)


def _pedal_window(CI, t, states, counter0):
  """One CAN window carrying len(states) 0x701 frames with consecutive counters from counter0."""
  frames = [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, counter0 + i, s), 0) for i, s in enumerate(states)]
  return CI.update([(t, frames)])


class TestReasonPlumbing(unittest.TestCase):
  """L5 C: the reason's inputs and outputs on the real paths (CarStateExt window code, its publish gate, the relay from
  the controller to CS) and the probation branch."""

  def test_carstate_ext_names_the_first_fault_state_and_counts_the_fault_frames(self):
    CI = _ci_remapped()
    t, c = 0, 0
    for _ in range(4):
      t += int(0.01e9)
      _pedal_window(CI, t, [0], c)
      c += 1
    self.assertEqual((0, 0), (CI.CS.interceptor_fault_state, CI.CS.interceptor_fault_frames))
    t += int(0.01e9)
    _pedal_window(CI, t, [5, 3, 6, 5], c)    # two fault frames inside an otherwise clean window, the first a STATE 3
    c += 4
    self.assertEqual((3, 2), (CI.CS.interceptor_fault_state, CI.CS.interceptor_fault_frames))
    t += int(0.01e9)
    _pedal_window(CI, t, [0], c)
    self.assertEqual((0, 0), (CI.CS.interceptor_fault_state, CI.CS.interceptor_fault_frames), "per window, not sticky")

  def test_the_reason_is_published_only_when_armed(self):
    for fca11, want in (("1", (3, 0x0301)), ("0", (0, 0))):
      CI = _ci_remapped(fca11)
      CI.CS.fca11_latch_reason, CI.CS.fca11_latch_detail = 3, 0x0301   # as the controller leaves them on CS
      ret_sp = _pedal_window(CI, int(0.01e9), [0], 0)[1]
      self.assertEqual(want, (ret_sp.fca11LatchReason, ret_sp.fca11LatchDetail), fca11)

  def test_the_controller_relays_the_reason_to_carstate(self):
    ci = _get_ci_fca11()
    cs = _GasCS(state=3)
    ci.CC.create_gas_command(_gcc(-1.0), cs, 0, 0)
    b = ci.CC.fca11_brake
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_LATCH_REASON_PEDAL, cs.fca11_latch_reason)
    self.assertEqual((b.fca11_latch_reason, b.fca11_latch_detail), (cs.fca11_latch_reason, cs.fca11_latch_detail))

  def test_a_probation_trip_says_probation(self):
    b = _brake()
    for f in range(30):
      b.update(_cc(), _CS(cam=_cam()), f)
    self.assertTrue(b._actuating, "control: the law is braking")
    b._start_probation()
    b.observe_echo([(192, _act())] * fl.FCA11_PROBATION_REFUSED_CUT)
    b.update(_cc(), _CS(cam=_cam()), 30)
    self.assertTrue(b._probation_cut and b.fca11_unavailable)
    self.assertEqual((fl.FCA11_LATCH_REASON_PROBATION, fl.FCA11_PROBATION_REFUSED_CUT),
                     (b.fca11_latch_reason, b.fca11_latch_detail))


def _real_camera_frame(**kw):
  from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _real_camera_frame as frame
  return frame(**kw)


def _healthy_cs(**over):
  """A parked, stopped, healthy frame for the re-arm window; `over` breaks exactly one condition."""
  cs = _CS(v_ego=0., gear=PARK, cam=_cam(), standstill=True)
  cs.out.canValid = True
  for k, v in over.items():
    if k == "wheel_fl":
      cs.out.wheelSpeeds.fl = v
    elif k in ("standstill", "vEgo"):
      setattr(cs.out, k, v)
    else:
      setattr(cs, k, v)
  return cs


class TestRearmCoverage(unittest.TestCase):
  """L5 B+E: every condition of the window on its own, the pins, and the paths the controller does not run itself."""

  def test_the_window_is_5s(self):
    self.assertEqual(500, fl.FCA11_REARM_HEALTHY_FRAMES, "N = 5 s at 100 Hz")
    b = _latched_rearm()
    self.assertIsNone(_run(b, range(1, 500), cs_fn=_healthy_cs))
    b.update(_off(), _healthy_cs(), 500)
    self.assertNotEqual(0, b.rearm_request)

  def test_each_condition_alone_holds_it_off(self):
    def cc_long():
      cc = _off()
      cc.longActive = True
      return cc
    cases = {"standstill": (lambda: _healthy_cs(standstill=False), _off),
             "moving": (lambda: _healthy_cs(vEgo=0.35), _off),
             "a wheel turning": (lambda: _healthy_cs(wheel_fl=0.2), _off),
             "longActive alone": (_healthy_cs, cc_long)}
    for name, (cs_fn, cc_fn) in cases.items():
      b = _latched_rearm()
      self.assertIsNone(_run(b, range(1, 800), cs_fn=cs_fn, cc_fn=cc_fn), name)

  def test_park_speed_noise_is_not_motion(self):
    """Route d7: vEgo read 0.01-0.18 m/s in Park for 1.6 s after the car stopped."""
    b = _latched_rearm()
    self.assertEqual(500, _run(b, range(1, 700), cs_fn=lambda: _healthy_cs(vEgo=0.18)))
    self.assertEqual(0.3, fl.FCA11_REARM_STOPPED_V_MS)

  def test_an_ack_falling_to_0_after_a_withdrawal_clears_nothing(self):
    b = _latched_rearm()
    b.observe_rearm_ack(777)                   # an earlier re-arm of this session
    _run(b, range(1, 501), cs_fn=_healthy_cs)
    self.assertNotEqual(0, b.rearm_request)
    b.update(_off(), _park_cs(gear=DRIVE), 502)   # withdrawn
    self.assertEqual(0, b.rearm_request)
    b.observe_rearm_ack(0)                     # pandad restarted: its ACK is 0 again
    for f in range(503, 520):
      b.update(_off(), _healthy_cs(), f)
      self.assertTrue(b.fca11_unavailable, f"frame {f}: no request out, no clear")

  def test_the_ack_clears_a_refusal_wall_too(self):
    b = _brake_guard(fl.HYUNDAI_FCA11_PEDAL_GUARD_REARM)
    _wall(b)
    self.assertTrue(b._refused_cut and b.fca11_unavailable)
    first = _run(b, range(100, 700), cs_fn=_healthy_cs)
    self.assertIsNotNone(first)
    b.observe_rearm_ack(b.rearm_request)
    b.update(_off(), _healthy_cs(), 701)
    self.assertFalse(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_LATCH_REASON_REFUSED | fl.FCA11_LATCH_REASON_REQUALIFIED, b.fca11_latch_reason)

  def test_a_new_request_waits_a_whole_new_window_after_a_timeout(self):
    b = _latched_rearm()
    reqs = [(f, b.rearm_request) for f in range(1, 1400) if b.update(_off(), _healthy_cs(), f) is not None]
    on = [f for i, (f, r) in enumerate(reqs) if r and (i == 0 or not reqs[i - 1][1])]
    off = [f for i, (f, r) in enumerate(reqs) if not r and i > 0 and reqs[i - 1][1]]
    self.assertEqual(500, on[0])
    self.assertEqual(on[0] + fl.FCA11_REARM_ACK_TIMEOUT_FRAMES + 1, off[0], "withdrawn just past the 3 s timeout")
    self.assertEqual(off[0] + fl.FCA11_REARM_HEALTHY_FRAMES, on[1], "the next one only after 5 s more")

  def test_e_matches_only_our_recent_frames(self):
    b = _brake_guard(fl.HYUNDAI_FCA11_PEDAL_GUARD_REARM)
    sent = []
    for f in range(40):                        # the camera's alive counter advances, so our mirrored frames differ
      cs = _CS(state=3 if f == 30 else 0, cam=(0, _real_camera_frame(alive=(f // 2) & 0xF)))
      sends = b.update(_cc(), cs, f)
      sent += [(f, bytes(s.dat)) for s in sends if s.address == fl.FCA11_ADDR and s.dat[1] != 0]
    old = [d for f, d in sent if f <= 39 - fl.FCA11_ECHO_MATCH_FRAMES - 1 and d not in {x for g, x in sent if g > 28}]
    self.assertTrue(old, "control: an actuating frame of ours older than the match window")
    b.observe_echo([(128, old[-1])])
    b.update(_cc(), _CS(cam=(0, _real_camera_frame(alive=4))), 40)
    self.assertTrue(b.fca11_unavailable, "our frame, but older than 100 ms: not the proof")
    recent = [d for f, d in sent if 40 - f <= fl.FCA11_ECHO_MATCH_FRAMES - 2][:1]
    self.assertTrue(recent and recent[0] != sent[-1][1], "control: a recent frame that is not the newest")
    b.observe_echo([(128, recent[0])])
    b.update(_cc(), _CS(cam=(0, _real_camera_frame(alive=5))), 41)
    self.assertFalse(b.fca11_unavailable, "any of our frames of the last 100 ms is the proof")

  def test_the_request_reaches_carstate_and_is_published_when_armed(self):
    ci = _get_ci_fca11(guard="5")
    b = ci.CC.fca11_brake
    b.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL)
    b.rearm_request = 4242
    cs = _GasCS(v_ego=0.)
    b.update = lambda *a, **k: []              # the law itself is not under test: only the relay after it
    ci.CC.create_gas_command(_gcc(0.), cs, 0, 0)
    self.assertEqual(4242, cs.fca11_rearm_request)
    for fca11, want in (("1", 4242), ("0", 0)):
      CI = _ci_remapped(fca11)
      CI.CS.fca11_rearm_request = 4242
      self.assertEqual(want, _pedal_window(CI, int(0.01e9), [0], 0)[1].fca11RearmRequest, fca11)

  def test_carstate_ext_counts_pedal_frames_and_catches_a_counter_skip(self):
    CI = _ci_remapped()
    t = int(0.01e9)
    _pedal_window(CI, t, [0, 0], 0)            # counters 0, 1
    self.assertEqual((2, False), (CI.CS.interceptor_frames, CI.CS.interceptor_counter_skip))
    t += int(0.01e9)
    _pedal_window(CI, t, [0], 2)               # 2: in sequence
    self.assertFalse(CI.CS.interceptor_counter_skip)
    t += int(0.01e9)
    _pedal_window(CI, t, [0], 4)               # 3 never arrived
    self.assertTrue(CI.CS.interceptor_counter_skip)
    t += int(0.01e9)
    _pedal_window(CI, t, [0], 5)
    self.assertFalse(CI.CS.interceptor_counter_skip, "per window")
    t += int(0.01e9)
    CI.update([(t, [])])                       # a window with no 0x701 frame
    self.assertEqual(0, CI.CS.interceptor_frames)


if __name__ == "__main__":
  unittest.main()
