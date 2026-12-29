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


def _upd(b, cc, cs, f, sent):
  """One controller frame; OUR actuating 0x38D payloads (what the panda echoes as src 128 when it accepts them) are
  appended to `sent` - the only echoes the L5 E proof-heal counts."""
  sends = b.update(cc, cs, f)
  sent += [bytes(s.dat) for s in sends if s.address == fl.FCA11_ADDR and len(s.dat) == 8 and s.dat[1] != 0]
  return sends

def _until_sent(b, start, sent, **cs):
  """Step a hard ask until one of OUR actuating frames is out (the law climbs from 0, so not on its first frame); returns the next frame."""
  for f in range(start, start + 60):
    _upd(b, _cc(), _CS(**{"cam": _cam(), **cs}), f, sent)
    if sent:
      return f + 1
  raise AssertionError("no actuating frame")


class TestDeployedSurfacingKept(unittest.TestCase):
  """The latch is the OR of the two sources and the proof-heal clears it - on an accepted echo of OUR OWN actuating
  frame (L5 E; a synthetic payload the law never sent proves nothing)."""

  def test_pedal_latch_heals_on_an_accepted_echo_of_our_frame(self):
    b = _brake()
    sent = []
    for f in range(10):                         # braking: our actuating frames go out (a fault frame itself vetoes its own)
      _upd(b, _cc(), _CS(cam=_cam()), f, sent)
    _upd(b, _cc(), _CS(state=3, cam=_cam()), 10, sent)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL, b.fca11_cut_source)
    self.assertTrue(sent, "control: the law put an actuating frame on the wire")
    b.observe_echo([(128, _act())])            # an actuating payload that is not ours: no heal
    _upd(b, _cc(), _CS(state=0, cam=_cam()), 11, sent)
    self.assertTrue(b.fca11_unavailable)
    b.observe_echo([(128, sent[-1])])
    b.update(_cc(), _CS(state=0, cam=_cam()), 12)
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
    """The pedal source clears on the proof exactly like the original; a restored WALL is sticky like the original
    (L5 X5: a surfaced wall takes no heal in-session)."""
    b = _brake()
    b.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL)
    sent = []
    f = _until_sent(b, 0, sent)
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL, b.fca11_cut_source)
    b.observe_echo([(128, sent[-1])])          # proof the panda takes OUR actuating frames
    b.update(_cc(), _CS(cam=_cam()), f)
    self.assertFalse(b.fca11_unavailable)
    b = _brake()
    b.restore_session_latch(fl.FCA11_CUT_SOURCE_PEDAL | fl.FCA11_CUT_SOURCE_REFUSED)
    sent = []
    f = _until_sent(b, 0, sent)
    b.observe_echo([(128, sent[-1])])
    b.update(_cc(), _CS(cam=_cam()), f)
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source, "the pedal part healed, the wall holds")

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


# the car's own logged CarParamsSP (route 000001d9, build 015fdab0c3, window header): the law path the car runs
CAR_1D9_CP_SP = {"fca11Brake": True, "enableGasInterceptor": True,
                 "fca11StandstillClamp": True, "fca11StrongHold": 1, "fca11PedalGuard": 1,
                 "gasRiseLag": True, "pedalDeliveryLaw": True, "pedalHoldFit": True}


def _brake_car():
  cp_sp = structs.CarParamsSP()
  for k, v in CAR_1D9_CP_SP.items():
    assert hasattr(cp_sp, k), k
    setattr(cp_sp, k, v)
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
    sent = []
    _upd(b, _cc(), _CS(state=3, cam=_cam()), 0, sent)
    for f in range(1, 41):
      _upd(b, _cc(), _CS(cam=_cam()), f, sent)
      self.assertEqual(fl.FCA11_LATCH_REASON_PEDAL, b.fca11_latch_reason, "kept between the edges")
    b.observe_echo([(128, sent[-1])])
    b.update(_cc(), _CS(cam=_cam()), 41)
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
    sent = []
    for f in range(10):
      _upd(b, _cc(), _CS(cam=_cam()), f, sent)
    _upd(b, _cc(), _CS(state=3, cam=_cam()), 10, sent)
    b.observe_echo([(128, sent[-1])])
    b.update(_cc(), _CS(cam=_cam()), 11)
    self.assertFalse(b.fca11_unavailable, "control: the heal happened")
    b.update(_cc(), _CS(state=1, cam=_cam()), 12)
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
      seq, sent = [], []
      for f in range(60):
        state = 3 if f in (5, 40) else 0
        _upd(b, _cc(), _CS(state=state, cam=_cam()), f, sent)
        if f == 20:
          b.observe_echo([(128, sent[-1])])
        seq.append((b.fca11_unavailable, b.fca11_cut_source))
      return seq
    seq = run(False)
    self.assertIn((False, fl.FCA11_CUT_SOURCE_NONE), seq[21:40], "control: the heal at frame 20 cleared it")
    self.assertEqual(seq, run(True))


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

  def _wall_via_carstate(self, ci, cs):
    """Brake through the REAL create_gas_command, then FCA11_REFUSED_STREAK_CUT refused actuating echoes on the real path
    (CS.fca11_echoes -> observe_echo), as the panda's TX hook returns them. Returns the next frame."""
    for f in range(0, 60, 2):
      ci.CC.create_gas_command(_gcc(-2.0), cs, f, 0)
    self.assertTrue(ci.CC.fca11_brake._actuating, "control: braking")
    f = 60
    for _ in range(fl.FCA11_REFUSED_STREAK_CUT):
      cs.fca11_echoes = [(192, _act())]
      ci.CC.create_gas_command(_gcc(-2.0), cs, f, 0)
      f += 2
    cs.fca11_echoes = None
    return f

  def test_a_live_refusal_wall_gates_the_pedal_and_surfaces_on_carstate(self):
    """A WALL latch (not the pedal source) must zero the pedal and reach CarState: the independent review's mutants R3
    (the gate keyed on the pedal source only; probe: 0.35 pedal vs 0.0) and R7 (CarState carrying the pedal cut only)
    survived. The planner keeps asking for throttle past the 100 ms brake/throttle window (gas_hold), as it would for
    the 1-2 frames before selfdrived drops long - or for as long as selfdrived is lagging (route 1c5: 348 ms)."""
    ci = _get_ci_fca11()
    cs = _GasCS()
    f = self._wall_via_carstate(ci, cs)
    b = ci.CC.fca11_brake
    self.assertTrue(b._refused_cut and not b._pedal_cut, "control: a refusal wall, not the pedal source")
    self.assertTrue(cs.fca11_unavailable, "the wall reaches CarState (-> CarStateSP.fca11Unavailable)")
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, cs.fca11_cut_source)
    for g in range(f, f + 120, 2):
      ci.CC.create_gas_command(_gcc(1.5), cs, g, 0)
      self.assertEqual(0., ci.CC.gas, f"frame {g}: no throttle on a refusal-wall latch")
    self.assertTrue(cs.fca11_unavailable)

  def test_the_pedal_is_zero_from_the_first_refused_frame(self):
    """L5 X5: from the FIRST refused FCA11 frame of a wall, through its surfacing, the pedal command is 0 - and it stays
    0 when the planner then asks for throttle (with no grace for the class, the wall drops long and is sticky)."""
    ci = _get_ci_fca11()
    cs = _GasCS()
    for f in range(0, 60, 2):
      ci.CC.create_gas_command(_gcc(-2.0), cs, f, 0)
    f, gas = 60, []
    for _ in range(fl.FCA11_REFUSED_STREAK_CUT):
      cs.fca11_echoes = [(192, _act())]
      ci.CC.create_gas_command(_gcc(-2.0), cs, f, 0)
      gas.append(ci.CC.gas)
      f += 2
    cs.fca11_echoes = None
    self.assertTrue(cs.fca11_unavailable, "control: the wall surfaced")
    for g in range(f, f + 300, 2):
      ci.CC.create_gas_command(_gcc(1.5), cs, g, 0)
      gas.append(ci.CC.gas)
    self.assertEqual([0.0] * len(gas), gas)
    self.assertTrue(cs.fca11_unavailable, "sticky")

  def test_a_restored_wall_latch_gates_from_the_first_frame(self):
    ci = _get_ci_fca11()
    self.assertTrue(ci.CC.fca11_brake.restore_session_latch(fl.FCA11_CUT_SOURCE_REFUSED))
    cs = _GasCS()
    for f in range(0, 200, 2):
      ci.CC.create_gas_command(_gcc(1.5), cs, f, 0)
      self.assertEqual(0., ci.CC.gas, f"frame {f}: a restored wall latch carries no throttle")
    self.assertTrue(cs.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, cs.fca11_cut_source)


class TestLeverOutOfD(unittest.TestCase):
  """0083 (2026-12-29, review H1), through the REAL create_gas_command: a lever out of D holds back every brake frame until
  the next engage (_driver_cut, like the panda), so the pedal must be at 0 for just as long. It kept throttling: engaged
  in S/M, or after 20 ms out of D, with 0 brake frames behind a closing lead. (selfdrived's half, the drop, the alert
  and the refused engage, is in the superproject's test_fca11_unavailable_interlock.py / test_fca11_selfdrived_wiring.py.)"""
  G = structs.CarState.GearShifter
  OUT = (G.sport, G.manumatic, G.neutral, G.unknown, G.reverse, G.park)

  def setUp(self):
    self.f = 0

  def _step(self, ci, cs, accel, n, engaged=True, gear=None, brake=False):
    """n frames at 100 Hz; returns (pedal commands, actuating 0x38D frames sent, pedal frames sent)"""
    cs.out.gearShifter = self.G.drive if gear is None else gear
    cs.out.brakePressed = brake
    cc = structs.CarControl()
    cc.enabled = cc.latActive = cc.longActive = engaged
    cc.actuators.accel = accel
    gas, brakes, pedal = [], 0, 0
    for _ in range(n):
      sends = ci.CC.create_gas_command(cc.as_reader(), cs, self.f, 0)
      self.f += 1
      gas.append(ci.CC.gas)
      pedal += len(_pedal_frames(sends))
      brakes += sum(1 for s in sends if s[0] == fl.FCA11_ADDR and s[1][1] != 0)
    return gas, brakes, pedal

  def _engaged(self):
    ci, cs = _get_ci_fca11(), _GasCS()
    self.assertGreater(min(self._step(ci, cs, 1.0, 200)[0][100:]), 0., "control: throttle in D")
    self.assertGreater(self._step(ci, cs, -2.5, 100)[1], 20, "control: brakes in D")
    self._step(ci, cs, 1.0, 200)
    return ci, cs

  def test_no_throttle_from_the_first_frame_out_of_d_until_the_next_engage(self):
    for gear in self.OUT:
      for frames in (1, 2, 300):
        with self.subTest(gear=gear, frames=frames):
          ci, cs = self._engaged()
          f0 = self.f
          gas, _, pedal = self._step(ci, cs, 1.0, frames, gear=gear)
          self.assertEqual({0.}, set(gas), "the very first frame out of D carries no throttle")
          gas, _, back = self._step(ci, cs, 1.0, 300)
          self.assertEqual({0.}, set(gas), "back in D: still nothing")
          self.assertEqual(sum(f % 2 == 0 for f in range(f0, self.f)), pedal + back, "the pedal stream keeps flowing (zero frames)")
          self.assertEqual(0, self._step(ci, cs, -2.5, 100)[1], "because there are still no brakes")
          self.assertFalse(ci.CC.fca11_brake.fca11_unavailable, "nothing is broken: this is not the until-restart latch")
          # the driver disengages and engages again, in D: both are back
          self._step(ci, cs, 0., 5, engaged=False)
          self.assertGreater(min(self._step(ci, cs, 1.0, 200)[0][100:]), 0.)
          self.assertGreater(self._step(ci, cs, -2.5, 100)[1], 20)

  def test_engaged_with_the_lever_already_out_of_d(self):
    """selfdrived refuses this engage now; the pedal does not rely on it."""
    ci, cs = _get_ci_fca11(), _GasCS()
    gas, brakes, _ = self._step(ci, cs, 1.0, 300, gear=self.G.sport)
    self.assertEqual(({0.}, 0), (set(gas), brakes))
    self.assertEqual(0, self._step(ci, cs, -2.5, 100, gear=self.G.sport)[1])

  def test_a_driver_brake_is_the_same_cut(self):
    """for the frames until selfdrived has disengaged (pedalPressed), and no longer: the next engage has its throttle at once"""
    ci, cs = self._engaged()
    self.assertEqual({0.}, set(self._step(ci, cs, 1.0, 3, brake=True)[0]))
    self._step(ci, cs, 0., 50, engaged=False)
    self.assertGreater(self._step(ci, cs, 1.0, 1)[0][0], 0., "the first engaged frame")

  def test_feature_off_keeps_the_throttle(self):
    """pedal-only longitudinal has no FCA11 brakes to lose: out of D it does what it always did"""
    ci, cs = _get_ci_fca11("0"), _GasCS()
    self._step(ci, cs, 1.0, 200)
    self.assertGreater(min(self._step(ci, cs, 1.0, 100, gear=self.G.sport)[0]), 0.)


class TestDivergenceLatch(unittest.TestCase):
  """0083: the third camera disagreement of an ignition withholds every 0x38D until the next one. Same consequence as the
  other latches, so it goes through the same flag now: pedal at 0, engagement interlock, the banner with the remedy. It had
  only the "openpilot braking paused" notice, with the throttle live."""

  def _diverge(self, b, f, n, step=None):
    """n divergence events, each with its hand-back run out; returns the next frame"""
    for _ in range(n):
      b._divergence_event()
      for _ in range(2 * fl.FCA11_CAM_RESUME_FRAMES + 4):
        step(f) if step is not None else b.update(_cc(), _CS(cam=_cam()), f)
        f += 1
      self.assertFalse(b.cam_brake, "control: the hand-back is over")
    return f

  def test_only_the_latching_event_makes_braking_unavailable(self):
    b = _brake()
    f = self._diverge(b, 0, fl.FCA11_DIVERGENCE_LATCH_EVENTS - 1)
    self.assertEqual((False, fl.FCA11_CUT_SOURCE_NONE), (b.fca11_unavailable, b.fca11_cut_source), "a resync is not a latch")
    self.assertTrue(b._actuating, "control: and braking came back")
    f = self._diverge(b, f, 1)
    self.assertEqual((True, fl.FCA11_CUT_SOURCE_DIVERGED), (b.fca11_unavailable, b.fca11_cut_source))
    self.assertEqual((fl.FCA11_LATCH_REASON_DIVERGED, fl.FCA11_DIVERGENCE_LATCH_EVENTS), (b.fca11_latch_reason, b.fca11_latch_detail))
    for g in range(f, f + 200):
      self.assertEqual([], b.update(_cc(), _CS(cam=_cam()), g), "no 0x38D of ours any more")
      self.assertTrue(b.fca11_unavailable)

  def test_the_pedal_is_zero_and_it_surfaces_on_carstate(self):
    ci, cs = _get_ci_fca11(), _GasCS()
    b = ci.CC.fca11_brake

    def step(f):
      ci.CC.create_gas_command(_gcc(1.5), cs, f, 0)
    f = self._diverge(b, 0, fl.FCA11_DIVERGENCE_LATCH_EVENTS - 1, step=step)
    for g in range(f, f + 200):
      step(g)
    self.assertGreater(ci.CC.gas, 0., "control: throttle after a resync")
    f = self._diverge(b, f + 200, 1, step=step)
    for g in range(f, f + 300):
      step(g)
      self.assertEqual(0., ci.CC.gas, f"frame {g}")
    self.assertEqual((True, fl.FCA11_CUT_SOURCE_DIVERGED), (cs.fca11_unavailable, cs.fca11_cut_source))

  def test_a_restarted_card_gets_it_back_as_itself(self):
    b = _brake()
    self.assertTrue(b.restore_session_latch(fl.FCA11_CUT_SOURCE_DIVERGED))
    self.assertEqual((False, False, True), (b._pedal_cut, b._refused_cut, b._div_latched))
    self.assertEqual(fl.FCA11_CUT_SOURCE_DIVERGED, b.fca11_cut_source)
    for f in range(200):
      self.assertEqual([], b.update(_cc(), _CS(cam=_cam()), f), "the original sends nothing either")
      self.assertEqual(fl.FCA11_CUT_SOURCE_DIVERGED, b.fca11_cut_source)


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


FOREIGN_CAM_BRAKING = bytes([0x19, 0x04, 0x18, 0x00, 0xe0, 0x7f, 0xfe, 0x61])   # a camera braking-class frame (DecCmd 4)


class TestHealByteMatch(unittest.TestCase):
  """L5 E, UNCONDITIONAL: the proof-heal counts only an accepted echo of OUR OWN actuating frame of the last
  FCA11_ECHO_MATCH_FRAMES - with every HyundaiFca11PedalGuard value (bit 2 / value 4 is retired; the B re-arm that
  shared it is shelved). A panda-forwarded camera frame can never heal the latch and so lift the L5 interlock while the
  panda's cut still holds."""

  def test_e_foreign_src128_frame_never_heals_with_any_guard_value(self):
    for guard in (0, 1, 2, 3, 4, 5):
      b = _brake_guard(guard)
      start = fl.FCA11_PEDAL_GUARD_GRACE_FRAMES + 10   # past the 0045 grace, so every guard value latches
      for f in range(start):
        b.update(_cc(), _CS(cam=_cam()), f)
      b.update(_cc(), _CS(state=3, cam=_cam(), fault_seen=True, fault_run=3), start)
      self.assertTrue(b.fca11_unavailable, f"guard={guard}: control, it latched")
      for f in range(start + 1, start + 40):   # one forwarded camera braking frame every 20 ms, as on route d7
        if f % 2 == 0:
          b.observe_echo([(128, FOREIGN_CAM_BRAKING)])
        b.update(_cc(), _CS(cam=_cam()), f)
        self.assertTrue(b.fca11_unavailable, f"guard={guard} frame {f}: a forwarded camera frame is not the proof")

  def test_e_our_own_echo_still_heals_with_the_flag(self):
    b = _brake_guard(0)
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

  def test_e_matches_only_our_recent_frames(self):
    b = _brake_guard(0)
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

  def _sent_at(self, b, frames, fault_at):
    """Brake over `frames` with the camera's alive counter advancing (so every frame of ours differs) and one pedal fault
    frame at `fault_at`; return {frame: payload} of our actuating frames."""
    out = {}
    for f in frames:
      cs = _CS(state=3 if f == fault_at else 0, cam=(0, _real_camera_frame(alive=(f // 2) & 0xF)))
      for s in b.update(_cc(), cs, f):
        if s.address == fl.FCA11_ADDR and s.dat[1] != 0:
          out[f] = bytes(s.dat)
    return out

  def test_the_match_window_is_inclusive_at_exactly_echo_match_frames(self):
    """An echo of our frame sent exactly FCA11_ECHO_MATCH_FRAMES before the last update still counts; one frame older
    does not (the window is `<=`, pinned at both edges)."""
    n = fl.FCA11_ECHO_MATCH_FRAMES
    for age, heals in ((n, True), (n + 1, False)):
      b = _brake_guard(0)
      sent = self._sent_at(b, range(30), fault_at=29)
      f0 = 18
      self.assertIn(f0, sent, "control: an actuating frame of ours at f0")
      self.assertEqual(1, list(sent.values()).count(sent[f0]), "control: that payload is unique")
      b.update(_cc(), _CS(cam=(0, _real_camera_frame(alive=0))), f0 + age)   # the last update: age frames after f0
      self.assertTrue(b.fca11_unavailable, "control: latched by the frame-29 fault")
      b.observe_echo([(128, sent[f0])])
      b.update(_cc(), _CS(cam=(0, _real_camera_frame(alive=1))), f0 + age + 1)
      self.assertEqual(not heals, b.fca11_unavailable, f"age {age}: heals={heals}")

  def test_value_4_is_retired(self):
    """HyundaiFca11PedalGuard bit 2 (value 4) switched E (and the shelved B); with E unconditional nothing reads it:
    5 is exactly 1, on the car layer and on the panda's safety param."""
    five, one = _get_ci_fca11(guard="5"), _get_ci_fca11(guard="1")
    self.assertEqual(one.CP_SP.fca11PedalGuard, five.CP_SP.fca11PedalGuard)
    self.assertEqual(one.CP_SP.safetyParam, five.CP_SP.safetyParam, "the panda's safety param is identical")
    self.assertEqual(one.CC.fca11_brake.pedal_guard, five.CC.fca11_brake.pedal_guard, "the guards are unchanged")
    self.assertFalse(hasattr(five.CC.fca11_brake, "heal_byte_match"))
    from opendbc.sunnypilot.car.hyundai import values as hv
    self.assertFalse(hasattr(hv, "HYUNDAI_FCA11_PEDAL_GUARD_REARM"))

  def test_the_b_re_arm_is_gone(self):
    """B shelved: no re-arm request/ACK anywhere in the car layer, so nothing can wait on the panda re-arm."""
    b = _brake_guard(5)
    for name in ("rearm_request", "observe_rearm_ack", "_rearm_step"):
      self.assertFalse(hasattr(b, name), name)
    self.assertFalse(any(n.startswith("FCA11_REARM_") for n in dir(fl)))
    self.assertNotIn("fca11RearmRequest", structs.CarStateSP.__dataclass_fields__)

  def test_an_accepted_echo_of_our_own_passive_frame_never_heals(self):
    """Delta review defect 1 / mutant N1 (route 156: the panda accepts PASSIVE frames with its cut latched - 150,709 of
    them): an accepted echo of our OWN passive close frame is not proof the panda is clear and must never heal the
    pedal latch. Since L5 E this rests on the two `dat[1] != 0` filters (what _sent_act records, what `accepted`
    counts); each alone is masked by the other (an equivalent pair), both removed is N1. The review's probe, real class."""
    b = _brake()
    for f in range(40):                                        # braking: our actuating frames go out
      b.update(_cc(), _CS(cam=_cam()), f)
    sends = b.update(_cc(), _CS(state=3, cam=_cam()), 40)     # one pedal fault frame: the pedal source latches and
    passive = [bytes(s.dat) for s in sends if s.address == fl.FCA11_ADDR and s.dat[1] == 0]   # the episode closes
    self.assertEqual(["00004800a07ffe43"], [d.hex() for d in passive], "control: our passive close frame went out")
    self.assertTrue(fl.fca11_passive(passive[0]))
    self.assertEqual((True, True, 1), (b.fca11_unavailable, b._pedal_cut, b.fca11_cut_source))   # 1 = the pedal source
    b.observe_echo([(128, passive[0])])                        # the panda ACCEPTED it (it does, with its cut latched)
    b.update(_cc(0.5), _CS(cam=_cam()), 41)
    self.assertEqual((True, True, 1), (b.fca11_unavailable, b._pedal_cut, b.fca11_cut_source), "a passive echo is no proof")
    ours = _recent_ours(b)                                     # control: the same path heals on OUR actuating frame
    self.assertIsNotNone(ours)
    self.assertNotEqual(0, ours[1])
    b.observe_echo([(128, ours)])
    b.update(_cc(0.5), _CS(cam=_cam()), 42)
    self.assertEqual((False, False, 0), (b.fca11_unavailable, b._pedal_cut, b.fca11_cut_source))

  def test_only_our_own_echoes_advance_the_probation_window(self):
    """Delta review N2 (X2's 'or advances the 0053 probation count'): forwarded camera frames (src 128, not ours) must
    not use up the probation window. Counted, 50 of them would close it, and the 5 scattered refusals that follow would
    no longer trip the cumulative wall check (each is reset by an accepted echo of ours, so the streak rule never fires)."""
    b = _brake()
    f = 0
    for f in range(20):                                        # the engage edge opens the window; braking
      b.update(_cc(), _CS(cam=_cam()), f)
    f = 20
    for _ in range(fl.FCA11_PROBATION_ECHOES):                 # a forwarded camera braking frame every frame
      b.observe_echo([(128, FOREIGN_CAM_BRAKING)])
      b.update(_cc(), _CS(cam=_cam()), f)
      f += 1
    self.assertFalse(b.fca11_unavailable)
    for _ in range(fl.FCA11_PROBATION_REFUSED_CUT):            # 5 scattered refusals of our frames
      b.observe_echo([(192, _recent_ours(b))])
      b.update(_cc(), _CS(cam=_cam()), f)
      f += 1
      b.observe_echo([(128, _recent_ours(b))])                 # each followed by an accepted echo of ours
      b.update(_cc(), _CS(cam=_cam()), f)
      f += 1
    self.assertEqual((True, 2, 4), (b.fca11_unavailable, b.fca11_cut_source, b.fca11_latch_reason & 0x1F),
                     "the probation tripped: wall (cut source 2), reason 4 = probation")

  def test_our_1_to_3_lsb_frames_are_proof_too_with_the_cars_own_config(self):
    """Delta review N3: with the car's own logged CarParamsSP (route 1d9: standstill clamp,
    strong hold 1, PedalGuard 1) an episode opens at 1 LSB, 8 frames after the ask; an accepted echo of such a sub-bite
    frame of OURS is proof like any other - E must remember every actuating frame we send, not only >= 4 LSB ones."""
    b = _brake_car()
    n = fl.FCA11_PEDAL_GUARD_GRACE_FRAMES + 10
    for f in range(n):                                         # engaged and cruising (no brake ask), past the grace
      b.update(_cc(0.0), _CS(cam=_cam()), f)
    b.update(_cc(0.0), _CS(state=3, cam=_cam(), fault_seen=True, fault_run=1), n)
    self.assertEqual((True, 1, 2), (b.fca11_unavailable, b.fca11_cut_source, b.fca11_latch_reason))   # 2 = guarded
    sent, f = [], n + 1
    while not sent and f < n + 30:                             # the brake ask: the first frame of the episode
      _upd(b, _cc(-1.5), _CS(cam=_cam()), f, sent)
      f += 1
    self.assertEqual([1], [d[1] for d in sent], "control: the episode opens at 1 LSB (CR_VSM_DecCmd, byte 1)")
    b.observe_echo([(128, sent[0])])
    b.update(_cc(-1.5), _CS(cam=_cam()), f)
    self.assertEqual((False, 0), (b.fca11_unavailable, b.fca11_cut_source), "healed by our own 1 LSB frame")


def _recent_ours(b):
  """The newest actuating payload of OURS still inside the E match window (an echo of it passes E), or None."""
  live = [d for fr, d in b._sent_act if b._frame_last - fr <= fl.FCA11_ECHO_MATCH_FRAMES]
  return live[-1] if live else None


class TestStickyWall(unittest.TestCase):
  """L5 X5 (post-review item 4): NO grace for the refusal-wall class - the ruled grace, 2 x the longest self-healed burst
  on 167 + 1c5, is 1.8-2.0 s > the 0.5 s ceiling - so a wall drops long at once (L5 A) and is STICKY: once it has
  surfaced, nothing in this card instance clears it. A 1-2 frame refusal blip is not a wall. Every wall burst is recorded
  once for the logger (log-only)."""

  def _braking(self, b, n=60, cs=None):
    for f in range(n):
      b.update(_cc(), cs or _CS(cam=_cam()), f)
    self.assertTrue(b._actuating and _recent_ours(b), "control: braking, our frames on the wire")
    return n

  def _refuse(self, b, f, n, cs=None):
    refused = []
    for _ in range(n):
      d = _recent_ours(b) or _act()
      refused.append(d)
      b.observe_echo([(192, d)])
      b.update(_cc(), cs or _CS(cam=_cam()), f)
      f += 1
    return f, refused

  def _echo_ours(self, b, f, n, cc=None):
    healed_any = False
    for _ in range(n):
      d = _recent_ours(b)
      if d is not None:
        b.observe_echo([(128, d)])
        healed_any = True
      b.update(cc or _cc(), _CS(cam=_cam()), f)
      f += 1
    self.assertTrue(healed_any, "control: E-passing echoes of our own frames were delivered")
    return f

  def test_a_surfaced_wall_holds_against_echoes_of_our_own_frames(self):
    b = _brake()
    f, _ = self._refuse(b, self._braking(b), fl.FCA11_REFUSED_STREAK_CUT)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)
    for _ in range(4):
      f = self._echo_ours(b, f, 10)
      self.assertTrue(b.fca11_unavailable, "a surfaced wall is sticky: an accepted echo of our frame does not clear it")
      self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)

  def test_the_same_echo_still_heals_the_pedal_source(self):
    """Control that the echoes ARE the proof: with both sources latched, they clear the pedal part (3 -> 2); the wall holds."""
    b = _brake()
    f, _ = self._refuse(b, self._braking(b), fl.FCA11_REFUSED_STREAK_CUT)
    b.update(_cc(), _CS(state=3, cam=_cam()), f)
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL | fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)
    self._echo_ours(b, f + 1, 20)
    self.assertFalse(b._pedal_cut, "the E-proof heal of the pedal source is unchanged")
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)

  def test_a_sub_threshold_blip_heals_and_is_neither_a_wall_nor_logged(self):
    b = _brake()
    f, _ = self._refuse(b, self._braking(b), fl.FCA11_REFUSED_STREAK_CUT - 1)
    f = self._echo_ours(b, f, 3)
    self.assertFalse(b.fca11_unavailable)
    self.assertFalse(b._wall_sticky)
    self._echo_ours(b, f, 60, cc=_cc(long_active=False))
    self.assertEqual([], b.pop_wall_bursts())

  def test_the_camera_attribution_still_clears_a_surfaced_wall(self):
    """The one exception: the 0053 divergence attribution says the refusals were the camera's hand-back, never a wall,
    and a camera hand-back must never latch until the next ignition (FORK rows 82/89, owner)."""
    b = _brake()
    f, _ = self._refuse(b, self._braking(b), fl.FCA11_REFUSED_STREAK_CUT)
    self.assertTrue(b.fca11_unavailable and b._wall_sticky)
    b._divergence_event()
    b.update(_cc(), _CS(cam=_cam()), f)
    self.assertFalse(b.fca11_unavailable)
    self.assertFalse(b._wall_sticky)

  def test_a_restored_wall_is_sticky_too(self):
    """...and it is not a new burst: the earlier card logged it (no record from the restore itself)."""
    b = _brake()
    self.assertTrue(b.restore_session_latch(fl.FCA11_CUT_SOURCE_REFUSED))
    f = self._braking(b, n=30)
    f = self._echo_ours(b, f, 30)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_REFUSED, b.fca11_cut_source)
    b.update(_cc(long_active=False), _CS(cam=_cam()), f)
    self.assertEqual([], b.pop_wall_bursts())

  def test_one_record_per_wall_burst_when_long_drops(self):
    b = _brake()
    f0 = self._braking(b)
    f, refused = self._refuse(b, f0, fl.FCA11_REFUSED_STREAK_CUT)
    latch = f - 1
    self.assertEqual([], b.pop_wall_bursts(), "nothing until the burst is over")
    b.update(_cc(long_active=False), _CS(cam=_cam()), f)        # selfdrived dropped long (L5 A)
    recs = b.pop_wall_bursts()
    self.assertEqual(1, len(recs))
    r = recs[0]
    self.assertEqual(fl.FCA11_REFUSED_STREAK_CUT, r["n_refused"])
    self.assertEqual([d.hex() for d in refused], r["refused"], "the refused frames' bytes")
    # the echoes are observed before the frame's update: the first one lands on the last braking frame (f0 - 1)
    self.assertEqual((f0 - 1, f - 2, latch, f, "streak", True),
                     (r["first_frame"], r["last_frame"], r["latch_frame"], r["end_frame"], r["source"], r["sticky"]))
    self.assertAlmostEqual(r["dur_s"], (f - 2 - (f0 - 1)) * 0.01 + 0.02)
    self.assertEqual((20.0, -2.0, False, "unexplained"), (r["v_ego"], r["planner_accel"], r["gas"], r["cls"]))
    b.update(_cc(long_active=False), _CS(cam=_cam()), f + 1)
    self.assertEqual([], b.pop_wall_bursts(), "once")

  def test_a_burst_with_long_still_active_ends_after_the_quiet_window(self):
    b = _brake()
    f, _ = self._refuse(b, self._braking(b), fl.FCA11_REFUSED_STREAK_CUT)
    for g in range(f, f + fl.FCA11_WALL_BURST_QUIET_FRAMES + 2):
      b.update(_cc(), _CS(cam=_cam()), g)
    self.assertEqual(1, len(b.pop_wall_bursts()))

  def test_a_wall_at_the_end_of_the_camera_tail_is_classed_camera(self):
    """Delta review N6 (log-only): a wall whose first refusal lands right after the camera hand-back's release tail
    stopped owning refusals (the panda's own hand-back can outlast ours: route 16a, FORK row 89) is classed "camera"."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    idle, brk = cv.frame(), cv.frame(CR_VSM_DecCmd=15, FCA_CmdAct=1)
    b = _brake()
    clock = [0]

    def step(dat, echoes=(), cc=None):
      f = clock[0]
      cs = _CS(cam=(f * 10_000_000, dat), now=f * 10_000_000)
      cs.fca11_cam_frames = [(f * 10_000_000, dat)] if f % 2 == 0 else []   # one camera frame per 20 ms
      b.ingest_camera(cs, f)
      b.observe_echo(list(echoes))
      b.update(cc or _cc(), cs, f)
      clock[0] += 1

    for _ in range(20):                                        # braking on an idle camera
      step(idle)
    for _ in range(10):                                        # the camera brakes for 100 ms: the hand-back
      step(brk)
    self.assertTrue(b.cam_brake)
    while b.cam_brake:                                         # quiet until our release
      step(idle)
    while b._cam_tail > 1:                                     # the release tail runs down to its last frame
      step(idle)
    self.assertIsNotNone(_recent_ours(b), "control: braking again")
    for _ in range(fl.FCA11_REFUSED_STREAK_CUT):               # refused from the first frame the tail no longer owns
      step(idle, [(192, _recent_ours(b))])
    self.assertEqual((True, 2), (b.fca11_unavailable, b.fca11_cut_source))
    step(idle, cc=_cc(long_active=False))                      # selfdrived drops long: the burst is over
    self.assertEqual(["camera"], [r["cls"] for r in b.pop_wall_bursts()])

  def test_the_car_layer_class(self):
    """The driver's gas edge reaches the panda before openpilot (route 167 @607.5): a press seen at ANY point of the burst
    classes it "gas"; a first refusal within 0.2 s of longActive rising is the engage-edge race (167 @232.8)."""
    for name, n_brake, gas_at_drop, want in (("gas", 60, True, "gas"), ("engage edge", 14, False, "engage_edge"),
                                             ("neither", 60, False, "unexplained")):
      b = _brake()
      f, _ = self._refuse(b, self._braking(b, n=n_brake), fl.FCA11_REFUSED_STREAK_CUT)
      b.update(_cc(long_active=False), _CS(cam=_cam(), gas=gas_at_drop), f)
      self.assertEqual(want, b.pop_wall_bursts()[0]["cls"], name)


if __name__ == "__main__":
  unittest.main()
