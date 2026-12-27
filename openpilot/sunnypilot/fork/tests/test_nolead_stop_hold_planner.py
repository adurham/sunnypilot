"""
Lane fault2 (route 000001f3, 2026-12-26): the no-lead stop hold THROUGH the real LongitudinalPlanner.update (candidates, AccelBoost, the
standstill debounce, launch style) and the real LongControl. The class alone is tested in test_nolead_stop_hold.py, whose logged
frames are replayed here. Needs the acados solver build, like every planner test.
"""
import os
import tempfile
from types import SimpleNamespace
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
import openpilot.selfdrive.controls.lib.longitudinal_planner as lp
from openpilot.sunnypilot.fork import launch_style, nolead_stop_hold as nh
from openpilot.sunnypilot.fork.launch_style import LaunchStyle
from openpilot.sunnypilot.fork.nolead_stop_hold import NoLeadStopHold
from openpilot.sunnypilot.fork.tests import test_nolead_stop_hold as U
from openpilot.sunnypilot.fork.tests import test_standstill_leadloss as LL

T = LL.T


def frame(v, ask, stop=False, travel=40., standstill=False, gas=False, brake=False, long_off=False, lead=None, lead2=None, plan_v=None):
  """One SubMaster of the real planner. The model's plan is a constant speed that covers `travel` in its 10 s (or plan_v)."""
  sm = LL.planner_sm(v, ask, should_stop=stop, plan_v=[travel / float(T[-1])] * len(T) if plan_v is None else plan_v, standstill=standstill,
                     lead_present=lead is not None, d_rel=lead or 60., v_lead=0., long_off=long_off)
  cs = sm['carState']
  cs.gasPressed, cs.brakePressed, cs.gearShifter = gas, brake, 'drive'
  sm['carStateSP'].driveMode = 1                     # NORMAL
  sm['modelV2'].velocity.t = [float(t) for t in T]   # launch style reads the planned speed at 4 s
  if lead2 is not None:
    l2 = sm['radarState'].leadTwo
    l2.present, l2.dRel, l2.vLead, l2.vRel, l2.aLeadTau, l2.modelProb = True, lead2, 0., -v, 1.5, 1.
  return sm


def planner(on, style=False):
  p = LL.make_planner()
  p.nolead_stop_hold = NoLeadStopHold(enabled=on)
  p.launch_style = LaunchStyle(enabled=style)
  return p


def approach(p, frames=60):
  for _ in range(frames):
    p.update(frame(4., -0.6, travel=8.))
  assert not p.output_should_stop


def logged(p, rows):
  """The logged frames through the planner: the model's flag, ask and planned travel, the car's speed and pedals."""
  out = []
  for _, _, stop, v, st, ask, travel, gas, brake in rows:
    pedal = bool(gas or brake)                       # a pedal takes longitudinal off (the planner resets), as on the car
    p.update(frame(v, ask, bool(stop), travel, bool(st), bool(gas), bool(brake), long_off=pedal))
    out.append((bool(p.output_should_stop), float(p.output_a_target)))
  return out


class TestThroughThePlanner(OpenpilotTestCase):
  def _logged(self, on, rows):
    p = planner(on)
    with LL.mpc_as_logged():
      approach(p)
      return p, logged(p, rows)

  def test_event_a(self):
    span = slice(U.A_FIRST_STOP, U.A_GAS)
    _, off = self._logged(False, U.EVENT_A)
    self.assertEqual([s for s, _ in off], [bool(f[0]) for f in U.EVENT_A])     # FAIL-BEFORE: frame for frame what the car published
    p, on = self._logged(True, U.EVENT_A)
    self.assertTrue(all(s for s, _ in on[span]))
    self.assertEqual(on[U.A_GAS][0], False)
    self.assertFalse(p.nolead_stop_hold.latched)
    for (s_on, a_on), (s_off, a_off) in zip(on[span], off[span], strict=True):
      if not s_off:
        self.assertLessEqual(a_on, 0.)
      else:
        self.assertEqual((s_on, round(a_on, 6)), (s_off, round(a_off, 6)))

  def test_event_b(self):
    _, off = self._logged(False, U.EVENT_B)
    self.assertEqual([s for s, _ in off], [bool(f[0]) for f in U.EVENT_B])     # FAIL-BEFORE: 3 frames of stop, then given up
    _, on = self._logged(True, U.EVENT_B)
    self.assertEqual([i for i, (s, _) in enumerate(on) if s], list(range(U.B_FINISH, U.B_BRAKE)))

  def _longcontrol(self, on, rows):
    """END TO END to the brake law's input: controlsd's LongControl on the published plan, 5 steps per plan frame."""
    p = planner(on)
    CP = p.CP
    CP.stopAccel = -2.0                                                       # the Hyundai value
    loc = LongControl(CP, SimpleNamespace(enableGasInterceptor=True))
    states, accel = [], []
    with LL.mpc_as_logged():
      approach(p)
      for row in rows:
        s, a = logged(p, [row])[0]
        cs = SimpleNamespace(aEgo=0., vEgo=row[3], brakePressed=bool(row[8]), cruiseState=SimpleNamespace(standstill=False))
        for _ in range(5):
          accel.append(float(loc.update(not (row[7] or row[8]), cs, a, s, (-3.5, 2.0))))
          states.append(loc.long_control_state)
    return states, accel

  def test_longcontrol_stays_in_stopping_and_the_brake_request_never_falls(self):
    for rows, first, end in ((U.EVENT_A, U.A_FIRST_STOP, U.A_GAS), (U.EVENT_B, U.B_FINISH, U.B_BRAKE)):
      states, accel = self._longcontrol(True, rows)
      span = slice(first * 5, end * 5)
      self.assertTrue(all(s == LongCtrlState.stopping for s in states[span]))
      self.assertTrue(all(b <= a + 1e-9 for a, b in zip(accel[span], accel[span][1:], strict=False)))
      self.assertNotEqual(states[end * 5], LongCtrlState.stopping)             # the pedal ends it
      states, accel = self._longcontrol(False, rows)
      self.assertGreater(sum(s != LongCtrlState.stopping for s in states[span]), 0)    # FAIL-BEFORE
      self.assertGreater(max(accel[span]), 0.)

  def _launch(self, on, asks, style=False, plan_v=None, held=40):
    p = planner(on, style)
    stops, arms = [], []
    with LL.mpc_as_logged():
      approach(p)
      for _ in range(held):
        p.update(frame(0., -0.1, True, 0.5, standstill=True))
      assert p.output_should_stop
      for ask in asks:
        p.update(frame(0., ask, False, 60., standstill=True, plan_v=plan_v))
        stops.append(bool(p.output_should_stop))
        arms.append(int(p.launch_style.arms))
    return p, stops, arms

  def test_a_real_launch_starts_on_todays_frame(self):
    asks = [0.02, 0.06, 0.1, 0.14, 0.18, 0.21, 0.25, 0.28, 0.32, 0.36, 0.4, 0.45]
    p_off, off, _ = self._launch(False, asks)
    p_on, on, _ = self._launch(True, asks)
    self.assertEqual(off.index(False), 9)
    self.assertEqual(on, off)
    self.assertEqual(float(p_on.output_a_target), float(p_off.output_a_target))

  def test_a_weak_go_is_held_until_the_ask_is_there(self):
    asks = [0.11] * 20 + [0.18, 0.24, 0.3, 0.36]
    self.assertEqual(self._launch(False, asks)[1].index(False), 9)
    self.assertEqual(self._launch(True, asks)[1].index(False), 22)             # 0.24, 0.30 = the first two frames at 0.2 or more

  def test_a_weak_go_with_a_real_planned_travel_waits_a_second_and_a_half_at_most(self):
    self.assertEqual(self._launch(False, [0.12] * 40)[1].index(False), 9)
    p, stops, _ = self._launch(True, [0.12] * 40)                              # the plan covers 60 m in its 10 s
    self.assertEqual((stops.index(False), any(stops[29:]), p.nolead_stop_hold.end_reason), (29, False, "sustain"))

  def test_the_finish_rule_reads_the_planned_travel(self):
    for travel, fires in ((1.0, True), (5.0, False)):                          # 5 m in 10 s is 0.5 m/s: a plan that goes on
      p = planner(True)
      with LL.mpc_as_logged():
        approach(p)
        for _ in range(4):
          p.update(frame(0.45, -0.05, False, travel))
      self.assertEqual(bool(p.output_should_stop), fires, travel)

  def test_the_launch_floor_arms_on_the_release_of_a_stop_this_hold_kept(self):
    ramp = [min(12., 1.6 * float(t)) for t in T]                               # planned 6.4 m/s at 4 s, 12 at the end
    asks = [0.11] * 14 + [0.24, 0.3, 0.4, 0.5]
    _, stops, arms = self._launch(True, asks, style=True, plan_v=ramp)
    self.assertEqual(stops.index(False), 15)
    self.assertEqual(arms[13:18], [0, 0, 1, 1, 1])                             # on the release frame, once
    _, stops, arms = self._launch(False, asks, style=True, plan_v=ramp)
    self.assertEqual((stops.index(False), max(arms)), (9, 0))                  # today such a launch goes without the owner's take-off
    strong = [0.3] * 12
    self.assertEqual(self._launch(True, strong, style=True, plan_v=ramp)[1:], self._launch(False, strong, style=True, plan_v=ramp)[1:])
    self.assertEqual(launch_style.ARM_RAW_MIN, nh.GO_ASK)

  def test_the_drivers_pedals_and_a_lead_win_on_the_same_frame(self):
    for kw, reason in (({'gas': True}, "gas"), ({'brake': True}, "brake"), ({'gas': True, 'long_off': True}, "gas"),
                       ({'brake': True, 'long_off': True}, "brake"), ({'long_off': True}, "long_off"), ({'lead': 15.}, "lead"),
                       ({'lead2': 15.}, "lead")):
      ends = []
      for on in (True, False):
        p = planner(on)
        with LL.mpc_as_logged():
          approach(p)
          for _ in range(40):
            p.update(frame(0., -0.1, True, 0.5, standstill=True))
          for _ in range(15):
            p.update(frame(0., 0.11, False, 5., standstill=True))
          self.assertEqual((p.output_should_stop, p.nolead_stop_hold.holding), (on, on))   # today it was given up 6 frames ago
          for i in range(3):
            p.update(frame(0., 0.11, False, 5., standstill=True, **kw))
            ends.append((on, bool(p.output_should_stop)))
            if on:
              self.assertEqual((p.nolead_stop_hold.latched, p.nolead_stop_hold.end_reason), (False, reason), (kw, i))
      self.assertEqual([s for on, s in ends if on], [s for on, s in ends if not on], kw)   # from that frame on: today's stop flag
      if 'long_off' not in kw:
        self.assertFalse(any(s for _, s in ends), kw)      # (a planner reset asks for a stop itself while its cruise ask restarts at 0)

  def test_a_speed_that_is_not_a_number_ends_it(self):
    p = planner(True)
    with LL.mpc_as_logged():
      approach(p)
      for _ in range(40):
        p.update(frame(0., -0.1, True, 0.5, standstill=True))
    sm = frame(0., 0.11, False, 5., standstill=True)
    self.assertEqual(p._nolead_stop_hold_step(sm, False, False, 0.2, 0., True), (True, 0.))
    self.assertEqual(p._nolead_stop_hold_step(sm, False, False, 0.2, float('nan'), True), (False, 0.2))
    self.assertEqual((p.nolead_stop_hold.latched, p.nolead_stop_hold.end_reason), (False, "bad_input"))

  def test_the_blinker_holds_go_ahead_passes(self):
    p = planner(True)
    with LL.mpc_as_logged():
      approach(p)
      for _ in range(40):
        p.update(frame(0., -0.1, True, 0.5, standstill=True))
      for _ in range(12):
        p.update(frame(0., 0.11, False, 5., standstill=True))
      self.assertTrue(p.output_should_stop)
      sm = frame(0., 0.11, False, 5., standstill=True)
      sm['carState'].leftBlinker = True
      p.standstill_launch.go_consent = True
      p.update(sm)
    self.assertFalse(p.output_should_stop)

  def test_any_exception_publishes_the_shipped_plan_and_switches_it_off_for_the_drive(self):
    asks = [0.11] * 14
    off = self._launch(False, asks)[1]
    p = planner(True)
    errors = []
    with LL.mpc_as_logged(), mock.patch.object(lp.cloudlog, "error", side_effect=lambda *a, **k: errors.append(a)):
      approach(p)
      for _ in range(40):
        p.update(frame(0., -0.1, True, 0.5, standstill=True))
      stops = []
      for i, ask in enumerate(asks):
        if i == 11:                                                            # held past the shipped release: now it breaks
          self.assertEqual((stops[-1], off[i - 1]), (True, False))
          p.nolead_stop_hold.asks = None
        p.update(frame(0., ask, False, 60., standstill=True))
        stops.append(bool(p.output_should_stop))
    self.assertEqual(stops[11:], off[11:])
    self.assertEqual((p.nolead_stop_hold.enabled, p.nolead_stop_hold.failed, p.nolead_stop_hold.holding), (False, True, False))
    self.assertEqual(len([e for e in errors if "no-lead stop hold" in e[0]]), 1)

  def test_a_raising_logger_in_the_error_path_does_not_reach_plannerd(self):
    p = planner(True)
    p.nolead_stop_hold.asks = None
    with LL.mpc_as_logged(), mock.patch.object(lp.cloudlog, "error", side_effect=RuntimeError):
      p.update(frame(4., -0.6, travel=8.))
    self.assertFalse(p.nolead_stop_hold.enabled)


class TestOff(OpenpilotTestCase):
  def test_the_switch_is_the_file_and_it_is_read_when_the_planner_is_built(self):
    with tempfile.TemporaryDirectory() as t:
      f = os.path.join(t, "nolead_stop_hold_on")
      with mock.patch.object(nh, "NOLEAD_STOP_HOLD_ON_FILE", f):
        self.assertFalse(LL.make_planner().nolead_stop_hold.enabled)
        open(f, "w").close()
        self.assertTrue(LL.make_planner().nolead_stop_hold.enabled)

  def test_off_never_enters_the_feature_and_the_plan_is_the_shipped_one(self):
    def boom(*_a, **_k):
      raise AssertionError("the feature is OFF")
    rows = U.EVENT_A + U.EVENT_B
    p = LL.make_planner()                                                      # as on the car: no /data/nolead_stop_hold_on
    ref = planner(False)
    self.assertFalse(p.nolead_stop_hold.enabled)
    with LL.mpc_as_logged(), mock.patch.object(NoLeadStopHold, "update", boom), \
         mock.patch.object(lp.LongitudinalPlanner, "_nolead_stop_hold_step", boom):
      approach(p)
      approach(ref)
      self.assertEqual(logged(p, rows), logged(ref, rows))

  def test_the_hook_sits_behind_the_holds_and_before_the_plan_is_published(self):
    import inspect
    src = inspect.getsource(lp.LongitudinalPlanner.update)

    def at(s):
      self.assertEqual(src.count(s), 1, s)
      return src.index(s)
    order = [at("_ls_held_before = self.standstill_launch.held or self.nolead_stop_hold.holding"),
             at("held_stop, output_a_target = self.standstill_launch.update("),
             at("if self.nolead_stop_hold.enabled:\n      held_stop, output_a_target = self._nolead_stop_hold_step("),
             at("self.stop_hold.should_stop = held_stop"),
             at("self._launch_style_post(_ls_held_before")]
    self.assertEqual(order, sorted(order))
