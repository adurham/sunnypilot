"""The seams of the 7875c7bb3a sync that git merged without a conflict and that would have been wrong (FORK.md row 208).

1. shouldStop. Upstream made LongitudinalPlannerSP.output_should_stop a property whose setter is a stateful 0.1 s release debounce
   (StopHold, #2178). The fork's planner wrote the attribute twice a frame and read it in between (the candidates' stop, then the
   standstill hold's answer). Through that setter the hold is handed its own held stop back on every frame: a held car never
   launches. The planner now writes the published value once, past the setter.
2. curve_speed. Upstream's CurveSpeed and the fork's L1 stage both lived in planner.curve_speed, and LongitudinalPlannerSP swaps
   that attribute for NoCurveSpeed while SCC-V is on. The fork's stage is planner.curve_preview now; while it holds a curve it
   switches SCC-V off for that curve, which must not bring upstream's own curve braking in on top.
Every planner here is the real one on real capnp messages."""
import itertools

import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.fork import launch_style as ls
from openpilot.sunnypilot.fork.curve_speed import CurveSpeedPreview
from openpilot.sunnypilot.fork.standstill_launch import LAUNCH_CONFIRM_FRAMES, StandstillLaunchDebounce
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP, NoCurveSpeed

T = [float(t) for t in ModelConstants.T_IDXS]


def make_planner(init_v=0.):
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  return lp.LongitudinalPlanner(CP, CP_SP, init_v=init_v)


def planner_sm(v_ego=0., model_stop=True, accel=0., standstill=True, travel=0., pid=True):
  msgs = {k: messaging.new_message(k) for k in ('modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState',
                                                'liveMapDataSP', 'vehicleParameters', 'carStateSP', 'gpsLocation',
                                                'gpsLocationExternal', 'selfdriveStateSP')}
  md = msgs['modelV2'].modelV2
  md.position.x = [travel * t / T[-1] for t in T]
  md.position.t = T
  md.velocity.x = [travel / T[-1]] * len(T)
  md.velocity.t = T
  md.orientationRate.z = [0.] * len(T)
  md.action.desiredAcceleration = float(accel)
  md.action.shouldStop = bool(model_stop)
  md.meta.disengagePredictions.gasPressProbs = [1.] * 6
  cs = msgs['carState'].carState
  cs.vEgo = float(v_ego)
  cs.standstill = bool(standstill)
  cs.vCruise = 60.
  cs.vCruiseCluster = 60.
  cs.gearShifter = 'drive'
  msgs['carControl'].carControl.enabled = True
  msgs['carControl'].carControl.orientationNED = [0., 0., 0.]
  msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid if pid else LongCtrlState.off
  msgs['selfdriveState'].selfdriveState.enabled = True
  return {k: getattr(m, k) for k, m in msgs.items()}


STOP = dict(model_stop=True, accel=-0.5)
GO = dict(model_stop=False, accel=1.0, travel=40.)


class TestShouldStopHasOneWriter(OpenpilotTestCase):
  def test_a_held_stop_releases_on_the_tenth_go_frame(self):
    """the launch the naive merge kills: published stop, then a sustained go"""
    p = make_planner()
    for _ in range(20):
      p.update(planner_sm(**STOP))
      self.assertTrue(p.output_should_stop)
    published = []
    for _ in range(LAUNCH_CONFIRM_FRAMES + 5):
      p.update(planner_sm(**GO))
      published.append(bool(p.output_should_stop))
    # held for LAUNCH_CONFIRM_FRAMES - 1 frames, released ON the confirming frame: not one frame later (upstream's debounce
    # chained behind the hold) and not never (the hold reading its own answer back)
    self.assertEqual([True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 6, published)
    self.assertGreater(p.output_a_target, 0.)

  def test_published_stop_is_the_holds_answer_on_every_input_history(self):
    """lock step with a reference hold fed the raw model flag: every 3-run pattern of stop / go lengths up to 12 frames"""
    p, ref = make_planner(), StandstillLaunchDebounce(kill_file=None)
    n = 0
    for a, b, c in itertools.product((1, 2, 3, 9), (1, 2, 9, 10, 12), (1, 2, 11)):
      for stop, frames in ((True, a), (False, b), (True, c)):
        for _ in range(frames):
          kw = STOP if stop else GO
          p.update(planner_sm(**kw))
          want, _ = ref.update(stop, 0., True, True, 0., kw.get('travel', 0.))
          self.assertEqual(want, bool(p.output_should_stop), (a, b, c, stop))
          n += 1
    self.assertGreater(n, 900)

  def test_a_reset_planner_publishes_what_the_candidates_ask(self):
    """disengaged / driver override: the hold passes through, so the published stop is the candidates' own, with no debounce"""
    p = make_planner()
    asked = []
    orig = p.standstill_launch.update
    p.standstill_launch.update = lambda stop, *a: (asked.append(bool(stop)), orig(stop, *a))[1]
    published = []
    for kw in (STOP, dict(v_ego=2., standstill=False, **GO), STOP, dict(v_ego=2., standstill=False, **GO), STOP):
      p.update(planner_sm(pid=False, **kw))
      published.append(bool(p.output_should_stop))
    self.assertEqual([True, False, True, False, True], asked)
    self.assertEqual(asked, published)

  def test_control_the_setter_would_deadlock_the_launch(self):
    """why the planner writes past the property: the old two-write sequence through upstream's setter never releases"""
    p = make_planner()
    hold = StandstillLaunchDebounce(kill_file=None)
    out = []
    for i in range(60):
      p.output_should_stop = i < 20
      p.output_should_stop, _ = hold.update(p.output_should_stop, 1.0, True, True, 0., 40.)
      out.append(bool(p.output_should_stop))
    self.assertTrue(all(out))

  def test_launch_style_still_sees_the_release_frame(self):
    """row 203 arms on the frame the published stop ends; one frame of extra debounce and it never arms"""
    p = make_planner()
    released = []
    orig = p.launch_style.step_post
    p.launch_style.enabled = True
    p._launch_style_floor = lambda sm, e2e, *a: e2e
    p.launch_style.step_post = lambda release, stop, *a: (released.append((bool(release), bool(stop))), orig(release, stop, *a))
    p._launch_style_event = lambda *a: None
    for _ in range(20):
      p.update(planner_sm(**STOP))
    for _ in range(LAUNCH_CONFIRM_FRAMES + 3):
      p.update(planner_sm(**GO))
    self.assertEqual([20 + LAUNCH_CONFIRM_FRAMES - 1], [i for i, (r, _) in enumerate(released) if r])
    self.assertFalse(released[20 + LAUNCH_CONFIRM_FRAMES - 1][1])
    self.assertEqual(ls.LAUNCH_CONFIRM_FRAMES, LAUNCH_CONFIRM_FRAMES)


class TestCurveStagesKeepTheirOwnAttribute(OpenpilotTestCase):
  def test_the_fork_stage_survives_upstreams_swap(self):
    """SCC-V on (the car's setting): upstream's attribute becomes NoCurveSpeed, the fork's stage is untouched and still called"""
    p = make_planner(init_v=20.)
    p.scc.vision.enabled = True
    stage = p.curve_preview
    LongitudinalPlannerSP._update_curve_speed(p)
    self.assertIsInstance(p.curve_speed, NoCurveSpeed)
    self.assertIs(stage, p.curve_preview)
    self.assertIsInstance(p.curve_preview, CurveSpeedPreview)
    p.update(planner_sm(v_ego=20., model_stop=False, standstill=False, travel=200.))

  def test_upstreams_offset_stays_out_while_the_fork_stage_holds_a_curve(self):
    p = make_planner(init_v=20.)
    p.scc.vision.enabled = True
    p.scc.vision._update_params = lambda: None           # the owner's setting stays ON
    p.curve_preview = CurveSpeedPreview(stage=1, scc_vision=p.scc.vision)
    seen = []
    for holding in (False, True, True, True, False, False, False):
      p.curve_preview.sccv_suppress = holding
      LongitudinalPlannerSP._update_curve_speed(p)
      p.scc.vision._update_params()                      # what scc.update does each frame: the stage's gate runs here
      seen.append((type(p.curve_speed), bool(p.scc.vision.enabled)))
    self.assertEqual({NoCurveSpeed}, {k for k, _ in seen})
    self.assertEqual([True, False, False, False, True, True, True], [v for _, v in seen])   # the gate really switched it off

  def test_scc_vision_off_by_the_owner_gives_upstreams_offset_back(self):
    p = make_planner(init_v=20.)
    p.scc.vision.enabled = False
    LongitudinalPlannerSP._update_curve_speed(p)
    self.assertIsInstance(p.curve_speed, CurveSpeed)
