"""0082: the STOP FIRM-UP (default OFF; switch file /data/fca11_stop_firmup; stop_firmup.py).

Every assertion is in INPUT terms (what the car, the planner and the driver did) against the same law with the switch OFF, run
in lockstep on the same inputs with a simulated panda in the loop (test_fca11_engage_standstill_hold._Drive: the +4 rate gate
from its last ACCEPTED frame, the 100 ms stale rule, echoes 1-3 frames late). The property test also runs broken copies of
the module that must FAIL it (positive controls).

  (a) the switch: which file contents mean which level; OFF builds no object; read once, only on the continuous-law instance
  (b) constants pinned to the law's own
  (c) an ordinary stop: fires once, 16 on the wire within 0.12 s and >= 0.15 s before the wheels stop, at most +2 per sent
      frame, never below OFF; the law's own rise passes it after the stop and from there on the wire is OFF's
  (d) it does not fire: each condition broken in turn
  (e) hand-back on the same frame for the driver, the lever, the planner's go, a zero demand, speeding up, the camera, a refused
      frame, longActive off - and from then on the wire is OFF's, frame for frame
  (f) the law under it never sees it: its accumulator, trim, own level, clamp and strong hold are OFF's on every frame
  (g) an exception anywhere in it: the law's own level on that frame, off for the ignition, logged once
  (h) a car already slowing firmly gets less
  (i) the pedal is held at 0 on every frame it is on the wire; no alert of the law changes; the hold countdown neither
  (j) once per approach; again only after 0.5 m/s
  (k) the panda refuses nothing, with echoes 1-3 frames late, and a lost frame mid-ramp costs nothing
  (l) randomized lockstep property test + positive controls
  (m) one real approach (route 1ed 2:15.61, a stop that rolled): OFF reproduces the levels the car sent

Run from the opendbc root:  PYTHONPATH=. python -m pytest -q opendbc/sunnypilot/car/hyundai/tests/test_fca11_stop_firmup.py
"""
import contextlib
import inspect
import math
import os
import random
import tempfile
import unittest
import unittest.mock

from opendbc.car import structs
import opendbc.sunnypilot.car.hyundai.fca11_long as fl
import opendbc.sunnypilot.car.hyundai.stop_firmup as fu
from opendbc.sunnypilot.car.hyundai.tests import fca11_fu_1ed_vectors as V
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_engage_standstill_hold import _brake, _Drive
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _real_camera_frame

D = structs.CarState.GearShifter.drive
N = structs.CarState.GearShifter.neutral
# the rule as LITERALS, so a positive control that moves a module constant is still judged against the design
LEVEL, FLOOR, STEP, CAP = 16, 7, 2, 18


@contextlib.contextmanager
def _switch(content):
  """The switch file with `content` (None: no file) while a controller is built."""
  with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "fca11_stop_firmup")
    if content is not None:
      with open(path, "wb") as fh:
        fh.write(content if isinstance(content, bytes) else str(content).encode())
    with unittest.mock.patch.object(fu, "FCA11_FU_FILE", path):
      yield path


class _Fu(_Drive):
  """_Drive with the switch file, and the ECU accelerator flag (CS.fca11_acl_act) and a braking camera as inputs."""

  def __init__(self, sw=None, **kw):
    with _switch(sw):
      super().__init__(**kw)
    self.state = []                    # the law's own state after every frame
    self.alerts = []
    self.t0 = 0                        # _both: the first frame of the script, and per script row whether our level was on the wire
    self.raised: list[bool] = []
    law_update = self.b.update

    def update(cc, cs, frame, personality):
      cs.fca11_acl_act = self.acl
      if self.cam_brake:
        cs.fca11_cam_frame = (cs.fca11_now_nanos, _real_camera_frame(dec=20, cmd_act=1, alive=(frame // 2) % 16))
      out = law_update(cc, cs, frame, personality)
      b = self.b
      self.state.append((b._shape_acc, b._track_trim, b._cont_q_last, b._cont_q_bus, b._shape_sent_n, b._ss_engaged, b._ss_lvl,
                         b._sh_engaged, b._sh_lvl, b._eh_engaged, b._actuating, b._release_pending))
      self.alerts.append((b.brake_now, b.supervise_stop, b.stop_complete, b.hold_nag, b._nag_frames, b.fca11_unavailable))
      return out
    self.b.update = update

  def step(self, accel, v, *args, acl=False, cam_brake=False, **kw):
    self.acl, self.cam_brake = acl, cam_brake
    return super().step(accel, v, *args, **kw)

  @property
  def on_wire(self):
    return self.b.fu is not None and self.b.fu.engaged and self.b._dec_last_sent == self.b.fu.wire


def _stop(a=0.9, v0=3.0, ask0=-0.9, ask1=-0.40, gap=5.0, v_lead=0.0, lead=True, hold=60):
  """One ordinary stop: constant decel `a`, the planner easing its ask from ask0 to ask1, then its stopping ramp. The wheel
  speed the car layer reads reaches the standstill flag (0.104 m/s) and then 0. A list of _Fu.step keyword dicts."""
  rows, v = [], v0
  while v > 0.0:
    k = 1.0 - v / v0
    s = v * v / (2 * a)
    rows.append(dict(accel=ask0 + (ask1 - ask0) * k, v=v, a_ego=-a, standstill=v < 0.104,
                     lead=(gap + s, v_lead - v) if lead else None))
    v -= a * 0.01
  for k in range(hold):
    rows.append(dict(accel=max(-2.0, ask1 - 0.01 * k), v=0.0, a_ego=0.0, standstill=True, lead=(gap, v_lead) if lead else None))
  return rows


GO = [dict(accel=0.6, v=0.0, standstill=True, lead=None)] * 10 + [dict(accel=0.6, v=0.02 * k, a_ego=1.0, lead=None) for k in range(60)]


def _both(rows, sw=LEVEL, warm=100, **kw):
  """OFF and ON on the same rows, after `warm` frames of ordinary braking at 3 m/s"""
  off, on = _Fu(None, **kw), _Fu(sw, **kw)
  for d in (off, on):
    d.run(warm, -0.9, 3.0, a_ego=-0.9)
    d.t0 = d.f
    d.raised = []
    for r in rows:
      d.step(**r)
      d.raised.append(d.on_wire)
  return off, on


def _wire(d):
  return d.seq(d.t0)


class TestSwitch(unittest.TestCase):

  def test_contents(self):
    for text, want in ((None, 0), ("", 0), ("0", 0), ("off", 0), ("1", 16), ("on", 16), ("ON\n", 16), ("12", 12), ("15\n", 15),
                       (" 18 ", 18), ("11", 0), ("19", 0), ("30", 0), ("015", 0), ("1.5", 0), ("-15", 0), ("15 16", 0), ("true", 0),
                       (b"\xff\xfe", 0), ("\u00b2\u00b2".encode(), 0), ("15" + " " * 20, 0)):
      with _switch(text) as path:
        self.assertEqual(fu.fca11_fu_read_level(), want, text)
        self.assertEqual(fu.fca11_fu_read_level(path), want, text)
    with tempfile.TemporaryDirectory() as d:
      self.assertEqual(fu.fca11_fu_read_level(d), 0)            # a directory is not a level

  def test_shipped_off_and_the_path(self):
    self.assertEqual(fu.FCA11_FU_FILE, "/data/fca11_stop_firmup")
    with _switch(None):
      self.assertIsNone(_brake().fu)

  def test_only_on_the_continuous_law_and_read_once(self):
    with _switch(LEVEL) as path:
      b = _brake()
      self.assertEqual(b.fu.level_lsb, LEVEL)
      self.assertIsNone(_brake(aff=False).fu)
      self.assertIsNone(_brake(dyn=False).fu)
      self.assertIsNone(_brake(brake=False).fu)
      os.unlink(path)
      self.assertEqual(b.fu.level_lsb, LEVEL)                   # the running controller keeps what it read
      self.assertIsNone(_brake().fu)

  def test_a_log_failure_never_matters(self):
    with _switch(LEVEL), unittest.mock.patch.object(fu.carlog, "info", side_effect=RuntimeError):
      self.assertIsNotNone(_brake().fu)


class TestPins(unittest.TestCase):

  def test_constants_are_the_laws(self):
    self.assertEqual(fu.FCA11_FU_SEND_EVERY, fl.FCA11_SEND_EVERY)
    self.assertEqual(fu.FCA11_FU_ARM_V, fl.FCA11_EH_REARM_V_MPS)
    self.assertEqual(fu.FCA11_FU_LAW_MIN, fl.FCA11_FEEL_FIRST_LSB)
    self.assertLess(fu.FCA11_FU_LEVEL_MAX, fl.FCA11_HOLD_NAG_MIN_LSB)      # the hold countdown never counts our level
    self.assertLess(fu.FCA11_FU_LEVEL_MAX, fl.FCA11_CONT_CEIL_LSB)
    self.assertLessEqual(2 * fu.FCA11_FU_STEP_MAX, fl.HYUNDAI_FCA11_LONG_RATE_STEP)   # one lost frame stays inside the panda's gate
    self.assertEqual((fu.FCA11_FU_LEVEL_DEFAULT, fu.FCA11_FU_LEVEL_MIN, fu.FCA11_FU_LEVEL_MAX), (LEVEL, 12, CAP))


class TestOrdinaryStop(unittest.TestCase):

  def test_fires_once_and_is_firm_before_the_wheels_stop(self):
    for lead in (True, False):
      rows = _stop(lead=lead, hold=250)
      off, on = _both(rows + GO)
      a, b = _wire(off), _wire(on)
      self.assertEqual(on.b.fu.fired, 1)
      stop = next(i for i, r in enumerate(rows) if r["v"] <= 0.02) // 2          # the slot on which the wheels stop
      self.assertIn(a[stop - 5], (FLOOR, FLOOR + 1))             # today: the creep floor
      first = next(i for i, (x, y) in enumerate(zip(a, b, strict=True)) if y > x)
      full = next(i for i, y in enumerate(b) if i >= first and y == LEVEL)
      self.assertEqual(full - first, 5)                          # 6 sent frames: 0.12 s
      self.assertGreaterEqual((stop - full) * 0.02, 0.15)
      self.assertEqual(b[full:stop - 6], [LEVEL] * (stop - 6 - full))      # (the clamp's own rise starts at 0.08 m/s)
      self.assertLessEqual(rows[2 * first]["v"] / 0.9, 0.70)
      self.assertTrue(all(y >= x for x, y in zip(a, b, strict=True)))
      self.assertTrue(all(y - x <= STEP for i, (x, y) in enumerate(zip(b, b[1:], strict=False)) if on.raised[2 * i + 2]))
      last = max(i for i, (x, y) in enumerate(zip(a, b, strict=True)) if y != x)
      self.assertLess((last - stop) * 0.02, 0.35)                # the law's own rise has passed it
      self.assertEqual(a[last + 1:], b[last + 1:])               # the hold and the launch are today's
      self.assertEqual(max(b), 40)
      self.assertEqual((on.refused, on.unavailable), ([], []))

  def test_every_level_the_file_may_ask_for(self):
    for lvl in range(12, 19):
      _off, on = _both(_stop(), sw=lvl)
      self.assertEqual(max(y for y, r in zip(_wire(on), on.raised[::2], strict=True) if r), lvl)

  def test_off_is_today(self):
    rows = _stop() + GO
    ref, off = _Drive(), _Fu(None)
    for d in (ref, off):
      d.run(100, -0.9, 3.0, a_ego=-0.9)
      for r in rows:
        d.step(**r)
    self.assertEqual(ref.wire, off.wire)
    self.assertEqual(ref.gh, off.gh)


def _bad(**kw):
  """an ordinary stop with some fields forced on every row"""
  return [{**r, **kw} for r in _stop()]


class TestDoesNotFire(unittest.TestCase):

  def _none(self, rows, **kw):
    off, on = _both(rows, **kw)
    self.assertEqual(on.b.fu.fired, 0)
    self.assertEqual(off.wire, on.wire)

  def test_each_condition(self):
    for why, rows in (("the planner lets go before the last 0.7 s", _stop(ask0=-0.9, ask1=0.1, hold=0)),
                      ("it hardly wants the stop", [{**r, "accel": -0.15} for r in _stop(hold=0)]),
                      ("... and has no lead to stop for", [{**r, "accel": -0.28} for r in _stop(lead=False, hold=0)]),
                      ("the lead drives on", _stop(v_lead=1.0, hold=0)), ("a foot on the gas pedal", _bad(acl=True)),
                      ("hardly slowing", _bad(a_ego=-0.4)), ("not near a stop yet", [r for r in _stop() if r["v"] > 0.65]),
                      ("the lever", _bad(gear=N)), ("standing", _bad(standstill=True))):
      with self.subTest(why=why):
        self._none(rows)

  def test_a_lead_far_away_is_no_lead(self):
    rows = [{**r, "accel": -0.25} for r in _stop(gap=60.0)]
    self._none(rows)
    self.assertEqual(_both([{**r, "accel": -0.25} for r in _stop(gap=6.0)])[1].b.fu.fired, 1)

  def test_too_late_for_this_approach(self):
    """the planner makes up its mind below 0.30 m/s: a rise would come after the wheels have stopped"""
    self._none([{**r, "accel": -0.16 if r["v"] >= 0.29 else -0.5} for r in _stop(hold=0)])
    self.assertEqual(_both([{**r, "accel": -0.16 if r["v"] >= 0.45 else -0.5} for r in _stop(hold=0)])[1].b.fu.fired, 1)

  def test_three_frames_not_two(self):
    rows = _stop(hold=0)
    i = next(i for i, r in enumerate(rows) if r["v"] <= 0.55)
    for n, fired in ((1, 0), (2, 0), (3, 1)):
      on = _both([{**r, "accel": -0.5 if i <= k < i + n else -0.16} for k, r in enumerate(rows)])[1]
      self.assertEqual(on.b.fu.fired, fired, n)

  def test_not_under_the_standstill_flag_whatever_the_law_holds(self):
    for kw in (dict(), dict(sh=0), dict(clamp=False, sh=0)):
      self._none(_bad(standstill=True), **kw)

  def test_a_flickering_standstill_flag_starts_the_count_again(self):
    rows = _stop(hold=0)
    fire = _both(rows)[1].b.fu._fire["frame"] - 100
    on = _both([{**r, "standstill": k == fire - 1} for k, r in enumerate(rows)])[1]
    self.assertEqual(on.b.fu._fire["frame"] - 100, fire + 2)

  def test_not_on_a_car_openpilot_took_over_at_walking_pace(self):
    off, on = _Fu(None), _Fu(LEVEL)
    for d in (off, on):
      d.run(20, 0.0, 0.48, long_active=False)
      for r in _stop(v0=0.48, ask0=-0.5):
        d.step(**r)
    self.assertEqual(on.b.fu.fired, 0)
    self.assertEqual(off.wire, on.wire)


class TestHandBack(unittest.TestCase):
  """The event lands `at` frames after our level first went on the wire. From that frame on: OFF, frame for frame."""

  def _case(self, at, rest, sent_at=0):
    rows = _stop()
    probe = _both(rows)[1]
    k = probe.raised.index(True) + at
    v = rows[k]["v"]
    script = rows[:k] + [{**r, "v": r.get("v", v), "a_ego": r.get("a_ego", -0.9)} for r in rest]
    off, on = _both(script)
    f = on.t0 + k
    self.assertTrue(any(on.raised[:k]) or at == 0)
    self.assertEqual([w for w in off.wire if w[0] >= f + sent_at], [w for w in on.wire if w[0] >= f + sent_at])
    self.assertEqual(off.state[f + 2:], on.state[f + 2:])
    return on

  def test_the_driver_the_lever_and_the_planner(self):
    lead = (5.3, -0.4)
    for at in (1, 2, 3, 8, 15, 20):
      for name, r in (("gas", dict(gas=True, accel=-0.4, lead=lead)), ("brake", dict(brake=True, accel=-0.4, lead=lead)),
                      ("foot on the gas pedal", dict(acl=True, accel=-0.4, lead=lead)), ("lever", dict(gear=N, accel=-0.4, lead=lead)),
                      ("go", dict(accel=0.3, lead=lead)), ("let go", dict(accel=-0.02, lead=lead)),
                      ("camera", dict(cam_brake=True, accel=-0.4, lead=lead)), ("off", dict(long_active=False, accel=0.0, lead=lead)),
                      ("no camera frame", dict(cam_ok=False, accel=-0.4, lead=lead))):
        with self.subTest(name=name, at=at):
          on = self._case(at, [r] * 80)
          self.assertFalse(on.b.fu.active or on.on_wire)

  def test_the_log_says_who_ended_it(self):
    lead = (5.3, -0.4)
    for r, why in ((dict(gas=True), "driver"), (dict(brake=True), "driver"), (dict(acl=True), "driver"), (dict(gear=N), "lever or signal"),
                   (dict(accel=0.3), "go"), (dict(accel=-0.02), "go"), (dict(cam_brake=True), "veto"), (dict(cam_ok=False), "veto"),
                   (dict(long_active=False), "long off")):
      lines = []
      with unittest.mock.patch.object(fu.carlog, "info", side_effect=lines.append):
        self._case(8, [{**dict(accel=-0.4, lead=lead), **r}] * 30)
      ends = [x.rsplit("ended: ", 1)[1] for x in lines if "ended: " in x]
      self.assertEqual(ends, ["law", why], r)                     # _case's uninterrupted probe, then the stop with the event in it

  def test_the_planners_go_counts_even_if_the_car_layer_still_wants_brake(self):
    """_closing_demand may deepen the ask for a lead that closes in: that is the law's business, not a stop the planner makes"""
    rows = _stop()
    k = _both(rows)[1].raised.index(True) + 6
    off, on = _Fu(None), _Fu(LEVEL)
    for d in (off, on):
      closing = d.b._closing_demand
      d.b._closing_demand = lambda CS, ask, _c=closing: min(_c(CS, ask), -0.4)
      d.run(100, -0.9, 3.0, a_ego=-0.9)
      for r in rows[:k] + [{**rows[k], "accel": -0.02}] * 20:
        d.step(**r)
    self.assertEqual(on.b.fu.fired, 1)
    self.assertEqual([w for w in off.wire if w[0] >= 100 + k], [w for w in on.wire if w[0] >= 100 + k])

  def test_speeding_up_and_time(self):
    on = self._case(12, [dict(accel=-0.4, v=1.1, a_ego=0.3, lead=(5.0, -1.1))] * 60)
    self.assertFalse(on.b.fu.active)
    rows = _stop()
    k = _both(rows)[1].raised.index(True)
    off, on = _both(rows[:k + 1] + [{**rows[k], "a_ego": -0.1}] * 260)       # stuck rolling: 2 s, then today's law
    n = sum(on.raised)
    self.assertTrue(180 <= n <= 202, n)
    self.assertEqual([w for w in off.wire if w[0] > on.t0 + k + 204], [w for w in on.wire if w[0] > on.t0 + k + 204])

  def test_a_refused_frame(self):
    rows = _stop()
    k = _both(rows)[1].raised.index(True) + 6
    f = 100 + k + (k % 2)
    off, on = _both(rows, refuse=(f,))
    self.assertEqual(on.refused[0][0], f)
    self.assertFalse(any(on.raised[f - on.t0 + 3:]))
    self.assertEqual(len(on.refused), len(off.refused))          # it never adds one, and no wall is built
    self.assertEqual(on.unavailable, [])

  def test_a_refusal_around_the_firing(self):
    """One frame, or two in a row, refused from 14 frames before our first level to 8 after it, echoes 1-3 frames late, either send
    phase. The panda's refusal is known before it fires: it waits until our frames have been taken for its 3 frames, and the stop
    still gets its firm level. It is known after it fired (even before our first level went out): over for this approach, on that frame."""
    seen = set()
    for phase in (0, 1):
      rows = [dict(accel=-0.9, v=3.0, a_ego=-0.9)] * phase + _stop()
      k = _both(rows)[1].raised.index(True)
      for lat in (1, 2, 3):
        for f in range(100 + k - 14, 100 + k + 8, 2):
          for refuse in ((f,), (f, f + 2)):
            d, active, raised, streak = _Fu(LEVEL, lat=lat, refuse=refuse), [], [], []
            d.run(100, -0.9, 3.0, a_ego=-0.9)
            for r in rows:
              d.step(**r)
              active.append(d.b.fu.active)
              raised.append(d.on_wire)
              streak.append(d.b._refused_streak)
            known = f + lat - 100
            what = (phase, lat, refuse, k)
            self.assertEqual((tuple(x[0] for x in d.refused), d.b.fu.fired, d.unavailable), (refuse, 1, []), what)
            self.assertEqual(any(raised[known:]), not active[known - 1], what)
            fire = active.index(True)
            self.assertFalse(any(streak[fire - 2:fire + 1]), what)
            seen.add((active[known - 1], any(raised[:known])))
    self.assertEqual(seen, {(False, False), (True, False), (True, True)})    # all three orders came up

  def test_a_wire_rewritten_under_it(self):
    rows = _stop()
    k = _both(rows)[1].raised.index(True) + 7
    lines = []
    with unittest.mock.patch.object(fu.carlog, "info", side_effect=lines.append):
      d = _Fu(LEVEL)
      d.run(100, -0.9, 3.0, a_ego=-0.9)
      for i, r in enumerate(rows):
        if i == k:
          d.b._dec_last_sent = 5                                  # something else now owns the reference
        d.step(**r)
        if i >= k:
          self.assertFalse(d.on_wire and d.b.fu.active)
    self.assertIn("ended: wire", " ".join(lines))
    self.assertEqual(d.refused, [])


class TestTheLawNeverSeesIt(unittest.TestCase):

  def test_state_is_offs_on_every_frame(self):
    for kw in (dict(), dict(clamp=False, sh=0), dict(sh=0)):
      for lat in (1, 2, 3):
        off, on = _both(_stop() + GO + _stop(a=0.7) + GO, lat=lat, **kw)
        self.assertGreaterEqual(on.b.fu.fired, 2)
        self.assertEqual(off.state, on.state)


class TestFaults(unittest.TestCase):

  def test_every_entry_point(self):
    rows = _stop() + GO + _stop() + GO
    for name in ("_watch", "_level_sent", "_need"):
      off, on = _Fu(None), _Fu(LEVEL)
      k = _both(_stop())[1].raised.index(True) + 5
      for d in (off, on):
        d.run(100, -0.9, 3.0, a_ego=-0.9)
        for i, r in enumerate(rows):
          if d is on and i == k:
            setattr(d.b.fu, name, unittest.mock.Mock(side_effect=ValueError("x")))
          d.step(**r)
      with self.subTest(name=name):
        self.assertEqual([w for w in off.wire if w[0] >= 100 + k], [w for w in on.wire if w[0] >= 100 + k])
        self.assertEqual(off.state, on.state)
        self.assertTrue(on.b.fu.fault)
        self.assertEqual((on.b.fu.faults, on.b.fu.fired, on.refused), (1, 1, []))

  def test_an_unreadable_signal_is_a_hand_back(self):
    rows = _stop()
    k = _both(rows)[1].raised.index(True) + 4
    off, on = _both(rows[:k] + [{**rows[k], "a_ego": float("nan")}] * 20)
    self.assertFalse(on.b.fu.active or on.b.fu.fault)
    self.assertEqual([w[1] for w in off.wire[-8:]], [w[1] for w in on.wire[-8:]])

  def test_the_laws_own_exception_still_reaches_the_caller(self):
    d = _Fu(LEVEL)
    d.run(50, -0.9, 3.0, a_ego=-0.9)
    d.b._cont_level = unittest.mock.Mock(side_effect=ZeroDivisionError)
    d.f += d.f % 2
    with self.assertRaises(ZeroDivisionError):
      d.step(-0.9, 3.0, a_ego=-0.9)


class TestLevelScaling(unittest.TestCase):

  def test_a_firm_arrival_gets_less(self):
    top = {}
    for a in (0.6, 0.9, 1.1, 1.3, 1.6, 1.9):
      _off, on = _both(_stop(a=a, ask0=-1.4 if a > 1 else -0.9))
      top[a] = max([y for y, r in zip(_wire(on), on.raised[::2], strict=True) if r], default=0)
    self.assertEqual(top, {0.6: 16, 0.9: 16, 1.1: 15, 1.3: 14, 1.6: 11, 1.9: 11})


class TestAroundIt(unittest.TestCase):

  def test_the_pedal_and_the_alerts(self):
    off, on = _both(_stop(hold=400) + GO)
    raised = {on.t0 + i for i, r in enumerate(on.raised) if r}
    self.assertGreater(len(raised), 40)
    self.assertTrue(all(h for f, _l, h in on.gh if f in raised))
    self.assertEqual([g[2] for g in off.gh], [g[2] for g in on.gh])
    self.assertEqual(off.alerts, on.alerts)
    self.assertFalse(any(x[0] for x in on.alerts))

  def test_a_level_the_law_already_has_is_left_alone_until_it_eases(self):
    rows = [{**r, "accel": -2.6 if r["v"] > 0.62 else -0.4} for r in _stop(a=1.0, hold=0)]
    off, on = _both(rows)
    due = next(i for i, r in enumerate(rows) if r["v"] <= 0.70)
    self.assertGreaterEqual(_wire(off)[due // 2], LEVEL)          # when it first could, the law held more than ours
    first = on.raised.index(True)
    self.assertGreater(first, due + 4)
    self.assertLess(_wire(off)[first // 2], LEVEL)
    self.assertLess(on.b.fu._fire["law"], LEVEL)                  # and it did not fire (and start its clock) before that
    self.assertEqual(on.b.fu.fired, 1)

  def test_not_twice_on_one_approach(self):
    rows = _stop()
    k = _both(rows)[1].raised.index(True) + 4                    # still faster than 0.5 m/s
    self.assertGreater(rows[k]["v"], 0.5)
    for r in (dict(cam_ok=False), dict(accel=-0.02)):
      on = _both(rows[:k] + [{**rows[k], **r}] * 2 + rows[k + 2:])[1]
      self.assertEqual(on.b.fu.fired, 1 if "accel" in r else on.b.fu.fired)
      self.assertFalse(on.b.fu.fault)
    on = _both(rows, refuse=(100 + k + k % 2,))[1]
    self.assertEqual(on.b.fu.fired, 1)

  def test_once_per_approach_then_again_after_moving(self):
    crawl = [dict(accel=-0.5, v=0.45, a_ego=-0.9, lead=(5.0, -0.45))] * 100
    _off, on = _both(_stop(hold=20) + GO[:30] + crawl)
    self.assertEqual(on.b.fu.fired, 1)
    _off, on = _both(_stop(hold=20) + GO + _stop())
    self.assertEqual(on.b.fu.fired, 2)

  def test_not_twice_when_the_car_only_speeds_up_a_little(self):
    rows = _stop()
    k = _both(rows)[1].raised.index(True) + 4
    for top, fired in ((0.95, 1), (1.10, 2)):
      up = [rows[k]["v"] + 0.01 * i for i in range(1, 200) if rows[k]["v"] + 0.01 * i <= top]
      script = rows[:k] + [dict(accel=-0.4, v=v, a_ego=0.5, lead=(5.0, -v)) for v in up] + \
        [{**r, "accel": -0.4} for r in _stop(v0=top)]
      on = _both(script)[1]
      self.assertEqual(on.b.fu.fired, fired, top)

  def test_a_failing_log_line_changes_nothing(self):
    rows = _stop() + GO + _stop()
    on = _both(rows)[1]
    with unittest.mock.patch.object(fu.carlog, "info", side_effect=RuntimeError):
      mute = _both(rows)[1]
    self.assertEqual((on.wire, on.state), (mute.wire, mute.state))
    self.assertEqual((mute.b.fu.fired, mute.b.fu.faults), (2, 0))

  def test_one_line_per_firm_up(self):
    lines = []
    with unittest.mock.patch.object(fu.carlog, "info", side_effect=lines.append):
      _both(_stop() + GO + _stop() + GO)
    lines = [x for x in lines if "ended" in x]
    self.assertEqual(len(lines), 2)
    self.assertIn("level 7 -> 16 of 16.0", lines[0])
    self.assertIn("ended: law", lines[0])


class TestPanda(unittest.TestCase):

  def test_late_echoes_and_lost_frames(self):
    rows = _stop()
    k = _both(rows)[1].raised.index(True)
    for lat in (1, 2, 3):
      _off, on = _both(rows, lat=lat)
      self.assertEqual((on.refused, on.unavailable), ([], []))
    # a host frame lost on its way: the panda never saw it, so its reference is one of ours older. +2 leaves the next one inside
    for f in range(100 + k, 100 + k + 14):
      d = _Fu(LEVEL)
      assert d.p is not None
      judge = d.p.judge
      with unittest.mock.patch.object(d.p, "judge", side_effect=lambda frame, *a, _f=f, _j=judge: frame == _f or _j(frame, *a)):
        d.run(100, -0.9, 3.0, a_ego=-0.9)
        for r in rows:
          d.step(**r)
          if d.f > 100 + k + 16:
            break
      self.assertEqual(d.refused, [], f)


# ---------------------------------------------------------------------------------------------------------------------
def _gen(rng):
  """random traffic: approaches (some abandoned), crawls, holds, launches, driver inputs, flag flickers"""
  rows, v = [], 3.0
  for _ in range(6):
    a = rng.uniform(0.4, 1.8)
    lead = rng.random() < 0.7
    vl = rng.choice((0.0, 0.0, 0.3, 1.0))
    ask1 = rng.uniform(-0.7, 0.05)
    part = _stop(a=a, v0=max(v, 0.6), ask0=-rng.uniform(0.5, 1.5), ask1=ask1, v_lead=vl, lead=lead, hold=rng.randrange(10, 90))
    if rng.random() < 0.4:                                       # abandoned: the planner or the driver goes on
      cut = rng.randrange(len(part) // 2, len(part))
      part = part[:cut] + [{**part[cut], "accel": rng.uniform(-0.1, 0.8)}] * rng.randrange(1, 40)
    for r in part:
      r = dict(r)
      x = rng.random()
      if x < 0.004:
        r["gas"] = True
      elif x < 0.006:
        r["brake"] = True
      elif x < 0.012:
        r["acl"] = True
      elif x < 0.015:
        r["standstill"] = not r.get("standstill", False)
      elif x < 0.017:
        r["accel"] = 0.2
      elif x < 0.019:
        r["cam_ok"] = False
      rows.append(r)
    if rows[-1]["v"] < 0.5 and rng.random() < 0.8:
      rows += GO
    v = rng.uniform(0.6, 3.0)
    rows += [dict(accel=-0.3, v=v, a_ego=-0.3)] * rng.randrange(1, 30)
  return rows


def _check(rows, mod=None, lat=1):
  """the design as rules on (inputs, OFF wire, ON wire); returns the violations"""
  off, on = _Fu(None, lat=lat), _Fu(LEVEL, lat=lat)
  if mod is not None:
    with _switch(LEVEL):
      on.b.fu = mod.fca11_stop_firmup(True, fl.fca11_cont_brake_need, fu.FCA11_FU_FILE)
  for d in (off, on):
    for r in rows:
      d.step(**r)
  bad = []
  a, b = off.seq(), on.seq()
  prev, fast, since = 0, False, 0
  for i, (x, y) in enumerate(zip(a, b, strict=True)):
    r0, r = rows[max(0, 2 * i - 1)], rows[2 * i]
    fast = fast or r0["v"] >= 0.5 or r["v"] >= 0.5
    if y < x:
      bad.append((i, "P1 less brake than OFF", x, y))
    if y > x:
      since += 1
      if any(q.get("gas") or q.get("brake") or q.get("acl") or q["accel"] >= -0.03 for q in (r, r0)):
        bad.append((i, "P2 on the wire on a driver or go frame", x, y))
      if y > prev + STEP or y > CAP:
        bad.append((i, "P3 rose too fast or too high", prev, y))
      if x < 4 and not r.get("standstill"):
        bad.append((i, "P4 without the law's own brake", x, y))
      if prev <= x and r["v"] > 0.80:
        bad.append((i, "P5 started above 0.8 m/s", r["v"], y))
      if since * 0.02 > 2.1:
        bad.append((i, "P6 longer than 2 s", x, y))
      if y > 11 and r.get("a_ego", 0.0) < -1.7:
        bad.append((i, "P7 the full level on a car already stopping hard", r["a_ego"], y))
    else:
      since = 0
    prev = y
  if off.state != on.state:
    bad.append((None, "P8 the law saw it", 0, 0))
  if on.refused != off.refused:
    bad.append((None, "P9 the panda refused a frame OFF does not send", off.refused[:3], on.refused[:3]))
  return bad, on.b.fu.fired


def _broken(old, new):
  """a copy of the module with one piece changed"""
  src = inspect.getsource(fu)
  assert src.count(old) == 1, old
  mod = type(fu)("broken_stop_firmup")
  exec(compile(src.replace(old, new), "<broken>", "exec"), mod.__dict__)
  return mod


class TestProperty(unittest.TestCase):

  def test_random_traffic(self):
    n = 0
    for seed in range(40):
      bad, fired = _check(_gen(random.Random(seed)), lat=1 + seed % 3)
      self.assertEqual(bad[:4], [], seed)
      n += fired
    self.assertGreater(n, 35, "the generator must exercise the firm-up")

  def _hits(self, tag, old, new):
    mod = _broken(old, new)
    hits = [b for s in range(12) for b in _check(_gen(random.Random(s)), mod)[0]]
    self.assertTrue(any(b[1].startswith(tag) for b in hits), hits[:3])

  def test_positive_controls(self):
    for tag, old, new in (
        ("P1", "return max(dec, int(self.wire)) if (on_wire and self.active) else dec", "return 0"),
        ("P2", "    if driver or out.gearShifter", "    if out.gearShifter"),
        ("P2", "if ask >= FCA11_FU_GO_ASK or not self._need(max(0.0, -accel), max(0.0, v)) > 0.0:", "if False:"),
        ("P3", "self._step_lsb = min(float(FCA11_FU_STEP_MAX), max((target - law_lsb) / FCA11_FU_RAMP_SENT, 0.25))", "self._step_lsb = 8.0"),
        ("P5", "FCA11_FU_V_MAX = 0.80", "FCA11_FU_V_MAX = 2.0; _X = 0"),
        ("P7", "- FCA11_FU_FIRM_LSB_PER_A * max(0.0, a - FCA11_FU_FIRM_A)", "- 0.0"),
        ("P8", "      law._dec_last_sent = int(self.off_sent)", "      pass")):
      with self.subTest(tag=tag, old=old):
        if tag == "P3":
          new_mod_old = "int(law._dec_last_sent) + FCA11_FU_STEP_MAX, FCA11_FU_LEVEL_MAX)"
          src = inspect.getsource(fu)
          assert src.count(new_mod_old) == 1
          mod = type(fu)("broken_stop_firmup")
          exec(compile(src.replace(old, new).replace(new_mod_old, "99)"), "<broken>", "exec"), mod.__dict__)
          hits = [b for s in range(6) for b in _check(_gen(random.Random(s)), mod)[0]]
          self.assertTrue(any(b[1].startswith(tag) for b in hits), hits[:3])
        else:
          self._hits(tag, old, new)


class TestRealApproach(unittest.TestCase):
  """(m) the logged inputs of route 1ed 2:15.61 (build 43031bf98e): the stop came at level 7 and the car rolled 0.19 m."""

  def _run(self, sw):
    d = _Fu(sw)
    for r in V.ROWS:
      t, v, a, sst, ask, dr, vr = r
      d.step(ask, v, a_ego=a, standstill=bool(sst), lead=(dr, vr) if dr > 0 else None)
    return d

  def test_off_is_the_car_and_on_is_firm_in_time(self):
    off, on = self._run(None), self._run(LEVEL)
    n = len(V.LEVELS)
    got = off.seq()
    miss = [(i, x, y) for i, (x, y) in enumerate(zip(V.LEVELS, got, strict=True)) if i >= V.WARM and x != y]
    self.assertEqual(miss, [])                                   # the last meter and the hold: the levels the car sent
    self.assertEqual(on.b.fu.fired, 1)
    b = on.seq()
    full = b.index(LEVEL)
    self.assertGreaterEqual((V.STOP_SLOT - full) * 0.02, 0.15)
    self.assertEqual(got[V.STOP_SLOT], FLOOR)
    self.assertEqual(got[n - 1], b[n - 1])
    self.assertTrue(math.isclose(V.ROWS[0][0], 0.0, abs_tol=0.02))


if __name__ == "__main__":
  unittest.main()
