"""
Tests for the fork's cap on accelerating toward a lead (sunnypilot/fork/no_close.py, param NoCloseOnLead).

Owner's note after the 2026-11-01 drive: "it still accelerates towards a car that comes into its view to try and get TO
the follow distance, it never needs to do that." Since 2026-12-30 (route 20c) it may, gently, while the gap is wider than 1.5 s:
``TestClosingAWideGap``. The classes above it give no dRel, so they are the strict rule alone.
"""
import math
from unittest import mock

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.fork import no_close as nc


class FakeParams:
  def __init__(self, enabled=True, unknown=False):
    self.enabled = enabled
    self.unknown = unknown

  def get_bool(self, key):
    assert key == nc.PARAM
    if self.unknown:
      raise KeyError(key)
    return self.enabled


class TestCapNoClose(OpenpilotTestCase):
  def test_closing_lead_caps_positive_ask_to_zero(self):
    for a in (0.1, 0.5, 1.2):
      with self.subTest(accel=a):
        self.assertEqual(nc.cap_no_close(a, 25., True, 22., closing=True), 0.)

  def test_never_deepens_a_brake(self):
    for a in (-0.2, -1.5, -3.0):
      with self.subTest(accel=a):
        self.assertEqual(nc.cap_no_close(a, 25., True, 22., closing=True), a)

  def test_matched_or_opening_gap_untouched(self):
    self.assertEqual(nc.cap_no_close(0.8, 25., True, 25., closing=False), 0.8)
    self.assertEqual(nc.cap_no_close(0.8, 25., True, 28., closing=False), 0.8)

  def test_no_lead_is_inert(self):
    self.assertEqual(nc.cap_no_close(0.8, 25., False, 22., closing=True), 0.8)

  def test_disabled_is_inert(self):
    self.assertEqual(nc.cap_no_close(0.8, 25., True, 22., closing=True, enabled=False), 0.8)

  def test_unusable_lead_speed_is_inert(self):
    for v in (None, float("nan"), -5.):
      with self.subTest(v_lead=v):
        self.assertEqual(nc.cap_no_close(0.8, 25., True, v, closing=True), 0.8)


class TestNoCloseCap(OpenpilotTestCase):
  def test_disabled_is_inert(self):
    c = nc.NoCloseCap(params=FakeParams(enabled=False))
    for _ in range(20):
      self.assertEqual(c.update(0.9, 25., True, 20.), 0.9)

  def test_stale_libparams_is_inert(self):
    c = nc.NoCloseCap(params=FakeParams(unknown=True))
    self.assertEqual(c.update(0.9, 25., True, 20.), 0.9)

  def test_full_cap_at_or_past_enter(self):
    for v_rel in (nc.ENTER, nc.ENTER + 0.01, 1.5, 5.):
      with self.subTest(v_rel=v_rel):
        c = nc.NoCloseCap(params=FakeParams())
        self.assertEqual(c.update(0.9, 25., True, 25. - v_rel), 0.)

  def test_no_cap_at_or_below_exit(self):
    # 2026-11-04: at speed EXIT is -0.5 (a lead pulling away); a MATCHED lead (0.) is now fully capped
    for v_rel in (nc.EXIT, nc.EXIT - 0.01, -2.):
      with self.subTest(v_rel=v_rel):
        c = nc.NoCloseCap(params=FakeParams())
        for _ in range(5):
          self.assertEqual(c.update(0.9, 25., True, 25. - v_rel), 0.9)
        self.assertFalse(c.closing)

  def test_linear_inside_the_band(self):
    mid = (nc.ENTER + nc.EXIT) / 2.
    c = nc.NoCloseCap(params=FakeParams())
    self.assertAlmostEqual(c.update(0.8, 25., True, 25. - mid), 0.4, places=6)
    self.assertTrue(c.closing)

  def test_release_needs_the_dwell(self):
    """Full cap, then the gap matches: ONE frame below EXIT stays capped; RELEASE_DWELL_S of it releases fully."""
    c = nc.NoCloseCap(params=FakeParams())
    self.assertEqual(c.update(0.9, 25., True, 21.), 0.)
    n = int(round(nc.RELEASE_DWELL_S / c.dt))
    outs = [c.update(0.9, 25., True, 25. - nc.EXIT + 0.01) for _ in range(n)]
    self.assertEqual(outs[0], 0.)    # ONE matched frame does not release
    self.assertEqual(outs[-2], 0.)   # the capped frame is still in the window...
    self.assertEqual(outs[-1], 0.9)  # ...and ages out after exactly RELEASE_DWELL_S below EXIT (as the old dwell)
    self.assertFalse(c.closing)

  def test_tighten_is_immediate(self):
    """Pulling throttle while closing must never be delayed: the first frame at/past ENTER is fully capped, even
    straight after a long uncapped stretch, and every rise of the closing speed lowers the output on that frame."""
    c = nc.NoCloseCap(params=FakeParams())
    for _ in range(50):
      self.assertEqual(c.update(0.9, 25., True, 25. - nc.EXIT), 0.9)   # lead pulling away: uncapped
    self.assertEqual(c.update(0.9, 25., True, 25. - nc.ENTER), 0.)
    c = nc.NoCloseCap(params=FakeParams())
    prev = c.update(0.9, 25., True, 25. - nc.EXIT)
    for v_rel in np.linspace(nc.EXIT + 0.02, nc.ENTER, 10):
      out = c.update(0.9, 25., True, 25. - v_rel)
      self.assertAlmostEqual(out, 0.9 * nc.no_close_factor(v_rel), places=9)  # no lag: exactly the raw factor
      self.assertLess(out, prev)
      prev = out

  def test_negative_or_zero_ask_untouched(self):
    """Coast/brake passes through bit-for-bit in every state: closing, inside the band, held by the dwell."""
    c = nc.NoCloseCap(params=FakeParams())
    for v_rel in (3., 0.5, 0.4, 0.1, 0.1, 0.1, -1.):
      for a in (0., -0.01, -0.7, -3.5):
        self.assertEqual(c.update(a, 25., True, 25. - v_rel), a)

  def test_continuity_for_smooth_closing_speed(self):
    """The route-191 cliff: a smoothly rising closing speed may not drop the ask by more than accel*dv/(ENTER-EXIT)
    per frame (no binary step anywhere), and a smoothly falling one may only bring throttle back after the dwell."""
    c = nc.NoCloseCap(dt=0.05, params=FakeParams())
    a = 0.4
    dv = 0.02   # m/s per 50 ms frame = 0.4 m/s^2 of relative decel - a brisk but ordinary closure
    bound = a * dv / (nc.ENTER - nc.EXIT) + 1e-9
    v_rels = list(np.arange(-1.0, 1.2, dv)) + list(np.arange(1.2, -1.0, -dv))
    out = [c.update(a, 20., True, 20. - v) for v in v_rels]
    falls = [p - q for p, q in zip(out, out[1:])]
    self.assertLessEqual(max(falls), bound)
    self.assertEqual(min(out), 0.)          # still reaches the full cap
    self.assertEqual(out[-1], a)            # and fully releases
    rises = [q - p for p, q in zip(out, out[1:])]
    self.assertLessEqual(max(rises), bound)  # release is continuous too (the dwell shifts it, it doesn't step it)

  def test_unusable_lead_speed_frame_does_not_release(self):
    c = nc.NoCloseCap(params=FakeParams())
    self.assertEqual(c.update(0.9, 25., True, 21.), 0.)
    self.assertEqual(c.update(0.9, 25., True, -5.), 0.9)   # unusable frame: inert for that frame (as before)...
    self.assertEqual(c.update(0.9, 25., True, 25.), 0.)    # ...but it did not flush the dwell window

  def test_lead_disappearing_releases(self):
    c = nc.NoCloseCap(params=FakeParams())
    self.assertEqual(c.update(0.9, 25., True, 20.), 0.)
    self.assertFalse(c.closing is False and False)  # state must reset below
    self.assertEqual(c.update(0.9, 25., False, 20.), 0.9)
    self.assertFalse(c.closing)

  def test_zero_speed_leads_do_not_read_as_closing_at_standstill(self):
    # ego stopped behind a stopped lead: v_rel = 0, no cap
    c = nc.NoCloseCap(params=FakeParams())
    self.assertEqual(c.update(1.0, 0., True, 0.), 1.0)

  def test_param_is_reread(self):
    p = FakeParams(enabled=False)
    c = nc.NoCloseCap(params=p)
    self.assertEqual(c.update(0.9, 25., True, 20.), 0.9)
    p.enabled = True
    out = [c.update(0.9, 25., True, 20.) for _ in range(int(1. / c.dt) + 1)]
    self.assertEqual(out[-1], 0.)


class TestClosingAWideGap(OpenpilotTestCase):
  """More than 1.5 s behind a lead: at most 0.4 m/s^2 toward it. The numbers are written out here on purpose: a test that reads
  them from the module moves with a wrong one."""
  V = 25.   # m/s: 1.5 s is 37.5 m, 2 s is 50 m

  def _run(self, gap_s, closing, n=40, accel=0.9, v=None, a_lead=0.):
    """n frames behind a lead that starts gap_s ahead and is closed on at `closing` m/s; everything it says is true"""
    v = self.V if v is None else v
    c = nc.NoCloseCap(params=FakeParams())
    d = gap_s * v
    out = []
    for _ in range(n):
      out.append(c.update(accel, v, True, v - closing, d, -closing, a_lead))
      d -= closing * c.dt
    return c, out

  def test_strict_at_or_inside_the_gap(self):
    for gap_s in (0.4, 1.0, 1.5):
      for closing in (0., 0.5, 1.5, 4.):
        with self.subTest(gap_s=gap_s, closing=closing):
          self.assertEqual(max(self._run(gap_s, closing)[1]), 0.)

  def test_gentle_beyond_it(self):
    for closing in (0., 0.5, 0.9):
      with self.subTest(closing=closing):
        self.assertEqual(set(self._run(3., closing, accel=0.9)[1]), {0.4})
        self.assertEqual(set(self._run(3., closing, accel=0.25)[1]), {0.25})   # a smaller ask is not cut at all

  def test_fades_in_between_1_5_and_2_s(self):
    asks = [self._run(g, 0., n=1)[1][0] for g in np.arange(1.4, 2.2, 0.01)]
    self.assertAlmostEqual(self._run(1.75, 0.)[1][-1], 0.2, places=6)
    self.assertAlmostEqual(self._run(1.6, 0.)[1][-1], 0.08, places=6)
    self.assertAlmostEqual(self._run(2.0, 0.)[1][-1], 0.4, places=6)
    self.assertGreaterEqual(min(np.diff(asks)), 0.)
    self.assertLess(max(np.diff(asks)), 0.01)                                   # 0.01 s of gap never moves the ask by a step

  def test_no_throttle_while_closing_fast(self):
    """The old complaint: a much slower lead, or one whose gap shrinks while its vRel reads matched, gets no throttle at any gap."""
    for gap_s in (2.5, 4., 6.):
      with self.subTest(gap_s=gap_s):
        self.assertEqual(max(self._run(gap_s, 2.)[1]), 0.)
        self.assertEqual(max(self._run(gap_s, 6.)[1]), 0.)
    self.assertAlmostEqual(self._run(4., 1.5)[1][-1], 0.2, places=3)            # and it fades, from 1 m/s
    c, d, out = nc.NoCloseCap(params=FakeParams()), 100., []
    for _ in range(120):
      out.append(c.update(0.9, self.V, True, self.V + 0.3, d, 0.3, 0.))         # vision says the lead pulls away...
      d -= 2.5 * c.dt                                                           # ...while the gap shrinks 2.5 m/s
    self.assertGreater(d, 3. * self.V)
    self.assertEqual(max(out[60:]), 0.)

  def test_no_throttle_toward_a_lead_that_slows(self):
    """It is about to be nearer by itself, and the brake would come a second later."""
    for a_lead in (-0.3, -1., -4.):
      with self.subTest(a_lead=a_lead):
        self.assertEqual(max(self._run(3., 0.5, a_lead=a_lead)[1]), 0.)
    self.assertAlmostEqual(self._run(3., 0.5, a_lead=-0.15)[1][-1], 0.2, places=6)
    self.assertEqual(self._run(3., 0.5, a_lead=1.)[1][-1], 0.4)                 # and no more than that for one that speeds up
    c, _ = self._run(3., 0.)
    self.assertEqual(c.update(0.9, self.V, True, self.V, 75., 0., -0.3), 0.)    # off on the frame it starts to

  def test_a_lead_that_pulls_away_is_followed_as_before(self):
    for gap_s in (1.2, 3.):
      with self.subTest(gap_s=gap_s):
        self.assertEqual(self._run(gap_s, -1.5)[1][-1], 0.9)                    # full ask: the permission never lowers it

  def test_without_a_distance_the_strict_rule_alone(self):
    for d_rel, a_lead in ((None, 0.), (math.nan, 0.), (-1., 0.), (75., None), (75., math.nan)):
      with self.subTest(d_rel=d_rel, a_lead=a_lead):
        c = nc.NoCloseCap(params=FakeParams())
        self.assertEqual([c.update(0.9, self.V, True, self.V, d_rel, 0., a_lead) for _ in range(40)], [0.] * 40)
        c, _ = self._run(3., 0.)
        self.assertEqual(c.gap_accel, 0.4)
        self.assertEqual(c.update(0.9, self.V, True, self.V, d_rel, 0., a_lead), 0.)   # and at once when it is lost on the way

  def test_a_dropout_is_bridged_and_then_the_lead_is_gone(self):
    """radarState gives zeros without a lead (what the planner hands on). For up to 0.5 s nothing changes, so the throttle neither drops
    nor jumps; after that there is no lead, as before."""
    for gap_s, a_lead, held in ((3., 0., 0.4), (3., -0.15, 0.2), (3., -1., 0.), (1.2, 0., 0.)):
      with self.subTest(gap_s=gap_s, a_lead=a_lead):
        c, _ = self._run(gap_s, 0., a_lead=a_lead)
        np.testing.assert_allclose([c.update(0.9, self.V, False, 0., 0., 0., 0.) for _ in range(10)], [held] * 10, atol=1e-9)
        self.assertEqual(c.update(0.9, self.V, False, 0., 0., 0., 0.), 0.9)
        self.assertEqual((c.gap_accel, c.factor), (0., 1.))

  def test_switched_on_in_the_middle_of_a_dropout(self):
    p = FakeParams(enabled=False)
    c = nc.NoCloseCap(params=p)
    for _ in range(38):
      c.update(0.9, self.V, True, self.V, 75., 0., 0.)
    p.enabled = True                                                            # read again on frame 40, two frames into the dropout
    self.assertEqual([c.update(0.9, self.V, False, 0., 0., 0., 0.) for _ in range(6)], [0.9, 0.9, 0., 0., 0., 0.])

  def test_a_car_that_cuts_in_counts_at_once(self):
    """The closing filter does not believe a jump of 45 m for half a second; the gap is read from dRel, so the cap does."""
    c, out = self._run(3., 0.)
    self.assertEqual(out[-1], 0.4)
    near = [c.update(0.9, self.V, True, self.V, 30., 0., 0.) for _ in range(5)]
    self.assertGreater(c.lead_filter.x[0], 70.)                                 # the filter still holds the old gap
    self.assertEqual(near, [0.] * 5)

  def test_less_at_once_more_after_half_a_second(self):
    c, _ = self._run(3., 0.)
    raw = []
    for d in (40., 75., *[75.] * 14):                                           # one nearer frame (1.6 s), then as before
      raw.append(c.update(0.9, self.V, True, self.V, d, 0., 0.))
    self.assertAlmostEqual(raw[0], 0.08, places=6)
    self.assertAlmostEqual(raw[9], 0.08, places=6)                              # held for 10 frames in all
    self.assertEqual(raw[10], 0.4)

  def test_a_farther_car_for_a_few_frames_gives_nothing(self):
    """Vision switching between the lead (1.2 s) and the car ahead of it (3 s), up to 9 frames at a time."""
    c, _ = self._run(1.2, 0.)
    far = [c.update(0.9, self.V, True, self.V, 75. if i % 10 else 30., 0., 0.) for i in range(100)]
    self.assertEqual(max(far), 0.)

  def test_a_new_lead_starts_afresh(self):
    c, _ = self._run(1.2, 0.)
    for _ in range(11):
      c.update(0.9, self.V, False, 0., 0., 0., 0.)                              # gone for good
    self.assertEqual(c.update(0.9, self.V, True, self.V, 75., 0., 0.), 0.4)     # the old one's 1.2 s says nothing about this one

  def test_launch_band_unchanged(self):
    self.assertEqual(max(self._run(4., 0.7, v=2.9)[1]), 0.)                     # 0.7 m/s of closing caps a launch, however far the lead
    self.assertAlmostEqual(self._run(4., 0.9, v=4., n=1)[1][0], 0.2, places=6)  # half way to 5 m/s: half of it
    c = nc.NoCloseCap(params=FakeParams())
    self.assertEqual([c.update(1.0, 0., True, 0., 5., 0., 0.) for _ in range(20)], [1.0] * 20)   # standing behind a standing car: no time gap

  def test_a_gap_hovering_at_the_limit_cannot_flutter(self):
    """A matched lead right at 1.5..1.8 s with vision's noise: the time gap jumps 0.13 s from frame to frame at p99 (measured on
    routes 1f3, 1f8, 1f9 and 20c), which is 0.9 m of noise per frame at this speed; aLeadK wanders by 0.07 around zero, 0.024 per frame."""
    rng = np.random.default_rng(3)
    for gap_s in (1.5, 1.6, 1.8):
      with self.subTest(gap_s=gap_s):
        c, a_lead, out = nc.NoCloseCap(params=FakeParams()), 0., []
        for _ in range(600):
          a_lead = .946 * a_lead + rng.normal(0., .024)
          out.append(c.update(0.4, self.V, True, self.V + rng.normal(0., .5), gap_s * self.V + rng.normal(0., .9), rng.normal(0., .5), a_lead))
        self.assertLess(max(np.abs(np.diff(out[20:]))), 0.1)
        self.assertLess(np.mean(np.abs(np.diff(out[20:])) > 0.05), 0.02)

  def test_logged_factor_is_what_was_applied(self):
    c, _ = self._run(3., 0., accel=0.8)
    self.assertAlmostEqual(c.factor, 0.5, places=9)
    self.assertEqual((c.raw_factor, c.closing), (0., True))                     # above rawFactor: the gap was being closed
    c, _ = self._run(3., 0., accel=0.3)
    self.assertEqual((c.factor, c.closing), (1., False))                        # nothing was cut

  def test_against_the_strict_rule_on_anything_vision_can_say(self):
    """In lock step with the strict rule alone, on random leads: jumps, dropouts, noise, missing and impossible values, braking and
    throttle. Never less than it, never more than 0.4 where it gives more, nothing more at or inside 1.5 s or toward a lead that
    slows, and a zero or negative ask comes back as the same object."""
    rng = np.random.default_rng(20261230)
    more = 0
    for _ in range(60):
      new, old = nc.NoCloseCap(params=FakeParams()), nc.NoCloseCap(params=FakeParams())
      v, d, closing, a_true = rng.uniform(0., 35.), rng.uniform(3., 120.), rng.normal(0., 1.5), rng.choice([.3, 0., -.1, -.25, -1.])
      for _ in range(150):
        closing = float(np.clip(closing + rng.normal(0., .1), -4., 5.))
        d = max(1., d - closing * new.dt + (rng.uniform(-40., 40.) if rng.random() < .01 else 0.))
        present = rng.random() > .05
        d_rel = [d + rng.normal(0., .02 * d), math.nan, None][rng.choice(3, p=[.98, .01, .01])] if present else 0.
        v_lead = [v - closing + rng.normal(0., .5), math.nan, -5.][rng.choice(3, p=[.98, .01, .01])] if present else 0.
        a_lead = [a_true + rng.normal(0., .03), rng.uniform(-3., 1.), math.nan, None][rng.choice(4, p=[.97, .01, .01, .01])] if present else 0.
        accel = float(rng.choice([rng.uniform(-3., 0.), 0., rng.uniform(0., 2.)]))
        args = (accel, v, present, v_lead, d_rel, v_lead - v, a_lead)
        with mock.patch.object(nc, 'GAP_ACCEL', 0.):
          strict = old.update(*args)
        out = new.update(*args)
        if accel <= 0.:
          self.assertIs(out, accel)
          continue
        self.assertGreaterEqual(out, strict)
        self.assertLessEqual(out, accel)
        if out > strict:
          more += 1
          self.assertLessEqual(out, 0.4 + 1e-12)
          self.assertTrue(v > 3. and (not present or (d_rel is not None and d_rel > 1.5 * v and a_lead is not None and a_lead > -0.3)))
          self.assertLess(new.closing_speed, 2.)
    self.assertGreater(more, 300)   # it did act


class TestWiring(OpenpilotTestCase):
  """The cap must run on the FINAL ask, after the candidate min(), or a candidate could raise it back."""

  def test_applied_after_candidate_min(self):
    import inspect
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    src = inspect.getsource(LongitudinalPlanner.update)
    i_min = src.index("min(candidates")
    i_cap = src.index("self.no_close.update")
    self.assertGreater(i_cap, i_min)


def test_lead_hovering_at_the_threshold_cannot_square_wave():
  """Route 191: 6 blips per engaged minute, the ask flipping 0.400 <-> 0.000 - a lead sitting at the release threshold."""
  c = nc.NoCloseCap(dt=0.05, params=FakeParams(enabled=True))
  c.enabled = True
  out = []
  for i in range(200):
    v_rel = 0.62 if i % 4 == 0 else 0.22          # radar noise straddling the old 0.3/0.1 band
    out.append(c.update(0.4, 20., True, 20. - v_rel))
  flips = sum(1 for a, b in zip(out, out[1:]) if abs(a - b) > 0.1)
  assert flips <= 2, f"pedal command flipped {flips} times in 10 s"
