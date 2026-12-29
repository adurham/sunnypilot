"""
Fork: personality-dependent set-speed easing (adurham/sunnypilot).

Why this exists (car-features/drive-133-134-report.md §A, routes 00000133 / 00000134)
---------------------------------------------------------------------------------------
Raising the set speed (+10 mph press, Speed Limit Assist raising the limit, a long-press-down that sets the current
speed, an SCC curve target releasing, a lead pulling away) makes the planner chase the new speed at once. The cruise
candidate in ``longitudinal_planner.get_cruise_accel`` is ``clip(v_cruise - v_ego, A_CRUISE_MIN, max_accel)``: a P term
on the speed error (gain 1/s) with a personality-INDEPENDENT ceiling (``A_CRUISE_MAX_VALS`` 1.6/1.2/0.8/0.6 at
0/10/25/40 m/s; ``ACCEL_MAX`` = 2.0 in e2e). Any error over ~1 m/s asks for the ceiling, held flat until the car is
within ~1 m/s of the target (134 @157: 40 -> 80 mph, request 1.0-1.2 m/s^2, pedal at its 0.35 cap for ~20 s).
``LongitudinalPersonality`` only changes the MPC follow gap / jerk weights, so it does not change this at all. The
owner: "just because I raised max speed 10 mph doesn't mean I need to be going that speed right away; it's robotic".

The same asymmetry, downwards, is the ping-pong the owner then complained about: LOWERING the set speed passed the
reduced target straight through, so a single 5 mph DOWN press snapped the cruise error to -2.24 m/s (clipped, and
jerk-limited, to ``A_CRUISE_MIN`` = -1.2 m/s^2 and held): a real, hard deceleration where the owner asked for engine
braking. Owner: "we need to not immediately jump to braking when the max/set speed drops 5 or less mph / we can
likely just engine brake to slow down enough for that / and we still accelerate a bit too quickly when cruising and
bumping the max speed up 5 mph / remember I adjust max/set speed in 5mph increments". Both halves are addressed
here, and both are expressed in terms of the car's own physics / the owner's increment rather than a magic number.

Setting (2026-12-29, FORK.md row 225)
-------------------------------------
sunnypilot's Custom ACC Speed Increments, and no switch of the fork's own: the easing runs while the increments are on and a short
press moves the set speed by more than 1 (``presses_are_steps``; the owner's car: 5 mph). With one-unit presses (upstream's default,
and the increments off) the target is passed through on every frame: upstream's own response. That goes for every chase of the set
speed, not only after a press: on the last four long drives 7 of the 88 stretches the easing changed began with one, the others with
the car below its set speed after an engage, a gas press or a car ahead leaving. Read every ``PARAMS_UPDATE_PERIOD``, as upstream's
Smart Cruise Control reads its own. The merge gate below runs either way, the SCC-V exclusion (``fork/scc.py``) uses it.

What it does
------------
The cruise speed handed to ``get_cruise_accel`` is replaced by an eased speed ``v_ease``:

* Ramp (UP): ``v_ease`` rises toward the target at ``rate(v_ego, personality) * bump_rate_scale(bump)`` m/s per s.
  The cruise term is a 1/s P controller on ``v_ease - v_ego``, so the request builds up over ~1 s (no step), settles
  near ``rate`` and tapers into the new speed.
* Bump-scaled rate (UP): the rate is scaled by the SIZE of the raise the ramp is chasing, ``bump_rate_scale``. A
  +5 mph raise -- the owner's increment -- ramps at ``BUMP_MIN_SCALE`` (0.5) x the personality rate; a +10 mph raise
  (``BUMP_FULL`` = 2 x the increment) or bigger ramps at the full personality rate, linear in between. So bumping
  the max speed up 5 mph while cruising pulls about half as hard as it did, while a +10 / +20 mph raise keeps the
  feel the ease was tuned for. The raise is latched in ``_bump`` at its widest for the duration of the ramp (so the
  rate is constant and the ramp still reaches the target -- no asymptotic crawl) and cleared once the car is within
  ``RAMP_DONE_GAP`` of the target, so a LATER small raise is gentle again. Personality stays the feel dial on top of
  it; no raise, no scale.
* Leash: ``v_ease <= v_ego + rate * LEASH_S``. The cruise request can never exceed ~``LEASH_S * rate`` (car lagging on
  a hill / at the pedal cap, or the car was held below the target by a lead or a curve and the constraint goes away).
  The leash uses the same bump-scaled rate, so a small raise is bounded in the request it can ever ask for, not just
  slower to build.
* DOWN easing (small discretionary set-speed drops): lowering the set speed by an amount the car's own COAST closes
  is no longer passed through as a commanded deceleration. The cruise speed is held at the car's own speed
  (``v_ease = v_ego``), i.e. the cruise request is 0 -- neither throttle nor brake -- and the car bleeds the excess
  with engine braking + road load, exactly as the owner asks ("we can likely just engine brake to slow down enough
  for that"). The boundary is principled rather than a literal 5 mph: it is this car's MEASURED coast decel
  (``DOWN_COAST_A`` ~0.4 m/s^2; the coast table in car-features/brake-smooth/esc_dynamics.json reads -0.30..-0.59
  over 13-26 m/s) times the coast time that still counts as comfortable (``DOWN_COAST_S`` = 6 s), giving
  ``DOWN_COAST_DROP`` = 2.4 m/s = 5.4 mph. The owner's increment is 5 mph, so ONE DOWN press coasts; TWO (10 mph,
  4.47 m/s) is a real speed change the coast cannot close comfortably and is passed through to the planner's normal
  decel EXACTLY as upstream.
  Keyed off the SIZE of the drop, not the instantaneous speed error: the set speed changes in discrete steps (the
  cruise handler applies a step per button release -- ``car/cruise.py``), so the ease watches it and, on the tick it
  falls (last tick's ``_v_set_prev`` -> this tick's ``v_set``), latches a coast ONLY when the drop is
  <= ``DOWN_COAST_DROP`` AND the set speed ITSELF is the arbitrated target (``v_target >= v_set - SET_EPS``, i.e. the
  cruise candidate is the binding one) AND the car is still above the new speed. The drop is the whole fall since the
  car was last at its set speed (``_down_from``, within ``DOWN_SETTLED_GAP``; the car's own speed when it engages above
  it): presses made while the car is still on its way ADD UP, so two or three 5 mph presses are the 10 or 15 mph change
  they are, and no press turns a braking that is under way into a coast. So the decision is all-or-nothing: a big
  drop is never partially coasted (no "brake to within 5 mph, then coast the last 5" tail) and the ease cannot
  oscillate around the boundary. The coast is held until the car reaches the latched target (``v_ego`` is tracked live,
  so it never overshoots below it), the set speed rises back, or anything asks for less than the latched target.
  The ease is DISCRETIONARY ONLY. A curve (SCC-V) target, an SLA candidate and a stop / ``forceDecel`` (which zeroes
  the set speed before the planner sees it) all fail the ``v_target >= v_set - SET_EPS`` / ``v_set > 0`` test, and one that
  appears while a coast runs ends it on that tick (``v_target < _down_target - SET_EPS``). Either way they pass
  through EXACTLY as upstream: this is the mirror image of the merge gate below, which steps the UP ease aside for a
  non-discretionary (on-ramp) raise. A lead is never in this path either -- the lead lives in the MPC candidate, which
  the ease never touches and which still wins the ``min()`` whenever it asks for real braking.
  Known limitation (benign): on a non-PCM car SLA auto-apply WRITES the cluster set speed
  (``speed_limit_assist.update_speed_limit_assist_v_cruise_non_pcm``), so a SMALL (<= 5 mph) limit drop is
  indistinguishable from a driver press here and also coasts; a limit drop past ``DOWN_COAST_DROP`` and every drop SLA
  asks the driver to confirm passes through and brakes normally. Proper remediation
  is an explicit "driver button" flag from the cruise handler; the effect here is gentler, not unsafe (no hazard decel
  is weakened). Personality deliberately does NOT enter the DOWN boundary: whether a coast can close a drop is a
  property of the car, not a feel preference (unlike the UP rate, which is pure feel).
* Never a slowdown: ``v_ease >= min(v_ego, target)``. The eased cruise request lies between ``min(0, upstream)`` and
  ``upstream``: it can lower a POSITIVE request but never creates or deepens a decel. The DOWN easing is the one
  deliberate exception and stays on the safe side of that same guard: it holds ``v_ease`` at ``v_ego`` (>= the
  target), so the request becomes 0. It never goes positive, never deepens a decel and never lowers the request
  below ``min(0, upstream)``; all it does is relax OUR OWN discretionary overspeed correction. The final plan is the
  min over the MPC (lead) / cruise / e2e candidates -- the MPC and e2e candidates are untouched -- so lead braking,
  lead-follow decel, curve slowdowns and stops are never weaker than upstream.
* While longitudinal is not engaged or the driver overrides with the gas, the target is passed through unchanged
  (identical to upstream) and the ramp is re-armed at the current speed, so an engage at a stored set speed ramps
  from the current speed.
* Launch latch: engaged below ``LAUNCH_V`` (stop / crawl), the cruise target is passed through unchanged (exactly the
  shipped launch) until the launch is over: the car reaches the target (``LAUNCH_DONE_MARGIN``) or the plan has asked
  for less than ``LAUNCH_END_A`` for ``LAUNCH_END_S`` (e.g. it settled behind a lead). At that point the ramp restarts
  from the current speed.
* Merge gate (``MergeGate``): easing is for DISCRETIONARY speed-ups (a set-speed bump, an SLA raise, a lead pulling away
  while the car is already at road speed). It steps aside, and the target is passed through exactly as upstream, while
  the car is well below a highway-class speed: an on-ramp / merge / catching up to highway traffic is not discretionary.
  Reference speed, from signals the fork already has (no new capnp field):
    - highway evidence (max of): ``liveMapDataSP.roadType`` highway/interstate (its limit, or 55 mph without one); a
      valid map limit >= 55 mph; the car's own limit (``carStateSP.speedLimit``, the cluster / camera sign) >= 55 mph;
      a valid map limit AHEAD >= 55 mph within ``MERGE_AHEAD_DIST`` (an on-ramp is often an unnamed OSM link without a
      limit; the highway's limit is the next one). 55 mph = ``road_type_classifier.HIGHWAY_SPEED_THRESHOLD``, the same
      threshold the fork's road-type classifier uses. ``ref = min(highway speed, set speed)``; merging while
      ``v_ego < ref - MERGE_DEFICIT`` (15 mph). So the gate needs BOTH a highway-class road AND a target >= 15 mph
      above the car: a +5/+10 mph bump never trips it.
    - else positive non-highway evidence (roadType urban, or a valid map / car limit under 55 mph) and NOT a valid
      highway-class limit within ``MERGE_AHEAD_DIST`` ahead: no merge, ease. (A >= 55 mph limit within 500 m ahead
      deliberately overrides ``roadType`` urban: approaching a highway from a surface street / frontage road IS the
      on-ramp case, so this is checked before the urban exclusion below.)
    - else NO data at all (fail safe): the set speed stands in for the road's speed when it is highway-class: merging
      while ``v_ego < v_set - NODATA_DEFICIT`` (25 mph; a +10 mph bump never reaches that).
  ``carStateSP.speedLimit`` staleness (known, benign): the car's own limit (the Hyundai cluster / camera sign) is a
  LAST-SEEN display value, read live from a CAN signal; ``CarStateSP`` carries only a bare ``Float32`` (no validity
  bit, no timestamp), so it has no freshness channel and it persists after the car leaves the sign. A lone stale
  >= 55 mph reading can therefore keep the gate active on a normal road while the car is > 15 mph below a
  highway-class set speed. The effect is benign by construction: the gate only SUPPRESSES easing, i.e. restores
  exact upstream behaviour; it never adds acceleration or weakens braking. A freshness guard was investigated and
  rejected: it cannot be built from the signals available (no age / valid field on the message) and an
  evidence-veto version would suppress the gate on the real 134 on-ramp merge (``roadType`` reads ``urban`` at merge
  start), breaking the "never suppress a real merge" constraint. Proper remediation is upstream: add a validity /
  age field to ``CarStateSP.speedLimit``. (The map limit is read directly from ``liveMapDataSP`` -- with its
  ``speedLimitValid`` -- bypassing the resolver's GPS-age gate, so a frozen valid map limit can suppress easing the
  same benign way.)
  The set speed (``v_cruise`` before the SCC / SLA arbitration) is used, not the arbitrated target: a curve on the ramp
  (SCC) dipping the target must not end the merge mid-ramp. While merging the ARBITRATED target is passed through, so
  a curve / SLA still limits exactly as upstream.
  Hysteresis ``MERGE_HYST`` on the speed boundary, and a ``MERGE_REF_HOLD_S`` debounce on the reference boundary (a
  flapping ``roadType`` / limit-valid must not toggle ``merging`` tick-to-tick; holding suppresses easing slightly
  longer, the benign direction). While merging ``v_ease`` = target; on leaving, the leash hands over at
  ``v_ego + rate * LEASH_S``, so the request steps down to ~1.5 x rate (close to the upstream ceiling at highway
  speed), not to zero, and then tapers in at the personality rate.
  ``SetSpeedEase.merge_state`` exposes the gate so the planner can hand the SAME tick's result to the SCC-V exclusion
  (``fork/scc.py``): while merging, a predicted-only SCC-V (no current-lateral evidence) is released so it cannot bind
  the arbitrated target during the merge. Evaluating the gate once per tick keeps the debounce honest.
* Personality is the ONLY input that changes the UP feel: relaxed gentlest, standard middle, aggressive ~= upstream.
  When the drive-mode CAN signal is decoded, Eco/Normal/Sport -> relaxed/standard/aggressive feed this same input.

Scope: only the cruise candidate. The MPC lead candidate and the e2e model candidate are untouched (a closer lead
always wins the min). An accelerating lead is followed at up to the eased cruise request; a lead pulling away faster
than that is not chased as hard (that is the intent). ``longitudinalPlanSP.vTarget`` keeps the raw target (ICBM and
the UI are unchanged).

Placement: one hook in ``LongitudinalPlannerSP.update_targets`` (return value) + construction in ``__init__``.
Upstream ``longitudinal_planner.py`` / ``get_cruise_accel`` / ``cruise.py`` are untouched.
``fork/tests/test_setspeed_ease.py::TestUpstreamHooks`` pins ``update_targets`` / ``get_cruise_accel`` and checks the hook
end to end through the real ``LongitudinalPlanner``.

B8 cruise law (FORK.md row 182): every rule above is a bound on the cruise request ``v_ease - v_ego`` (v_ego = carState.vEgo).
Upstream #39589 / #39127 made ``get_cruise_accel`` measure its request from the planner's PREDICTED speed
(``v_desired_filter.x``) instead, so ``update_targets`` hands the law ``law_reference_speed(...)``: the eased speed re-expressed
in the law's frame, whose request is exactly the ease's. The ease's own state machine (and every window edge) is unchanged.
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.mapd.lib.road_type_classifier import HIGHWAY_SPEED_THRESHOLD, RoadType

Personality = log.LongitudinalPersonality

MPH = 0.44704

# UP ramp rate (m/s per s ~= the settled cruise accel request, m/s^2) vs v_ego (m/s), per personality.
# Upstream ceiling for comparison (ACC): A_CRUISE_MAX 1.2 @ 10, 0.8 @ 25, 0.6 @ 40 m/s; e2e 2.0.
RATE_BP = [10., 20., 29.]
RATE_V = {
  Personality.relaxed: [0.55, 0.45, 0.33],
  Personality.standard: [0.75, 0.60, 0.40],
  Personality.aggressive: [1.20, 0.95, 0.80],
}
LEASH_S = 1.5             # s; v_ease <= v_ego + rate * LEASH_S
# bump-scaled UP rate (see the module doc): the personality rate is scaled by the size of the raise being chased.
BUMP_FULL = 10 * MPH      # m/s; 2 x the owner's 5 mph increment: a raise this big (or bigger) uses the full rate
BUMP_MIN_SCALE = 0.5      # a 5 mph (or smaller) raise ramps at half the personality rate
RAMP_DONE_GAP = 0.1       # m/s; ramp "caught up" within this of the target: clear the latched raise
LAUNCH_V = 3.0            # m/s; engaged below this = a launch (not eased)
LAUNCH_DONE_MARGIN = 1.0  # m/s; launch over once v_ego >= target - this
LAUNCH_END_A = 0.3        # m/s^2; ... or once the plan asked for less than this
LAUNCH_END_S = 1.0        # s ... for this long
RAMP_LOG_MIN_GAP = 1.0    # m/s; target - v_ease above this = "ramping" (diagnostics event on each edge)

# DOWN easing (see the module doc): a set-speed drop the car's own coast closes is coasted, not braked.
DOWN_COAST_A = 0.40       # m/s^2; the car's measured coast decel (esc_dynamics.json coast: -0.30..-0.59 over 13-26 m/s)
DOWN_COAST_S = 6.0        # s; a coast that closes the drop in this long still counts as comfortable
DOWN_COAST_DROP = DOWN_COAST_A * DOWN_COAST_S  # m/s (2.4 = 5.4 mph): one 5 mph press coasts, two (10 mph) do not
DOWN_SETTLED_GAP = 0.5    # m/s (1.1 mph) above the set speed still counts as "at" it: the next press is a drop of its own
SET_EPS = 1e-3            # m/s; v_target >= v_set - SET_EPS <=> the arbitrated target IS the set speed

# merge gate (see the module doc): pass the target through while the car is well below a highway-class speed
MERGE_DEFICIT = 15 * MPH   # m/s; merging while v_ego < highway reference - this (owner's bumps are +5/+10 mph)
NODATA_DEFICIT = 25 * MPH  # m/s; no map / car limit at all: merging while v_ego < v_target - this (highway-class target)
MERGE_HYST = 3 * MPH       # m/s; leave the merge only once v_ego >= ref - (deficit - this)
MERGE_REF_HOLD_S = 0.5     # s; ref-boundary debounce: a ref that drops away must stay away this long before easing
                           # resumes (a flapping roadType / limit-valid must not toggle merging tick-to-tick). Keeping the
                           # gate up suppresses easing = upstream behaviour, the benign direction.
MERGE_AHEAD_DIST = 500.    # m; a highway-class map limit this close ahead counts (on-ramp onto it)
HIGHWAY_ROAD_TYPES = ('highway', 'interstate')
_ROAD_TYPE_NAMES = {v: k for k, v in RoadType.schema.enumerants.items()}  # int -> name


def presses_are_steps(params: Params) -> bool:
  """The setting the easing runs on: sunnypilot's Custom ACC Speed Increments with a short press of more than one unit."""
  return params.get_bool("CustomAccIncrementsEnabled") and params.get("CustomAccShortPressIncrement", return_default=True) > 1


def road_type_name(road_type) -> str:
  """liveMapDataSP.roadType arrives as a capnp enum (str() = name), classify_road_type returns the raw int, tests use
  text. Normalize to the name; anything unrecognised -> 'unknown' (the fail-safe branch)."""
  if isinstance(road_type, int):
    return _ROAD_TYPE_NAMES.get(road_type, 'unknown')
  return str(road_type)


def personality_id(personality) -> int:
  """selfdriveState.personality is a capnp _DynamicEnum, which equals the int but does NOT hash like it (a dict lookup
  with it misses). Normalize to the raw int. Anything that does not cast (a renamed / non-numeric enum) -> standard."""
  try:
    return int(getattr(personality, 'raw', personality))
  except (TypeError, ValueError):
    return int(Personality.standard)


def get_rate(personality, v_ego: float) -> float:
  # an unknown personality (a value cereal adds later) gets the STANDARD table: the middle, never the un-eased one
  table = RATE_V.get(personality_id(personality), RATE_V[Personality.standard])
  return float(np.interp(v_ego, RATE_BP, table))


def bump_rate_scale(bump: float) -> float:
  """UP rate multiplier for a raise of ``bump`` m/s: the personality rate is used in full at ``BUMP_FULL`` and above,
  ``BUMP_MIN_SCALE`` at the owner's 5 mph increment and below, linear in between. See the module doc."""
  return float(np.clip(bump / BUMP_FULL, BUMP_MIN_SCALE, 1.0))


def discretionary_down(v_target: float, v_ego: float, v_set: float | None, drop: float | None) -> bool:
  """True for the DOWN easing (see the module doc): the SET SPEED just fell (a DISCRETE change; the cruise handler applies
  a step per button release) to at most ``DOWN_COAST_DROP`` below the set speed the car was last at (``drop``), and it is
  ITSELF the binding target -- so not a curve / SLA limit and not a stop / forceDecel. ``v_set`` / ``drop`` None = the
  caller has not told us -> never ease down, the fail-safe direction. Keying off the size of the drop (not the
  instantaneous speed error) is all-or-nothing: a big drop is never partially coasted, and the ease cannot oscillate
  around the boundary."""
  if v_set is None or drop is None or v_set <= 0.:
    return False                                             # no set speed / a stop (forceDecel zeroes it)
  if v_target < v_set - SET_EPS:
    return False                                             # a curve (SCC-V) / an SLA limit is binding: pass through
  return 0. < drop <= DOWN_COAST_DROP and v_ego > v_target   # a small drop, the car still above it


def law_reference_speed(v_ease: float, v_target: float, v_ego: float, v_law: float) -> float:
  """The eased speed in the frame of the cruise law that consumes it (B8, FORK.md row 182).

  Every rule of this module bounds the cruise REQUEST r = v_ease - v_ego, the 1/s P term B6's
  ``get_cruise_accel(v_cruise, v_ego, ...)`` computed: the DOWN coast is r = 0, the leash r <= rate * LEASH_S, "never above
  the target" r <= v_target - v_ego, "never a slowdown" r >= min(0, v_target - v_ego). B8's law (upstream #39589 / #39127)
  computes v_cruise - v_law instead, v_law = ``v_desired_filter.x`` (the planner's predicted speed; ``update_targets``
  receives it as its ``v_ego`` argument). Handing it v_ease unchanged shifts every rule by (v_ego - v_law): the coast asks
  v_ego - v_law instead of 0 and the leash bound grows by v_ego - v_law. Handing it

      out = v_law + (v_ease - v_ego)      so that      out - v_law == v_ease - v_ego == r

  restores the rules exactly. On the coast v_ease IS v_ego, so (v_ease - v_ego) == 0.0 and out == v_law: the law's request
  is exactly 0.0 (no rounding). In the UP branch (v_ease < v_target) "never above the target" also holds in the law's own
  frame: out <= v_target, i.e. the request is min(r, v_target - v_law), never more than upstream's request with no ease.
  Outside a window the ease returns v_target itself (pass-through / caught up / not engaged / launching / merging) and so
  does this function: upstream's law is untouched there. A non-finite input returns v_ease unchanged (the B8 behaviour
  before row 182: nothing here can turn a finite request into NaN)."""
  if v_ease == v_target or not all(math.isfinite(v) for v in (v_ease, v_target, v_ego, v_law)):
    return v_ease
  out = v_law + (v_ease - v_ego)
  if v_ease < v_target:
    out = min(out, v_target)                                 # UP: never above upstream's own request (v_target - v_law)
  return out


def merge_reference(road_type, map_limit: float, map_limit_valid: bool, ahead_limit: float, ahead_valid: bool,
                    ahead_dist: float, car_limit: float, v_set: float) -> tuple[float, float]:
  """(reference speed, deficit) for the merge gate; (0, 0) = no merge context. All speeds m/s. See the module doc.
  v_set = the cruise set speed (before the SCC curve / SLA arbitration: a curve on the ramp must not end the merge)."""
  map_limit = map_limit if map_limit_valid and map_limit > 0. else 0.
  car_limit = car_limit if car_limit > 0. else 0.
  hw = 0.
  road_type = road_type_name(road_type)
  if road_type in HIGHWAY_ROAD_TYPES:
    hw = map_limit if map_limit > 0. else HIGHWAY_SPEED_THRESHOLD
  for lim in (map_limit, car_limit):
    if lim >= HIGHWAY_SPEED_THRESHOLD:
      hw = max(hw, lim)
  if ahead_valid and ahead_limit >= HIGHWAY_SPEED_THRESHOLD and 0. <= ahead_dist <= MERGE_AHEAD_DIST:
    hw = max(hw, ahead_limit)
  if hw > 0.:
    # capped at the driver's set speed: the car never needs to "merge" past what the driver asked for, so a +5/+10 mph
    # bump on a highway driven below its limit (traffic, weather) is still eased
    return min(hw, v_set), MERGE_DEFICIT
  if road_type == 'urban' or map_limit > 0. or car_limit > 0.:
    return 0., 0.                                             # positively a non-highway road: ease
  if v_set >= HIGHWAY_SPEED_THRESHOLD:
    return v_set, NODATA_DEFICIT                              # no data at all: fail safe toward not easing
  return 0., 0.


class MergeGate:
  """True while the car is merging onto / catching up to a highway-class speed (easing steps aside). Speed hysteresis
  (``MERGE_HYST``) plus a reference-hold debounce (``MERGE_REF_HOLD_S``) so a flapping ref cannot toggle ``merging``
  tick-to-tick; both only ever keep the gate UP (suppress easing = upstream behaviour), never down."""

  def __init__(self):
    self.merging = False
    self._no_ref_t = 0.

  def reset(self) -> None:
    self.merging = False
    self._no_ref_t = 0.

  def update(self, ref: float, deficit: float, v_ego: float, dt: float = DT_MDL) -> bool:
    if ref <= 0.:
      # the highway reference dropped away: hold the gate briefly. A flapping roadType / limit-valid must not hand the
      # target back to the ease every other tick (holding suppresses easing = upstream behaviour, the benign direction).
      self._no_ref_t += dt
      if self._no_ref_t >= MERGE_REF_HOLD_S:
        self.merging = False
    else:
      self._no_ref_t = 0.
      if self.merging:
        self.merging = v_ego < ref - (deficit - MERGE_HYST)
      else:
        self.merging = v_ego < ref - deficit
    return self.merging

  def update_sm(self, sm, v_set: float, v_ego: float, dt: float = DT_MDL) -> bool:
    lm = sm['liveMapDataSP']
    ref, deficit = merge_reference(lm.roadType, lm.speedLimit, lm.speedLimitValid, lm.speedLimitAhead, lm.speedLimitAheadValid,
                                   lm.speedLimitAheadDistance, sm['carStateSP'].speedLimit, v_set)
    return self.update(ref, deficit, v_ego, dt)


class SetSpeedEase:
  """Owned by LongitudinalPlannerSP. ``update`` returns the eased cruise speed for get_cruise_accel."""

  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.params = Params()
    self.frame = -1
    self.enabled = presses_are_steps(self.params)
    self.v_ease: float | None = None
    self.launching = False
    self._low_accel_t = 0.
    self._bump = 0.            # widest raise the current UP ramp is chasing (bump_rate_scale input)
    self._down_target: float | None = None  # latched set speed of an in-progress DOWN coast (None = not coasting)
    self._v_set_prev: float | None = None    # last tick's set speed, for the DOWN drop-edge test
    self._down_from: float | None = None     # the set speed the car was last at: presses made before it gets there add up
    self.ramping = False
    self.merge_gate = MergeGate()
    self.merging = False

  def step(self, v_target: float, v_ego: float, personality, active: bool, a_plan: float = 0., merging: bool = False,
           v_set: float | None = None) -> float:
    """Pure update. active = longitudinal engaged and the driver not overriding; a_plan = last plan accel;
    merging = MergeGate output (target passed through, like a launch); v_set = the raw cruise set speed, whose DISCRETE
    fall is watched to tell a small discretionary drop (coast) from a hazard target (None = unknown -> never ease down)."""
    if not active:
      # not engaged / overriding: pass the target through (identical to upstream) and arm the ramp at the current speed
      self.launching = False
      self.v_ease = min(v_ego, v_target)
      self._bump = 0.
      self._down_target = None
      self._v_set_prev = self._down_from = None
      return v_target

    # DOWN easing: latch a coast on the tick the SET SPEED falls by a small amount (a discrete step per button
    # release). The latch holds until the car reaches the latched target, the set speed rises back or anything asks for
    # less than the latched target: a stop / forceDecel, a curve, a speed limit, another press (2026-12-29). The coast holds
    # the request at 0, so while only the first two ended it, all of those were ignored until the car had coasted down
    # by itself: one press at 70 mph, then a driver-monitoring forced stop, and the first braking came after 7.65 s
    # instead of 0.65 s (on a descent: not at all).
    if self._down_target is not None and (v_set is None or v_set > self._down_target + SET_EPS or
                                          v_target < self._down_target - SET_EPS):
      self._down_target = None
    if v_set is not None:
      if self._v_set_prev is not None and self._down_from is not None and v_set < self._v_set_prev:
        # presses add up until the car has caught up (as _bump does upwards). Measured one by one, the second of three
        # quick 5 mph presses ends the coast and the third starts a new one: 15 mph down without any braking
        if not (self.launching or merging) and discretionary_down(v_target, v_ego, v_set, self._down_from - v_set):
          self._down_target = v_target
      elif v_ego <= v_set + DOWN_SETTLED_GAP:
        self._down_from = v_set                                  # the car is at its set speed: the next press starts here
      elif self._down_from is None:
        self._down_from = v_ego                                  # engaged above it (or a gas override ended there)
      self._v_set_prev = v_set

    if v_ego < LAUNCH_V:
      self.launching = True
      self._low_accel_t = 0.
    elif self.launching:
      self._low_accel_t = self._low_accel_t + self.dt if a_plan < LAUNCH_END_A else 0.
      if v_ego >= v_target - LAUNCH_DONE_MARGIN or self._low_accel_t >= LAUNCH_END_S:
        self.launching = False
        self.v_ease = None                                      # launch over: ramp from here, not from the target

    if self.launching or merging:
      # shipped launch / merge behaviour (raw target). After a merge the ramp's own leash hands over at
      # v_ego + rate * LEASH_S: the request steps down to ~1.5 x rate, never to zero
      v_ease = v_target
    elif self._down_target is not None and v_ego > self._down_target:
      # a latched small discretionary drop: hold the car's own speed, so the cruise request is 0 (coast, engine
      # braking) until the car reaches the dropped target. v_ego > v_target here, so the never-create-a-decel guard
      # below holds with room to spare. Only the driver's own drop gets here: a hazard target (curve / limit / stop)
      # binds BELOW the latched one, which has just ended the coast above, and is passed through. (A lead is never in
      # this path: it is the MPC candidate.)
      v_ease = v_ego
    else:
      self._down_target = None                                  # the car reached the target (or it is no longer active)
      if self.v_ease is None:
        v_ease = min(v_ego, v_target)
      else:
        # latch the widest raise this ramp is chasing and scale the rate by it (a +5 mph bump is gentler than a +20);
        # clear it once the CAR has caught up to the target, so a later small raise is gentle again
        gap = v_target - v_ego
        self._bump = max(self._bump, gap) if gap > RAMP_DONE_GAP else 0.
        rate = get_rate(personality, v_ego) * bump_rate_scale(self._bump)
        v_ease = min(self.v_ease + rate * self.dt, v_ego + rate * LEASH_S)  # ramp, leashed to the car
        v_ease = min(max(v_ease, min(v_ego, v_target)), v_target)           # never below the car / above the target
    self.v_ease = v_ease
    return v_ease

  def _update_params(self) -> None:
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.enabled = presses_are_steps(self.params)

  def merge_state(self, sm, v_set: float, v_ego: float) -> bool:
    """Evaluate the merge gate ONCE for this tick. Shared by the SCC-V exclusion (fork/scc.py) and the ease, so the
    ref-boundary debounce is not advanced twice per tick. Also resets the gate while not in control."""
    active = sm['carControl'].enabled and not sm['carControl'].cruiseControl.override and \
             sm['controlsState'].longControlState != LongCtrlState.off
    merging = active and self.merge_gate.update_sm(sm, v_set, v_ego, self.dt)
    if not active:
      self.merge_gate.reset()
    return merging

  def update(self, sm, v_target: float, long_enabled: bool, long_override: bool, a_plan: float,
             v_set: float | None = None, merging: bool | None = None) -> float:
    """v_target = arbitrated target (cruise / SCC / SLA min); v_set = the cruise set speed (merge-gate cap, and the
    DOWN-easing discriminator: a target that is not the set speed is a curve / SLA limit and is never eased);
    merging = the merge-gate result already evaluated this tick by the planner (None = evaluate here, standalone use)."""
    self._update_params()
    cs = sm['carState']
    v_set_cap = v_target if v_set is None else max(v_set, v_target)
    active = long_enabled and not long_override and sm['controlsState'].longControlState != LongCtrlState.off
    personality = sm['selfdriveState'].personality
    if merging is None:
      merging = active and self.merge_gate.update_sm(sm, v_set_cap, cs.vEgo, self.dt)
    if not active:
      self.merge_gate.reset()
    v = self.step(v_target, cs.vEgo, personality, active and self.enabled, a_plan, merging, v_set)
    ramping = active and (v_target - v) > RAMP_LOG_MIN_GAP
    if ramping != self.ramping or merging != self.merging:
      self.ramping, self.merging = ramping, merging
      cloudlog.event("setspeed_ease", ramping=ramping, merging=merging, v_ego=round(float(cs.vEgo), 2),
                     v_target=round(float(v_target), 2), v_ease=round(float(v), 2), personality=personality_id(personality))
    return v
