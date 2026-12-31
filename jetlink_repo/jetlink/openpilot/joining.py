"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

A ModelState that starts as the small model and upgrades to the Jetson.

modeld's large-model load is a one-shot with BIG_MODEL_TIMEOUT and a silent,
one-way fallback. That suits a chestnut, powered from the comma. A Jetson is
on the ignition rail: cranking browns it out, so its boot starts about when
the comma goes onroad and takes 45 to 100 s, long after modeld gave up.

So modeld is handed the small model it already loaded, and the Jetson is
swapped in underneath once the link, the engine and the warp are all there.
modeld re-reads `model` every frame, and `modelV2.big` keeps its meaning.

Until the swap the comma runs its own model and nothing else; the link idles
on a keepalive ping. The large model is built on the swap frame and starts
from a reset history, as at every modeld start. The second after the swap is
its proof: the fork holds engagement off for it, and a large model that holds
a frame in it (model_state.PROVING_FRAMES) hands back before anyone can
engage. While it drives, a reply that is not back in time is not waited for:
the previous frame's output is published again (a held frame,
model_state.HOLD_FRAME) and the camera frame is not dropped. Too many holds
hand the drive back to the small model, as a lost link does.

No frames go to the host while the small model drives. Sending them costs
the comma ~9 ms of every frame for as long as the window stays shut (a whole
drive with MADS on), which starves the driver monitoring model under
selfdrived's frequency floor (commIssue).

One exception, the drive gate (`shadow`, never without one): a link the large
model may not drive over, a phone's cable the comma cannot say is the
gadget's, so a USB Ethernet adapter's (link.drive_gate), still runs, in
shadow, so that link can be measured before it ever drives. Asked on the join
thread once the link is ready, and once: its answer holds for the link's
life. Its large model is swapped in where any swap lands, on a frame with
nothing in control, and then runs every frame
whatever is in control and never takes over: its frame goes out before the
small model's run and its answer is read after, and the small model drives
every frame, on what modeld handed the frame as it was handed it. That is the
cost the paragraph above names, paid on purpose, over that link only, and
bounded: each frame's link work and the whole frame, less what it waited for
the answer, are timed against a budget (SHADOW_COST_BUDGET,
SHADOW_STEP_BUDGET) and its waits on the link held to SHADOW_IO_WAIT. It is
let go as a driving one hands back (lost, not finite, behind), past its
budget, and when the frames it costs modeld near selfdrived's lag limit
(DROP_LIMIT), unpublished, and the small model, which ran every frame, keeps
its history. A let-go is the shadow's own: nothing the driver sees or a
hand-back reads moves. SHADOW_LET_GO_MAX let-gos and it is off
until modeld restarts, and none is swapped in while modeld still drops frames
(SHADOW_SWAP_DROP_RATIO).

Two rules the swap keeps:

- tinygrad work happens on modeld's thread. The joining thread does link IO
  only; building the JetlinkModelState unpickles a TinyJit, and doing that
  next to the small model running frames on the same device is not safe.
- never swap a model in cold while the plan is steering. One that has just been
  reset plans whatever its empty history gives, and its first frame has no
  answer to hold in its place. (The two models were once put at ~195 m of
  planned path apart; whether both were warm is not on record.) The adapter
  says before every frame whether anything is in control (in_control), from
  openpilot's own messages; standstill alone is not enough, longitudinal
  control may still hold the brake.

With `warm_handback` neither model is ever cold at a swap, so the drive moves
between them while something is in control, both ways, and nothing is asked of
the driver (BESIDE). Both run every frame from the moment a link is ready: one
drives, the other answers the same frame and is not published. The large model
takes over once it has kept up and the two agree on what to do; the small one
takes over on the frame the large one falls behind or is lost, having run every
frame before it. What is left between them is faded out of the steering modeld
publishes. Idling the link and resetting the small model, above, are what a
fork without `warm_handback` gets.
"""
from __future__ import annotations

import math
import os
import threading
import time
from collections import deque
from types import SimpleNamespace
from typing import Any, NamedTuple

import numpy as np

from jetlink import protocol as P
from jetlink.comma import gadget
from jetlink.openpilot.latency import percentile
from jetlink.openpilot.linkdiag import LinkDiag, is_timeout
from jetlink.openpilot.model_state import (HOLD_FRAME, PROVING_FRAMES, SETTLING_FRAMES, JetlinkModelState,
                                           telemetry_fields)
from jetlink.transport.base import LinkError
from jetlink.transport.priority import background_thread

# after a join fails or the large model dies mid-drive. Long enough not to
# thrash a booting Jetson, short enough to catch one that finished a moment later
REJOIN_DELAY = 5.0
# doubled per consecutive failure, reset by a join that lasted STABLE_SECONDS.
# A link that dies on its first frame every time must not cost a swap, a
# demote and an alert every few seconds
REJOIN_DELAY_MAX = 60.0
# and no further than this after late answers (BEHIND), with the link up and the
# large model coming back beside the small one (BESIDE): a try there costs the
# driver nothing and modeld under a millisecond (the 64 of 2026-12-30), and on
# that drive the phone, late in bursts of 3 to 5 s, spent 25 of 54 minutes in
# these waits. Everything else keeps the minute, the link still up or not: a
# comma too slow for it (COSTLY, DROPPED), an answer not finite, a frame or a
# load that failed, a lost link, a shadow that may never drive. That drive says
# nothing about those, and a slow comma is not faster for being tried sooner.
# Late answers keep it too with the fallback gate off (PROOF_GROWS)
REJOIN_DELAY_UP = 10.0
STABLE_SECONDS = 60.0
# after a join that held: a link that ran for minutes and then went is a USB
# drop, and the host re-enumerates a rebound gadget in under a second
REJOIN_DELAY_QUICK = 1.0
# failures in a streak retried that quickly before the doubling starts. A
# demote is mostly one late frame, a tail of the link or the host and not a
# dead one, and a full backoff costs 5 to 60 s on the small model. A link
# that fails on its heels this many times is backed off as usual
QUICK_RETRIES = 3
# how often a link that is ready but has nowhere to land gets checked, and
# how long the check may take; both off the frame loop. One second, not ten:
# the same ping is the idle state poll, and a thumbs mark must reach the log
# within a second of the phone hearing it. A PING is 32 bytes each way.
KEEPALIVE_PERIOD = 1.0
PING_TIMEOUT = 2.0
# idle jetlinkTelemetry lines, at most this far apart (the poll is 1 Hz)
IDLE_TELEMETRY_PERIOD = 1.0
# how often a backoff looks at the gadget. A host that configures it again
# after it went away is a replug, which the backoff is not for: a replugged
# Jetson is back in under half a second
REPLUG_POLL = 0.25
# link drops in one drive before the status names the cable. One is chance;
# repeated drops are almost always the USB-C port losing its host, and nothing
# else the driver can see says so
DROPS_TO_BLAME_CABLE = 2
# A host slower than the camera but never that slow (an iPhone that has warmed
# up: 55 ms a frame drops one camera frame in ten) still has modeld skipping
# frames, and selfdrived soft-disables on modeldLagging once modeld's filtered
# share of them (frameDropPerc) passes 1 %: three drops close together. modeld
# writes that share onto the model before every run(), and the large model
# hands back past DROP_LIMIT, short of the line: one dropped frame is forgiven,
# a second within about 6.5 s is not. modeld forgives the frame of a handover
# too, so the drops that decided it never reach selfdrived
DROP_LIMIT = 0.0075
# the small model drives the first frames of every modeld start, even with the
# large model ready: its first run in a process costs ~1.3 s, which the first
# fallback frame would pay (25 dropped frames, commIssue) if the large model
# drove from frame one. Nothing is in control at a modeld start
SMALL_WARMUP_FRAMES = 3
# the panel's line while a ready link waits for the window: a frame with
# nothing in control, openpilot's or MADS's (in_control). A re-engage alone
# does not open it while MADS stays on, so the line does not tell the driver
# to re-engage
READY = 'switches when openpilot and MADS are both off'
# and with both models on every frame, which waits for no window
READY_BESIDE = 'takes over by itself once it agrees with the small model'
# and while the large model runs in shadow (the drive gate)
SHADOW = 'running in shadow, not driving'
# why a demote happened, as the log says it
LOST = 'lost jetlink'
BEHIND = 'jetlink fell behind'   # its answers came late (model_state, `behind`)
# past DROP_LIMIT. The comma's own time, not the host's: a frame waits for a
# late answer no longer than HOLD_FRAME, and dropped none for it on 2026-12-30
DROPPED = 'modeld dropped camera frames'
# a NaN or an inf in an output: a host that answers, wrongly. A lag and not a
# drop, the link is kept, and the next swap starts the host from a reset
BAD_OUTPUT = 'jetlink output not finite'
# a large model in shadow whose frames cost the small model's frame more than
# its budget (SHADOW_COST_BUDGET, SHADOW_STEP_BUDGET). Never a driving one's
COSTLY = 'jetlink cost the frame too much in shadow'
# what modeld_v2 builds the frame's inputs from: the small bundle's desire
# name and optional slots, read off the small model whichever drives
SMALL_READS = ('desire_key', 'numpy_inputs')
# why a built model was let go before it drove
NOT_UP = 'could not bring up the large model'
# and as the leave says it to the server (leaving): a code, and the words a
# server that does not know them logs as they are, so the host's own log says
# whose the fault was. It was 'behind' for all of them, in the app's words
# 'modeld fell behind the large model': of the 61 of 2026-12-30 the phone was
# late in 60, and 57 were no hand-back
LEAVING = {BEHIND: ('late', 'late answers'), DROPPED: ('cost', 'car cost'), COSTLY: ('cost', 'car cost'),
           LOST: ('lost', 'lost link'), BAD_OUTPUT: ('not_finite', 'answer not finite'), NOT_UP: ('load', 'failed load')}
# a frame that failed (LOST) over a link that still carries: not the link's
FAILED = ('failed', 'failed frame')
# the demotes that count as lag, which says nothing about the cable
LAGS = (BEHIND, DROPPED, BAD_OUTPUT)
# and as the panel's one line says it while the join tries again, with the
# `why` of its progress code (status.PROGRESS_CODES 'reconnecting')
RECONNECTING = {LOST: ('reconnecting', 'lost'), BEHIND: ('fell behind, reconnecting', 'behind'),
                DROPPED: ('dropped camera frames, reconnecting', 'behind'),
                NOT_UP: ('load failed, reconnecting', 'load_failed'),
                BAD_OUTPUT: ('bad output, reconnecting', 'bad_output'),
                COSTLY: ('too slow in shadow, reconnecting', 'behind')}
# how long a model name the comma's index did not have stays the sha's
NAME_RETRY = 30.0
# how often the large model in shadow says how it is doing, and the owner's
# USB Ethernet link counters go to the drive's log (the writer's)
SHADOW_LOG_PERIOD = 10.0
LINK_LOG_PERIOD = 1.0
# What the large model in shadow may cost the small model's frame, which waits
# on each of its calls. Timed every frame on the monotonic clock: its link
# work (prepare and send before the small model's run, end after; a frame
# not split, its whole run) and the whole frame (its prepare to its end, the
# small model's run between). What it waited for the answer is in neither
# (model_state.waited): that is the host's time, and over at HOLD_FRAME
# whatever the host does. Counted, as it is with the fallback gate off
# (PROOF_GROWS), six late answers in 5 s were a comma too slow, which is what
# 35 of the 36 such let-gos of 2026-12-30 were. The comma's own numbers
# (F-JLSHADOW-2026-12-03, the 2026-12-01 drive): the small model 33.0 ms p50
# and 34.1 p95 of the 50 ms frame, modeld's own work around run() the 4 ms past
# HOLD_FRAME; the large model's warp 3.1 to 3.3 ms p50 (p95 3.4 to 3.6), its
# send 3.3 (3.4), its parse under 1 ms. So a shadow may cost 50 - 4 - 34.1 =
# 11.9 ms at the small model's p95 before modeld drops camera frames: its link
# work's budget is 10 ms, and the whole frame's HOLD_FRAME. A few ms would let
# every shadow go: its warp and send alone are ~6.6. Over either on
# SHADOW_OVER_IN_A_ROW counted frames in a row, or either's p95 over the last
# SHADOW_BUDGET_WINDOW frames past it, and it is let go (COSTLY), unpublished
SHADOW_COST_BUDGET = 0.010
SHADOW_STEP_BUDGET = HOLD_FRAME
SHADOW_OVER_IN_A_ROW = 3
SHADOW_BUDGET_WINDOW = 100
# a window's p95 is judged from this many frames (a second)
SHADOW_P95_FRAMES = PROVING_FRAMES
# its first frames are not counted: the first carries the history reset with
# no answer to hold in its place, and a Mac's first answer is ~100 ms of
# CoreML warm-up (model_state forgives their holds the same way)
SHADOW_SETTLING_FRAMES = SETTLING_FRAMES
# the most a frame in shadow waits on the link, in its send and in its end
# (JetlinkModelState.io_wait), on top of the hold: its answer is read after
# the small model's ~33 ms run, by when a phone that keeps up has answered
# (residence ~18 ms p50, wire ~2), and a reply not in by then is a held frame,
# not the small model's frame waiting
SHADOW_IO_WAIT = 0.005
# let-gos of the shadow in one streak, whatever the reason (lost, not
# finite, behind, costly), before it rests. Each let-go is followed by a swap
# back in after the backoff, and each swap and let-go restarts modeld's
# dropped-frame filter (handovers): a shadow that kept going would hide lag
# from selfdrived for as long as it flapped. But a let-go is not a verdict on
# the drive: the shadow's cost is a budget it can miss once (a warp, a
# scheduling blip) and meet on the next frame, so a streak is not the run
SHADOW_LET_GO_MAX = 3
# a shadow that has run this long without a let-go starts a new streak, said
# once: 600 frames, and long enough for a fast frame once to be forgotten
SHADOW_CLEAN_SECONDS = 30.0
# after a streak of SHADOW_LET_GO_MAX let-gos the shadow RESTS this long, then
# is tried again on the same link: a phone that was merely having a bad
# half-minute is not off for the drive. Long enough that a flapping shadow
# costs a handful of handovers a drive, never a let-go every few seconds
SHADOW_REST_QUIET = 120.0
# and at most this many rests in one modeld run: after them the shadow is off
# until modeld restarts (SHADOW_OFF), so a link that cannot carry it at all
# does not keep restarting modeld's dropped-frame filter
SHADOW_RESTS_MAX = 2
# and a run-wide budget of let-gos that neither a rest nor a clean stretch
# gives back. A phone that runs a clean SHADOW_CLEAN_SECONDS and then stumbles
# reaches neither the rest nor the cap above, and _shadow_back_off's
# STABLE_SECONDS reset hands it the quick retry every time: without this it
# would buy a handover every minute or two for the whole drive.
# SHADOW_RESTS_MAX streaks of SHADOW_LET_GO_MAX reach 9, so 12 never truncates
# the retry path the rests are for, and a phone that holds its frames never
# comes near it.
SHADOW_LET_GO_BUDGET = 12
# and no shadow is swapped in again while modeld still drops camera frames
# past half its lag limit
SHADOW_SWAP_DROP_RATIO = DROP_LIMIT / 2
# the panel's line for a link the large model may not drive over once the
# shadow is off for the run (SHADOW_RESTS_MAX rests spent)
SHADOW_OFF = 'not running in shadow again until modeld restarts'
# and while it rests between streaks (SHADOW_REST_QUIET), which comes back
SHADOW_REST = 'the large model in shadow is resting; it tries again shortly'
# a ready link that waits for nothing in control says so this often, with how
# long it has been ready and what is in control (control_said); the first
# line once it has waited this long. A drive with MADS on all the way is a
# drive of this line, not of silence
GATED_LOG_PERIOD = 60.0
# -- both models on every frame (JoiningModelState(warm_handback=True); off by
# default, and off is main's frame path call for call) ---------------------------
# Why the large model in _big runs in shadow when its link may drive: until it
# takes over (_proven), not for good. A small model reset at a hand-back plans
# 13 to 20 m/s whatever the car does for its first 4 frames, and at a stop its
# 28th still planned 2.6 (the hand-back records of 1c5 to 1f9): 0.40 to 0.72
# m/s^2 of step in the steering command within 0.35 s (2026-11-21, 1f9). Warming
# it from the first late answer was too short: a silent phone is lost 4 frames
# after that. So it runs every frame. The two
# together are what a drive in shadow runs: 356 s of it (1dc, 1dd, 1e1) kept the
# driver monitoring model at 19.97 Hz over its worst 10 s, with no frame dropped
BESIDE = 'beside the small model until the two agree'
# the small model's end into a frame the large one drives, past which that frame
# is late whatever the phone does. Over it as a shadow is over its budget
# (ShadowBudget) and the small model rests this long, then starts from a reset
WARM_FRAME_BUDGET = 0.046
WARM_REST = 10.0
# The large model takes over on this many answers in time, running: its whole
# history (5 s) is real frames by then. Once it has fallen behind or been lost
# while it drove, however often, on 95 % of its last 25 s in time instead: of
# the last PROOF_WINDOW answers no more than PROOF_LATE late, and none in the
# last second (AGREE_FRAMES, as the agreement asks for anyway). Half the share
# that hands it back (model_state.HOLDS_ALLOWED). It was 25 s without a late
# one, then 60: a phone 3 % late in bursts never has that (2026-12-30: 37 s at
# best), and after its second hand-back it sat out the last 35 minutes
PROOF_FRAMES = 100
PROOF_WINDOW, PROOF_LATE = 500, 25
# With the fallback gate off (`fallback_gate`) it is what it was: this many
# times more of them for each time, to a minute. The waits between tries
# (REJOIN_DELAY_UP) and the comma's cost (SHADOW_STEP_BUDGET) are what they
# were with it: the three decide together when it drives
PROOF_GROWS, PROOF_MOST = 5, 1200
# and, with something in control, once the two have agreed this many frames
# running. On what modeld would publish of either: the steering as lateral
# acceleration (m/s^2, at no less than SPEED_FLOOR m/s), the acceleration, the
# stop. 0.25 m/s^2 over the fade is what the small model's own steering moves by
# from one frame to the next on one in ten (1f8, 1f3, 1ed)
AGREE_FRAMES = 20
AGREE_LATERAL, AGREE_ACCEL, SPEED_FLOOR = 0.25, 0.3, 5.0
# And on the drive ahead, which tells a cold model from a warm one (it asks for
# no acceleration at 15 m/s too) and one that stops for a light from one that
# does not; the planner reads both off the plan. Speed (m/s) and side (m) over
# the first 1.9 s (15 points), and the whole 10 s path (m), as much as each may
# be apart with the car standing and what is added per m/s of its speed
AGREE_POINTS = 15
AGREE_SPEED, AGREE_ASIDE, AGREE_APART = (0.5, 0.03), 0.5, (10.0, 3.0)
# From a handover on, what the last published steering was off the new model's
# goes out of it evenly over this many frames (half a second), at most this much
# of it (m/s^2; a small model just reset was 1.3 off, 1f9). The acceleration needs none: both models' action functions
# smooth it from the last published one (LONG_SMOOTH_SECONDS, 0.3 s), as they do
# any change of their own mind, so a brake is as quick as either's always is
FADE_FRAMES = 10
FADE_LATERAL = 2.0
# the small model's published frames a hand-back logs the plan of
WARM_LOGGED = 4
# where the record reads a plan (modeld's parsed outputs['plan'], (1, 33, 15)):
# the forward speed and lateral position columns, and the point 2.2 s ahead
# (T_IDXS = 10 (i / 32)^2)
PLAN_VX, PLAN_Y, PLAN_2S = 3, 1, 15
PLAN_X, PLAN_POINTS = 0, 33


def plan_point(outputs) -> tuple[float, float, float] | None:
  """What a hand-back's record says of a frame's plan: its speed now and
  2.2 s ahead (m/s) and its lateral position 2.2 s ahead (m), or None for
  outputs without a finite plan of the shape modeld parses. Never raises: it
  runs on the frame thread, for the log alone."""
  try:
    plan = outputs['plan']
    point = (float(plan[0, 0, PLAN_VX]), float(plan[0, PLAN_2S, PLAN_VX]), float(plan[0, PLAN_2S, PLAN_Y]))
  except Exception:
    return None
  return point if all(math.isfinite(v) for v in point) else None


def said_points(points) -> str:
  """Plans as the record says them: speed now and 2.2 s ahead, lateral position 2.2 s ahead."""
  return '; '.join('no plan' if p is None else f'{p[0]:.1f}->{p[1]:.1f} m/s y {p[2]:+.2f} m' for p in points) or 'none'


def plan_of(outputs) -> np.ndarray | None:
  """The plan in a model's parsed outputs, one row a point, or None without a
  finite one of the shape modeld parses: nothing to compare is no agreement.
  A copy: what modeld does with the outputs after run() cannot reach it."""
  try:
    plan = np.array(outputs['plan'], dtype=np.float64)
  except Exception:
    return None
  if plan.ndim != 3 or plan.shape[:2] != (1, PLAN_POINTS) or plan.shape[2] <= PLAN_VX or not np.isfinite(plan).all():
    return None
  return plan[0]


def plans_differ(one, other, v_ego: float) -> str | None:
  """Why two plans of one frame (plan_of) are not the same drive ahead, from a
  car at this speed, or None when they are (AGREE_SPEED)."""
  if one is None or other is None:
    return 'no plan to compare'
  speed, aside = (float(np.abs(one[:AGREE_POINTS, at] - other[:AGREE_POINTS, at]).max()) for at in (PLAN_VX, PLAN_Y))
  apart = float(np.abs(one[:, PLAN_X] - other[:, PLAN_X]).max())
  if speed <= AGREE_SPEED[0] + AGREE_SPEED[1] * v_ego and aside <= AGREE_ASIDE and apart <= AGREE_APART[0] + AGREE_APART[1] * v_ego:
    return None
  return f'their plans are {speed:.1f} m/s and {aside:.2f} m to the side apart within 2 s, {apart:.0f} m after 10'


class ShadowBudget:
  """One of the shadow's frame times against its budget (SHADOW_COST_BUDGET,
  SHADOW_STEP_BUDGET), frame by frame: over when it is past `limit` on
  SHADOW_OVER_IN_A_ROW frames in a row, or when the p95 of the last
  SHADOW_BUDGET_WINDOW frames is (latency.percentile's nearest rank, judged
  from SHADOW_P95_FRAMES on). Constant time a frame, on the frame thread: the
  window's p95 is past the limit exactly when at least n - round(0.95 (n - 1))
  of its n frames are."""

  def __init__(self, limit: float):
    self.limit = limit
    self.window: deque = deque(maxlen=SHADOW_BUDGET_WINDOW)
    self.over = 0        # frames in the window past the limit
    self.in_a_row = 0

  def add(self, value: float) -> str | None:
    """One frame's time, in seconds: why it is over its budget, or None."""
    window = self.window
    if len(window) == window.maxlen and window[0] > self.limit:
      self.over -= 1   # the oldest goes with this append
    window.append(value)
    past = value > self.limit
    self.over += past
    self.in_a_row = self.in_a_row + 1 if past else 0
    if self.in_a_row >= SHADOW_OVER_IN_A_ROW:
      return f"{value * 1e3:.1f} ms, past {self.limit * 1e3:.0f} ms {self.in_a_row} frames in a row"
    n = len(window)
    if n >= SHADOW_P95_FRAMES and self.over >= n - round(0.95 * (n - 1)):
      return f"p95 {percentile(list(window), 0.95) * 1e3:.1f} ms over {n} frames, past {self.limit * 1e3:.0f} ms"
    return None

  def said(self) -> str:
    """p50, p95 and max of the window, for the log (a sort: not every frame)."""
    if not self.window:
      return 'no frames counted yet'
    values = list(self.window)
    return (f"p50 {percentile(values, 0.5) * 1e3:.1f} p95 {percentile(values, 0.95) * 1e3:.1f} "
            f"max {max(values) * 1e3:.1f} ms")

  def p95_ms(self) -> float | None:
    """The window's p95 in ms, for the runtime record: read on the writer's
    thread, from a copy taken whole (deque.copy, under the GIL)."""
    window = self.window.copy()
    return round(percentile(list(window), 0.95) * 1e3, 1) if window else None


class ShadowBuf:
  """A camera buffer as the large model in shadow is handed it: its bytes
  (`data`) a read-only view, so a write raises rather than reach the small
  model's frame; anything else it has read through. JetlinkModelState reads
  only the bytes' address (model_state._address), which is the same."""
  __slots__ = ('_buf', 'data')

  def __init__(self, buf):
    self._buf = buf
    self.data = memoryview(buf.data).toreadonly()

  def __getattr__(self, name):
    if name.startswith('_'):
      raise AttributeError(name)
    return getattr(self._buf, name)


def _copied(values: dict) -> dict:
  """A frame's inputs or transforms as the large model in shadow is handed
  them: a dict of its own, every array in it a copy (a few dozen floats)."""
  return {key: value.copy() if hasattr(value, 'copy') else value for key, value in values.items()}


def _said_error(e: BaseException) -> str:
  """An exception as a log line says it; never raises (its str() may)."""
  try:
    return f'{type(e).__name__}: {e}'
  except Exception:
    return type(e).__name__


class Retired(NamedTuple):
  """A large model the frame thread let go of, for the join thread to say
  goodbye to: its model state, or the bare client of a build that failed; why
  (LOST, BEHIND, ...); what decided it, as the log says it; whether it drove."""
  model: Any
  why: str
  rule: str = ''
  drove: bool = False


def link_up(model) -> bool:
  """Whether the link of a large model, or of a bare client, still carries."""
  return not getattr(getattr(model, 'client', model), 'dead', True)


def leaving(gone: Retired, up: bool, ago: float | None = None) -> dict:
  """Why the comma let go of a large model, as its leave says it to the server
  (JetlinkClient.leave): `reason`, which a server logs as it is, says whose the
  fault was, whether it drove and what decided it; `cause`, `driving` and `rule`
  are the same for one that words it itself. `ago` is for a lost link, said
  over the next one: how long before (s)."""
  # a why without words goes as it is: this runs on the join thread, which must
  # not die of one
  cause, words = FAILED if gone.why == LOST and up else LEAVING.get(gone.why, ('other', gone.why))
  rule = str(gone.rule)[:200]   # an error's text can be any length
  said = f"{words} while {'' if gone.drove else 'not '}driving"
  said += '' if ago is None else f', {ago:.0f} s ago'
  said += f' ({rule})' if rule else ''
  out = {'reason': said, 'cause': cause, 'driving': gone.drove, 'rule': rule}
  return out if ago is None else {**out, 'ago_s': round(ago, 1)}


def rejoin_delay(failures: int, most: float) -> float:
  """The wait before the next try after so many failures running. The doubling
  stops well past `most`: a float has no 2 ** 1024, which is three hours of
  tries REJOIN_DELAY_UP apart, and this runs on the frame thread."""
  if failures <= QUICK_RETRIES:
    return REJOIN_DELAY_QUICK
  return min(REJOIN_DELAY * 2 ** min(failures - QUICK_RETRIES - 1, 10), most)


def ethernet_carrier() -> bool | None:
  """Whether the USB Ethernet adapter that carries a phone's cable has its
  carrier (the wire to the phone's own adapter), as the owner's live status
  record has it; None while the record says no adapter, is not live, or does
  not read. One tmpfs read, for a link loss's line; never raises."""
  try:
    record = gadget.owner_status()
    if record is None or not gadget.owner_alive(record) or record.get('medium') != 'eth':
      return None
    eth = record.get('eth')
    return bool(eth.get('carrier')) if isinstance(eth, dict) else None
  except Exception:
    return None


class JoiningModelState:
  """Duck-types openpilot's modeld ModelState, with a second one inside.

  `progress` is where the join says what it is waiting on (status.Progress),
  `log` is cloudlog on a comma, and `in_control` the adapter's, asked before
  every frame; without one, the in_control last written stands. `name` is
  the catalog's name for a model's sha256, for the runtime record.
  `shadow` is the drive gate, (client) -> why the large model may not drive
  over that link, or None when it may, asked on the join thread for each
  link that is ready (link.drive_gate); without one, as by default, it may
  drive over any, and none of the shadow below ever runs. `event`, the
  structured log line, also takes the owner's link counters (jetlinkLink).
  `control_said`, the adapter's, () -> what is in control, for the line of a
  ready link that waits for nothing in control (GATED_LOG_PERIOD).
  `warm_handback` runs both models on every frame and moves the drive between
  them with something in control (BESIDE); it needs `reset_small`, and modeld
  to read its action function off the model (_action). Off, a swap waits for
  nothing in control and a hand-back starts the small model cold.
  `fallback_gate` is how a large model that has handed back gets to drive
  again (PROOF_WINDOW); off, as it did before there was one (PROOF_GROWS).
  """

  def __init__(self, small, connect, build, prepare=None, reset_small=None, *, progress, log, in_control=None,
               name=None, warm_handback=False, marks=None, event=None, shadow=None, control_said=None, fallback_gate=True):
    self._small = small
    self._active = small
    self._connect = connect
    self._build = build
    self._reset_small = reset_small
    self._progress = progress
    self._log = log
    # the phone's durable marks, one per process (parts.marks), and the log
    # sink for the idle telemetry line: cloudlog.event on a comma
    self._marks = marks
    self._event = event if event is not None else (lambda *args, **fields: None)
    # the owner's link counters go to a sink that was given, never the stand-in
    self._link_event = event
    self._link_logged_at = 0.0
    self._last_idle_logged = 0.0
    # one line if the marks path ever fails: the idle telemetry line still goes
    self._marks_error_logged = False
    # and one if the idle telemetry line itself cannot be emitted (a phone key
    # that collides with the line's own names is dropped, counted, never raised)
    self._idle_telemetry_errors = 0
    self._idle_telemetry_error_logged = False

    # whatever the swap would otherwise do on the frame loop, done now on
    # modeld's main thread before the frame loop exists; at the swap it costs
    # a 1.5 s frame
    if prepare is not None:
      try:
        t0 = time.monotonic()
        prepare()
        log.warning("jetlink: prepared the large model ahead of the swap in %.2f s", time.monotonic() - t0)
      except Exception:
        log.exception("jetlink: could not prepare the large model ahead of the swap")
        raise

    # handed over by the joining thread, consumed by the swap frame, which
    # builds the large model state from it. Only ever assigned under the lock
    self._joined: tuple[object, object] | None = None
    # a link is ready and waiting for the window. Kept true while a keepalive
    # ping has _joined out for a moment
    self._available = False
    # the large model state, from the swap until it hands back: always _active.
    # Only the frame thread assigns it
    self._big = None
    # what the frame thread let go of and why, for the join thread to say
    # goodbye to and close or keep. Assigned under the lock
    self._retired: Retired | None = None
    # and the join thread's own: one that went with its link, when, and what the
    # comma measured over it, to say first thing on the next (_say_lost)
    self._lost: tuple[float, Retired, dict] | None = None
    self._lock = threading.Lock()
    self._rejoin = threading.Event()
    self._rejoin.set()
    # earliest the join loop may try again. Without a backoff a fault that
    # recurs on the first frame after every swap is a connect, build and demote
    # every 700 ms for the drive, each costing modeld a 100 ms frame
    self._rejoin_at = 0.0
    self._failures = 0
    self._joined_at = 0.0
    # links lost and lag demotes after a swap this drive. Only a lost link
    # says anything about the cable
    self._drops = 0
    self._lags = 0
    # changes of the model that drives, and decisions to change it: modeld
    # compares it across run() (handovers)
    self._handovers = 0
    # what the large model fell behind by, set on the frame it did; the next
    # frame demotes
    self._lagging: str | None = None
    # modeld's share of dropped camera frames, for the frame about to run
    self._frame_drop_ratio = 0.0
    # set by the large model's first frame: the join thread clears the
    # progress, which is params IO and not the frame thread's
    self._announce = False
    # frames the small model has run since start
    self._small_frames = 0
    # whether the host had let go of the gadget when the last link was lost,
    # and whether this failure streak has already skipped a backoff for a replug
    self._host_left = False
    self._replugged = False

    # in control until the adapter says otherwise, so a swap can never happen
    # on no information
    self._in_control = True
    self._ask_in_control = in_control
    self._stop = threading.Event()

    # the drive gate, all of it unused without `shadow`: why the ready link's
    # large model may not drive (the join thread's, under the lock, beside
    # _joined), and the frame thread's from the swap: why the one in _big now
    # runs in shadow, its frames, answers and held frames, when it last said
    # so; and the gate's last error, said once
    self._ask_shadow = shadow
    self._shadow_why: str | None = None
    self._shadowing: str | None = None
    self._shadow_frames = self._shadow_answers = self._shadow_held = 0
    self._shadow_said = 0.0
    self._shadow_error: str | None = None
    # what its frames cost the small model's (SHADOW_COST_BUDGET: its link
    # work; SHADOW_STEP_BUDGET: the whole frame), made afresh at each swap
    self._shadow_cost = ShadowBudget(SHADOW_COST_BUDGET)
    self._shadow_step = ShadowBudget(SHADOW_STEP_BUDGET)
    # The shadow's own counts, apart from the drive's: its let-gos this
    # streak, its let-gos this modeld run (which no rest and no clean stretch
    # gives back: SHADOW_LET_GO_BUDGET), the lost links and the rest among
    # them, its backoff streak, when the shadow in _big was swapped in (a
    # clean stretch resets the streak), how many rests it has taken (0 ..
    # SHADOW_RESTS_MAX, the same number the panel and the record show), when
    # the current rest ends (monotonic, 0 for none), and why it is off --
    # resting, or off for the run -- or None. _failures, _drops and _lags are
    # the drive's: state()'s 'retrying', the panel's blame on the cable and a
    # driving model's backoff, which a shadow, never in control, moves none
    # of. All the frame thread's; the record writer and the join thread read
    # them
    self._shadow_let_gos = self._shadow_drops = self._shadow_lags = self._shadow_failures = 0
    self._shadow_let_gos_run = 0
    self._shadow_off: str | None = None
    self._shadow_since = 0.0
    self._shadow_rests = 0
    self._shadow_rest_until = 0.0
    # whether a ready shadow held back from its swap (SHADOW_SWAP_DROP_RATIO)
    # has been said, once a wait
    self._shadow_wait_said = False
    # what is in control, for a ready link's line while it waits for nothing
    # in control, and the seconds ready links waited for that this run: the
    # join thread's keepalive samples it once a KEEPALIVE_PERIOD (jetlinkLink)
    self._ask_control_said = control_said
    self._ready_gated_s = 0.0

    # whether the large model has produced a frame; a first inference that
    # fails never announces readiness. Travels in modelV2.big and
    # modelDataV2SP, not a param: a chestnut's load is over once, this never is
    self._loading = True

    # the runtime record's: when the large model's last answer (not a held
    # frame) came, and a wake for its writer on a hand-back and the first
    # answer. The frame thread assigns them and nothing else; the writer
    # thread reads the rest itself. The path is taken now, so a test's stays
    # its own
    self._output_at = 0.0
    self._record = threading.Event()
    self._record_path = gadget.MODELD
    self._name = name

    # both models on every frame (BESIDE), all of it the frame thread's, as _big
    # is, and unused without `warm_handback`. _may_drive: the large model in
    # shadow is one that may take over, its link's gate said so; _on_time and
    # _agreed: its answers running that came in time and that agreed; _lately
    # and _late: whether each of its last PROOF_WINDOW answers was late, and how
    # many were; _other: the model that does not drive and its answer to this
    # frame, for the action read; _history: the small model's frames since its last reset, 0
    # when a gap in them wants one; _warm_off and _warm_again: why it does not
    # run beside a driving large model, and until when; _own: each model's last
    # own acceleration, by whether it is the small one's (_own_action); _fade
    # and _offset: the frames left of a handover's fade, and the curvature it
    # takes out
    self._both = bool(warm_handback) and reset_small is not None
    self._may_drive = False
    self._on_time = self._agreed = 0
    self._lately: deque = deque(maxlen=PROOF_WINDOW)
    self._late = 0
    # `fallback_gate`, and what of a frame beside the small model it counts as
    # the comma's (SHADOW_STEP_BUDGET), as the log calls it
    self._fallback_gate = bool(fallback_gate)
    self._step_of = 'the frame less its wait' if self._fallback_gate else 'the frame with its wait'
    self._other: tuple | None = None
    self._history = 0
    self._warm_off: str | None = None
    self._warm_again = 0.0
    self._warm_time = ShadowBudget(WARM_FRAME_BUDGET)
    self._fade = 0
    self._offset: float | None = None
    self._own: dict[bool, float] = {}
    # how far apart the two models' actions were lately, for the log
    self._apart: deque = deque(maxlen=200)
    self._apart_agreed = 0
    self._apart_said = 0.0
    self._action_error: str | None = None
    # a hand-back's record of the small model's first frames after it, and the
    # plans before it: the large model's last, and the small model's of it
    self._cold: dict | None = None
    self._big_point = self._small_point = None
    if self._both:
      # modeld_v2 reads it off the model every frame; without this, off the one that drives (__getattr__)
      self.get_action_from_model = self._action
    # what a link timeout is measured against (linkdiag), for the log alone:
    # the frame thread's id, read here on modeld's main thread, the join
    # thread's, set by it, and a frame-path failure for the join thread
    self._diag = LinkDiag()
    self._frame_tid = threading.get_native_id()
    self._join_tid: int | None = None
    self._loss: tuple | None = None
    if warm_handback and reset_small is None:
      log.warning("jetlink: no reset of the small model to warm it from; every hand-back starts it cold")

    self._thread = threading.Thread(target=self._join_loop, daemon=True)
    self._thread.start()
    self._writer = threading.Thread(target=self._write_loop, daemon=True)
    self._writer.start()

  # -- what modeld reads ------------------------------------------------------
  # A read not defined here follows the model that is driving (__getattr__):
  # vision_input_names, and modeld_v2's constants, smoothing and action
  # function, which sunnypilot keeps on the ModelState so a custom small bundle
  # can carry its own. Swaps and demotes happen inside run(), so what is read
  # after it belongs to the model whose output it is. What the loop writes
  # lands on both, but for what only this reads. The frame's inputs are built
  # for the small bundle (SMALL_READS, off the small model whichever drives);
  # the large model reads the desire under any name and the loop always
  # supplies what it needs, so a swap can land on any frame

  @property
  def big_model_available(self) -> bool:
    """Connected and waiting to switch: what big_model_state calls ready, and
    what the driver is offered."""
    return not self._stop.is_set() and self._available and self._active is self._small

  @property
  def chestnut(self) -> bool:
    # modelV2.big. False while proxying, as the small model would report
    return getattr(self._active, 'chestnut', False)

  @property
  def handovers(self) -> int:
    """Moves on every swap and demote, and on the frame that decides a lag
    demote. modeld resets its dropped-frame filter when this changes across
    run(), so the stall of a handover is not lag, as for a chestnut's fallback.
    A count and not modelV2.big: a swap whose first frame fails and demotes in
    the same run() leaves `chestnut` as it was."""
    return self._handovers

  @property
  def big_model_state(self) -> str:
    """modelDataV2SP.acceleratorState, one of its enum names (STATES)."""
    if self._stop.is_set():
      return 'unavailable'
    if self._active is not self._small:
      return 'running'
    if self._shadowing is not None:
      # built and answering, and it never lands (the drive gate). Not 'ready',
      # which offers the driver a switch there is none of
      return 'joining'
    if self.big_model_available:
      # nothing left to wait for but a window. The icon says so rather than
      # pulsing "loading" for the rest of a drive with no stop in it
      return 'ready'
    return 'retrying' if self._failures else 'joining'

  @property
  def client(self):
    # read by the status publisher on every send, so the telemetry follows the link
    return getattr(self._active, 'client', None)

  @property
  def lat_delay(self):
    return self._active.lat_delay

  @lat_delay.setter
  def lat_delay(self, value):
    # modeld writes this every frame. Set on both, so a model that joins
    # mid-drive does not start on a stale delay
    self._small.lat_delay = value
    if self._active is not self._small:
      self._active.lat_delay = value

  @property
  def PLANPLUS_CONTROL(self):
    return self._active.PLANPLUS_CONTROL

  @PLANPLUS_CONTROL.setter
  def PLANPLUS_CONTROL(self, value):
    self._small.PLANPLUS_CONTROL = value
    if self._active is not self._small:
      self._active.PLANPLUS_CONTROL = value

  @property
  def frame_drop_ratio(self) -> float:
    return self._frame_drop_ratio

  @frame_drop_ratio.setter
  def frame_drop_ratio(self, value):
    # modeld's frameDropPerc / 100, written before every run(). Read here, by
    # the lag rule; no small model reads it
    self._frame_drop_ratio = value

  @property
  def in_control(self) -> bool:
    return self._in_control

  @in_control.setter
  def in_control(self, value):
    # openpilot or MADS in control, by openpilot's own messages, asked before
    # every run(): the swap waits for False. Not a thread polling selfdrived:
    # that wakes ~300 times a second and takes 6 to 11 % of a core inside modeld
    self._in_control = value

  def __getattr__(self, name):
    # Only for names this class does not define, so a read that a comma or
    # sunnypilot sync adds is not an AttributeError on the frame thread (modeld
    # re-raises it and is dead for the drive). Reads only; a write lands on
    # this object alone, so each one modeld makes has its own setter above
    if name.startswith('_'):
      # also what keeps __init__ from recursing before _active exists
      raise AttributeError(name)
    # a small model without one of SMALL_READS has none, whichever drives
    return getattr(self._small if name in SMALL_READS else self._active, name)

  # -- the frame path ---------------------------------------------------------

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    if self._ask_in_control is not None:
      self.in_control = self._ask_in_control()
    if self._lagging is not None:
      # the last frame was the large model's last, published as it came
      rule, self._lagging = self._lagging, None
      self._demote(BEHIND, rule)
    elif self._active is not self._small and self._frame_drop_ratio > DROP_LIMIT:
      # modeld is behind the large model; this frame is the small model's
      self._log.warning("jetlink: modeld dropped %.2f %% of camera frames behind the large model, "
                        "the small model drives from this one", self._frame_drop_ratio * 100)
      self._demote(DROPPED, f'{DROPPED}, {self._frame_drop_ratio * 100:.2f} %')
    elif self._shadowing is not None and self._frame_drop_ratio > DROP_LIMIT:
      # a shadow costs modeld its frames too: let go before selfdrived's lag
      # limit, the small model's frames are the drive
      self._log.warning("jetlink: modeld dropped %.2f %% of camera frames with the large model in shadow; "
                        "letting it go", self._frame_drop_ratio * 100)
      self._let_go(DROPPED, f'{DROPPED}, {self._frame_drop_ratio * 100:.2f} %')
    self._other = None
    if self._may_drive and self._proven():
      self._take_over()
    self._maybe_swap()
    if self._active is self._small:
      self._small_frames += 1
      if self._shadowing is not None:
        return self._run_shadow(bufs, transforms, inputs, after_enqueue)
      return self._run_small(bufs, transforms, inputs, after_enqueue)
    return self._run_big(bufs, transforms, inputs, after_enqueue)

  def _run_small(self, bufs, transforms, inputs, after_enqueue):
    """A frame the small model drives: kept for a hand-back's record while
    one is being taken (_cold), else its run() alone. A shadow's frames are
    this same call, so its small model's frame is the one run() would make."""
    self._history += 1
    if self._cold is not None:
      return self._run_small_recorded(bufs, transforms, inputs, after_enqueue)
    return self._small.run(bufs, transforms, inputs, after_enqueue)

  def _run_big(self, bufs, transforms, inputs, after_enqueue):
    big = self._big
    if self._warm_off is not None and time.monotonic() >= self._warm_again:
      self._warm_off = None
    if self._both and self._warm_off is None:
      return self._run_big_warm(big, bufs, transforms, inputs, after_enqueue)
    started = time.monotonic()
    try:
      result = big.run(bufs, transforms, inputs, after_enqueue)
    except Exception as e:
      return self._fall_back(e, bufs, transforms, inputs, started)
    return self._ran_big(big, result)

  def _fall_back(self, e, bufs, transforms, inputs, started, ran=None):
    """The large model failed on this frame: back to the small model, which
    drives it. Called inside the except clause, whose exception is logged.
    `ran` is the small model's own output for this frame, from a warm run in
    the large model's wait, published rather than run again: a second run of
    one camera frame would put it in the small model's history twice."""
    failed = time.monotonic()
    # for the join thread's timeout line (_timed_out): one store, no read
    self._loss = (e, failed)
    self._log.exception("jetlink: large model failed mid-drive, back to the small model")
    self._demote(BAD_OUTPUT if isinstance(e, P.NotFinite) else LOST, _said_error(e))
    demoted = time.monotonic()
    if ran is not None:
      self._log.warning("jetlink: fallback frame %.0f ms: link with the small model's warm run in its wait %.0f, "
                        "demote %.0f; its warm output is this frame's", (demoted - started) * 1e3,
                        (failed - started) * 1e3, (demoted - failed) * 1e3)
      self._recorded(ran)
      return ran
    # re-run the frame rather than propagate: modeld's fallback is permanent,
    # this one is retryable. after_enqueue is dropped, the large model may
    # already have called it
    self._history += 1
    result = self._small.run(bufs, transforms, inputs, None)
    # all of it is one modeld frame, 42 to 107 ms measured with the small
    # model warm. The dropped camera frames are forgiven
    # (modeld sees the model change), but the log should say which part it was
    done = time.monotonic()
    self._log.warning("jetlink: fallback frame %.0f ms: link %.0f, demote %.0f, small model %.0f",
                      (done - started) * 1e3, (failed - started) * 1e3,
                      (demoted - failed) * 1e3, (done - demoted) * 1e3)
    self._recorded(result)
    return result

  # -- both models on every frame (BESIDE); none of it runs without `warm_handback` --

  def _run_big_warm(self, big, bufs, transforms, inputs, after_enqueue):
    """A frame the large model drives, the small model beside it: the large
    model's frame goes on the link first, the small model runs this frame
    unpublished in the wait, and the large model's answer is collected after
    (JetlinkModelState's prepare, send and end, as its run() makes them). The
    large model's frame keeps its own rules: its wait is HOLD_FRAME from its
    warp's start whatever the small model took, so the small model's time
    comes out of the wait, and a reply that came in the meantime is read. A
    failure of the small model's run is its own alone (_warm_run); a failure
    of the large model's is a hand-back, whose frame is the small model's run
    of it, already made or made now."""
    started = time.monotonic()
    try:
      big.prepare(bufs, transforms, inputs)
      big.send(after_enqueue is not None)
    except Exception as e:
      # before the small model ran this frame: it runs it now, published
      return self._fall_back(e, bufs, transforms, inputs, started)
    ran = self._warm_run(bufs, transforms, inputs, started)
    try:
      result = big.end(after_enqueue)
    except Exception as e:
      return self._fall_back(e, bufs, transforms, inputs, started, ran)
    if ran is not None and not getattr(big, 'held', False):
      self._other = (self._small, ran)
    return self._ran_big(big, result)

  def _warm_run(self, bufs, transforms, inputs, started: float):
    """The small model's unpublished run of this frame, from a reset when its
    history has a gap. Never raises: a failure, or a run that keeps ending past
    WARM_FRAME_BUDGET, rests it (WARM_REST), and a hand-back meanwhile resets
    it. None when it did not run."""
    try:
      if self._history == 0:
        self._reset_small()
      out = self._small.run(bufs, transforms, inputs, None)
    except Exception:
      self._log.exception("jetlink: the small model failed beside the large one")
      self._warm_stop('its run failed')
      return None
    self._history += 1
    self._small_point = plan_point(out)
    if (over := self._warm_time.add(time.monotonic() - started)) is not None:
      self._warm_stop(f'it ended too late in the large model\'s frame: {over}')
    return out

  def _warm_stop(self, why: str) -> None:
    self._warm_off, self._warm_again = why, time.monotonic() + WARM_REST
    self._warm_time, self._history = ShadowBudget(WARM_FRAME_BUDGET), 0
    self._log.warning("jetlink: the small model does not run beside the large one for %.0f s: %s", WARM_REST, why)

  def _proven(self) -> bool:
    """May the large model beside the small one drive this frame? It has kept
    up, for PROOF_FRAMES or over PROOF_WINDOW, and, with something in control,
    the two agree."""
    handed_back = self._drops + self._lags
    if handed_back and self._fallback_gate:
      kept_up = len(self._lately) == PROOF_WINDOW and self._late <= PROOF_LATE and self._on_time >= AGREE_FRAMES
    else:
      kept_up = self._on_time >= min(PROOF_FRAMES * PROOF_GROWS ** handed_back, PROOF_MOST)
    return kept_up and (self._agreed >= AGREE_FRAMES or not self._in_control)

  def _answered(self, late: bool) -> None:
    """One more frame of the large model beside the small one, its answer late
    or not, for _proven. Constant time a frame, as ShadowBudget."""
    if len(self._lately) == self._lately.maxlen:
      self._late -= self._lately[0]   # the oldest goes with this append
    self._lately.append(late)
    self._late += late
    self._on_time = 0 if late else self._on_time + 1

  def _take_over(self) -> None:
    """The large model beside the small one drives, from this frame. The small
    model runs on beside it."""
    big = self._big
    self._shadowing, self._may_drive = None, False
    big.io_wait = None          # it waits as a driving one does
    big.telemetry_mode = 'drive'
    big.lat_delay = getattr(self._small, 'lat_delay', big.lat_delay)
    self._active = big
    self._warm_off, self._warm_time = None, ShadowBudget(WARM_FRAME_BUDGET)
    self._cold = None
    self._fade, self._offset = FADE_FRAMES, None
    self._handed_over()
    self._log.warning("jetlink: the large model takes over: its last %d answers were in time, %d of the last %d late, and the last %d "
                      "agreed with the small model (%s)", self._on_time, self._late, len(self._lately), self._agreed,
                      'in control' if self._in_control else 'nothing in control')

  def _action(self, model_output, prev_action, lat_action_t, long_action_t, v_ego, *args, **kwargs):
    """modeld's action read: the driving model's own, what is left of a
    handover's difference in its steering (_faded). It is also where the two models'
    answers to one frame are compared (_compare), as what modeld would publish
    of either. Neither ever costs modeld its action."""
    asked = (model_output, prev_action, lat_action_t, long_action_t, v_ego)
    action = self._active.get_action_from_model(*asked, *args, **kwargs)
    for due, step in ((self._fade > 0, lambda: self._faded(action, prev_action, v_ego)),
                      (self._other is not None, lambda: self._compare(*asked))):
      try:
        if due:
          step()
      except Exception as e:
        self._agreed = 0
        # once per distinct error: this runs 20 times a second
        if self._action_error != (text := _said_error(e)):
          self._action_error = text
          self._log.exception("jetlink: the two models' actions could not be compared or faded; the driving model's goes as it is")
    return action

  def _compare(self, model_output, *asked) -> None:
    """Do the two models agree on this frame (AGREE_FRAMES)? On what each
    asks for itself, without the caller's corrections."""
    (model, output), self._other = self._other, None
    mine, its = self._own_action(self._active, model_output, *asked), self._own_action(model, output, *asked)
    aside = abs(its.desiredCurvature - mine.desiredCurvature) * max(asked[-1], SPEED_FLOOR) ** 2
    along = abs(its.desiredAcceleration - mine.desiredAcceleration)
    if not math.isfinite(aside + along):
      self._own.clear()   # or it would stay in the smoothing
      why = 'an action that is not finite'
    elif aside > AGREE_LATERAL or along > AGREE_ACCEL:
      why = f'{aside:.2f} m/s2 of steering and {along:.2f} of acceleration apart'
    elif bool(its.shouldStop) != bool(mine.shouldStop):
      why = 'one stops and the other does not'
    else:
      why = plans_differ(plan_of(model_output), plan_of(output), asked[-1])
    self._agreed = 0 if why else self._agreed + 1
    self._apart.append((aside, along))
    self._apart_agreed += why is None
    if (now := time.monotonic()) - self._apart_said >= SHADOW_LOG_PERIOD:
      # a drive's record of how far apart the two are, moving
      steer, accel = (sorted(v) for v in zip(*self._apart, strict=True))
      self._log.warning("jetlink: the %s model drives, the other beside it: the two agreed on %d of the last %d frames; steering p50 "
                        "%.2f p95 %.2f m/s2 apart, acceleration p50 %.2f p95 %.2f; now %s",
                        'small' if self._active is self._small else 'large', self._apart_agreed, len(self._apart),
                        percentile(steer, 0.5), percentile(steer, 0.95), percentile(accel, 0.5), percentile(accel, 0.95), why or 'agreed')
      self._apart.clear()
      self._apart_agreed, self._apart_said = 0, now

  def _own_action(self, model, output, prev_action, *asked):
    """What `model` asks for on this frame, its acceleration smoothed from its
    own last one: from the published one, the same for both, the smoothing
    would hide all but a sixth of what the two are apart."""
    small = model is self._small
    last = SimpleNamespace(desiredCurvature=prev_action.desiredCurvature,
                           desiredAcceleration=self._own.get(small, prev_action.desiredAcceleration))
    action = model.get_action_from_model(output, last, *asked)
    self._own[small] = action.desiredAcceleration
    return action

  def _faded(self, action, prev_action, v_ego: float) -> None:
    """Take what is left of a handover's difference out of this frame's
    steering: the last published curvature's distance from the new model's
    first, added back to the new model's and gone in FADE_FRAMES, so it follows
    the new model into a curve. It is always between the last published one and
    the new model's own: it never steers where neither did, as it would once a
    first frame that was wrong is over."""
    self._fade -= 1
    new, last = action.desiredCurvature, prev_action.desiredCurvature
    if self._offset is None:
      per = max(v_ego, SPEED_FLOOR) ** 2
      if not math.isfinite(last - new):
        self._fade = 0
        return
      self._offset = min(max(last - new, -FADE_LATERAL / per), FADE_LATERAL / per)
      self._log.warning("jetlink: at the handover the steering was %+.2f m/s2 off the new model's, faded over %d frames",
                        (last - new) * per, FADE_FRAMES)
    # a float: a message takes no numpy number, and modeld's speed or a model's answer may be one
    action.desiredCurvature = float(min(max(new + self._offset * self._fade / FADE_FRAMES, min(last, new)), max(last, new)))

  def _run_small_recorded(self, bufs, transforms, inputs, after_enqueue):
    """The small model's frame after a hand-back, its plan kept for the record."""
    result = self._small.run(bufs, transforms, inputs, after_enqueue)
    self._recorded(result)
    return result

  def _recorded(self, result) -> None:
    """The hand-back's record, said once it has WARM_LOGGED of the small
    model's published frames: warm or cold, both models' plans before it, and
    the plans of those frames."""
    cold = self._cold
    if cold is None:
      return
    cold['after'].append(plan_point(result))
    if len(cold['after']) < WARM_LOGGED:
      return
    self._cold = None
    self._log.warning("jetlink: hand-back record (%s): the small model was %s. Before it the small model planned %s, the large one "
                      "%s; its first %d published frames %s", cold['why'], cold['was'], said_points([cold['small']]),
                      said_points([cold['big']]), len(cold['after']), said_points(cold['after']))

  def _ran_big(self, big, result):
    """After a frame the large model drove and answered or held."""
    if self._both:
      self._big_point = plan_point(result)
    if not getattr(big, 'held', False):
      self._output_at = time.monotonic()
    if self._loading:
      # a connected engine can still fail its first inference; only announce
      # readiness after a frame the caller can publish
      self._loading = False
      self._announce = True
      self._rejoin.set()
      self._record.set()
      self._log.warning("jetlink: large model joined mid-drive, modelV2.big is now true")
    if big.behind:
      # this frame's output is published as it came; its stall is forgiven now
      self._lagging = big.behind
      self._handed_over()
      self._log.warning("jetlink: large model %s, the small model drives from the next", big.behind)
    return result

  # -- the drive gate's shadow (`shadow`); none of it runs without one ---------

  def _run_shadow(self, bufs, transforms, inputs, after_enqueue):
    """A frame with the large model in shadow (the drive gate): the small
    model drives it, whatever is in control, and the large model never takes
    over. The large model's frame goes on the link first and its answer is
    collected after the small model's run (prepare, send and end, as its
    run() makes them), so the link carries every frame and the host works
    through the small model's run; one without the split runs whole, first.
    Its frames keep their own rules (model_state: HOLD_FRAME, behind), and
    its output goes nowhere. Let go unpublished when a frame fails (lost, or
    not finite), it falls behind, or it costs the small model's frame past
    its budget (SHADOW_COST_BUDGET, SHADOW_STEP_BUDGET), as a driving one
    hands back.

    The small model's frame is the one run() makes, by the same call
    (_run_small), on what modeld handed this frame as it was handed it: the
    large model gets copies of the inputs and transforms and the camera
    buffers read-only (ShadowBuf), so nothing it does before the small
    model's run or after it reaches what is published. Its waits on the link
    are bounded at the swap (io_wait, SHADOW_IO_WAIT)."""
    big = self._big
    out = None
    first = self._shadow_frames == 0
    split = all(callable(getattr(big, name, None)) for name in ('prepare', 'send', 'end'))
    started = time.monotonic()
    try:
      seen = ({name: ShadowBuf(buf) for name, buf in bufs.items()}, _copied(transforms), _copied(inputs))
      if split:
        big.prepare(*seen)
        big.send()
      else:
        out = big.run(*seen, None)
    except Exception as e:
      # before the small model ran this frame: it runs it now
      self._let_go_failed(e)
      return self._run_small(bufs, transforms, inputs, after_enqueue)
    sent = time.monotonic()
    result = self._run_small(bufs, transforms, inputs, after_enqueue)
    ran = time.monotonic()
    if split:
      try:
        out = big.end()
      except Exception as e:
        self._let_go_failed(e)
        return result
    done = time.monotonic()
    self._shadow_frames += 1
    late = bool(getattr(big, 'held', False))
    self._answered(late)
    if late:
      self._shadow_held += 1
      self._agreed = 0
    else:
      # the runtime record's last answer, as for one that drives; its
      # `active` stays False, so no reader takes it for driving
      self._shadow_answers += 1
      self._output_at = time.monotonic()
      if any(np.any(value[1:]) for key, value in inputs.items() if key.startswith('desire')):
        # a lane change or a turn is asked for, by a pulse the large model may
        # have come too late for: no agreement counts until it is over
        self._agreed = 0
      elif self._may_drive:
        self._other = (big, out)
    if (behind := getattr(big, 'behind', None)) is not None:
      self._log.warning("jetlink: large model %s in shadow (%s); letting it go", behind, self._shadowing)
      self._let_go(BEHIND, behind)
      return result
    if self._shadow_frames > SHADOW_SETTLING_FRAMES:
      # Both counted every frame, so their windows are the same frames. What
      # it costs is the work it cannot avoid (the warp and the sendmsg before
      # the small model's run) plus whatever its end() waited PAST the hold it
      # is allowed (SHADOW_IO_WAIT). A reply that simply had not landed when
      # the small model finished is a held frame -- the shadow's normal case,
      # counted by the model's own hold rules -- and charging its whole wait
      # here made the budget one no healthy phone can meet: on the 2026-12-13
      # drive warp+send was 5.4 ms and the hold 5.0 ms, so every held frame
      # read 10.4-12.3 ms against the 10 ms budget and the shadow was let go
      # three times in 2.5 minutes.
      allowed = getattr(big, 'io_wait', None) or 0.0
      work = (sent - started) + max(0.0, (done - ran) - allowed) if split else done - started
      cost = self._shadow_cost.add(work)
      # and the whole frame, less the wait itself, late answer or not: with it
      # a frame whose answer is late ends at the hold, which is this budget.
      # With the fallback gate off it is in there, as it was
      step = self._shadow_step.add(done - started - (getattr(big, 'waited', 0.0) if self._fallback_gate else 0.0))
      if cost is not None or step is not None:
        rule = ' and '.join(f'{what} {over}' for what, over in (('its link work', cost), (self._step_of, step)) if over)
        self._log.warning("jetlink: large model in shadow (%s) costs the small model's frame too much: %s; letting "
                          "it go", self._shadowing, rule)
        self._let_go(COSTLY, rule)
        return result
    now = time.monotonic()
    if self._shadow_let_gos and now - self._shadow_since >= SHADOW_CLEAN_SECONDS:
      # It has held a clean stretch: the next let-go starts a new streak, not
      # the third of one. A fast frame once (a warp, a scheduling blip, a hot
      # phone for a moment) must not decide the rest of the drive.
      self._shadow_let_gos = 0
      self._shadow_since = now
      self._log.warning("jetlink: the large model has run in shadow %.0f s without a let-go; its streak starts over",
                        SHADOW_CLEAN_SECONDS)
    if first or now - self._shadow_said >= SHADOW_LOG_PERIOD:
      self._shadow_said = now
      self._log.warning("jetlink: large model in shadow, not driving (%s): %d frames, %d answered, %d held, %d of the last %d "
                        "late; its link work %s, %s %s", self._shadowing, self._shadow_frames, self._shadow_answers,
                        self._shadow_held, self._late, len(self._lately), self._shadow_cost.said(), self._step_of,
                        self._shadow_step.said())
    return result

  def _let_go_failed(self, e: Exception) -> None:
    """The large model in shadow raised: lost, or an answer that is not
    finite. Called inside the except clause, whose exception is logged. A
    timeout goes to the join thread's jetlinkTimeout line, as a driving
    one's does (_fall_back)."""
    self._loss = (e, time.monotonic())
    self._log.exception("jetlink: large model failed in shadow, unpublished; the small model drives on")
    self._let_go(BAD_OUTPUT if isinstance(e, P.NotFinite) else LOST, _said_error(e))

  def _let_go(self, why: str, rule: str) -> None:
    """The large model in shadow goes, unpublished: retired for the join
    thread to say goodbye to (a live link is kept for the next attempt) and
    backed off on the shadow's own streak (_shadow_back_off). The small model
    drove every frame of it, so its history is whole and is kept: nothing is
    reset, recorded, warmed or faded, and nothing the driver or a hand-back
    sees moves. It is counted as the shadow's own (a lost link as a drop, the
    rest as lags), never in the drive's _drops and _lags, which name the
    cable on the panel, nor its _failures, which read 'retrying' and back a
    driving model off; _loading, which only a driving model's first answer
    clears, is True throughout a shadow and left so. The frame's stall is
    forgiven as at the shadow's swap (handovers: modeld restarts its
    dropped-frame filter), and SHADOW_LET_GO_MAX of them in a streak put it on
    a SHADOW_REST_QUIET rest, after which it is tried again on the same link;
    when its SHADOW_RESTS_MAX rests are spent, or its SHADOW_LET_GO_BUDGET
    let-gos for the run are (which a rest or a clean stretch does not give
    back), it is off until modeld restarts, since each forgiveness would hide
    lag from selfdrived."""
    big, self._big = self._big, None
    beside, self._may_drive = self._may_drive, False
    self._shadowing, self._other = None, None
    self._shadow_let_gos += 1
    self._shadow_let_gos_run += 1
    if why == LOST:
      self._shadow_drops += 1
    else:
      self._shadow_lags += 1
    with self._lock:
      self._retired = Retired(big, why, rule)
    self._shadow_back_off(up=self._fallback_gate and beside and why == BEHIND and link_up(big))
    if beside:
      # nothing that drives has changed and modeld is forgiven no frame for it,
      # which is what the rests below are for: the back-off alone holds it
      self._record.set()
      return
    self._handed_over()
    if self._shadow_off is not None:
      return
    if self._shadow_let_gos_run >= SHADOW_LET_GO_BUDGET:
      # the run's own budget: the rests and the clean stretches cannot give it
      # back, or a phone that holds a minute and stumbles would buy a handover
      # every minute for the whole drive
      self._shadow_off = (f'let go {self._shadow_let_gos_run} times this run, its {SHADOW_LET_GO_BUDGET} let-gos '
                          f'are spent (the last: {why})')
      self._log.warning("jetlink: the large model was let go in shadow %d times this run and its budget of %d is "
                        "spent (the last: %s); it does not run in shadow again until modeld restarts",
                        self._shadow_let_gos_run, SHADOW_LET_GO_BUDGET, why)
      return
    if self._shadow_let_gos < SHADOW_LET_GO_MAX:
      return
    now = time.monotonic()
    if self._shadow_rests >= SHADOW_RESTS_MAX:
      self._shadow_off = (f'let go {self._shadow_let_gos} times in its last streak ({self._shadow_let_gos_run} this '
                          f'run), the last: {why}; {self._shadow_rests} rests spent')
      self._log.warning("jetlink: the large model was let go in shadow %d times in its last streak (%d this run, the "
                        "last: %s) and its %d rests are spent; it does not run in shadow again until modeld restarts",
                        self._shadow_let_gos, self._shadow_let_gos_run, why, SHADOW_RESTS_MAX)
    else:
      self._shadow_rests += 1
      self._shadow_rest_until = now + SHADOW_REST_QUIET
      self._shadow_off = (f'let go {self._shadow_let_gos} times in its last streak ({self._shadow_let_gos_run} this '
                          f'run), the last: {why}; resting {SHADOW_REST_QUIET:.0f} s, rest {self._shadow_rests} of '
                          f'{SHADOW_RESTS_MAX}')
      self._log.warning("jetlink: the large model was let go in shadow %d times in its last streak (%d this run, the "
                        "last: %s); it rests %.0f s and then tries again (rest %d of %d)",
                        self._shadow_let_gos, self._shadow_let_gos_run, why, SHADOW_REST_QUIET, self._shadow_rests,
                        SHADOW_RESTS_MAX)

  def _shadow_rest_over(self, now: float) -> None:
    """A rest that has run its course: the shadow may be swapped in again, on
    a fresh streak. Called on the frame thread before a swap is considered, so
    the clear and the line that says it are outside the lock the swap reads
    _shadow_off under."""
    if self._shadow_off is None or not self._shadow_rest_until or now < self._shadow_rest_until:
      return
    self._shadow_off = None
    self._shadow_rest_until = 0.0
    self._shadow_let_gos = 0
    self._log.warning("jetlink: the shadow's rest is over (%d of %d rests spent this run); it runs in shadow again "
                      "once a frame has nothing in control", self._shadow_rests, SHADOW_RESTS_MAX)

  def _shadow_back_off(self, up: bool = False) -> None:
    """_back_off's schedule for a shadow let go or not built, over the
    shadow's own streak: one that held STABLE_SECONDS starts a new one. None
    of the drive's: its failure streak, which state() and a driving model's
    backoff read, and its replug skip are left as they are. `up`: it was late
    and no more, over a link that carries still, and it may drive
    (REJOIN_DELAY_UP)."""
    held = time.monotonic() - self._joined_at if self._joined_at else 0.0
    self._shadow_failures = 1 if self._joined_at and held > STABLE_SECONDS else self._shadow_failures + 1
    self._joined_at = 0.0
    n = self._shadow_failures
    delay = rejoin_delay(n, REJOIN_DELAY_UP if up else REJOIN_DELAY_MAX)
    self._rejoin_at = time.monotonic() + delay
    self._rejoin.set()
    self._log.warning("jetlink: next attempt in %.0f s (shadow failure %d, held %.0f s; let go %d times this run)",
                      delay, n, held, self._shadow_let_gos_run)

  def _shadow_wait(self, gate: str | None) -> str | None:
    """Why a ready link's large model is not swapped in as a shadow on this
    frame, or None: one that may not drive (`gate`) is resting between streaks
    (SHADOW_REST_QUIET) or off for the run (SHADOW_RESTS_MAX), or modeld still
    drops camera frames past SHADOW_SWAP_DROP_RATIO. The link waits, pinged,
    as any ready link does."""
    if gate is not None and self._shadow_off is not None:
      return f'the shadow is off ({self._shadow_off})'
    if self._frame_drop_ratio > SHADOW_SWAP_DROP_RATIO:
      return (f'modeld drops {self._frame_drop_ratio * 100:.2f} % of camera frames, over '
              f'{SHADOW_SWAP_DROP_RATIO * 100:.2f} %')
    return None

  def _maybe_swap(self) -> None:
    """Build the large model state from a join that has landed and swap it in,
    on this thread, which is where everything tinygrad touches must happen.
    Its first frame resets the host's history. A build that fails is backed
    off like a demote, or one that fails the same way every time is a connect
    and a build per second for the drive.

    A link the large model may not drive over (the drive gate, `shadow`) is
    swapped in the same way, on a frame with nothing in control: its first
    frame is the slow one, a reset with no answer to hold in its place. It
    then runs in shadow (_run_shadow) and the small model stays the one that
    drives. Such a link waits instead while the shadow is off for this run,
    or modeld still drops frames (_shadow_wait); one that drives never does.

    A gate's shadow is never one that drives. _big set with _active the small
    model is a shadow exactly when _shadowing is set, and _take_over alone
    promotes one: a large model swapped in here from a link whose gate said
    None (_may_drive), with both models on every frame (BESIDE). Such a link
    lands on any frame, and always in shadow; without `warm_handback` it lands
    on one with nothing in control, and drives from it."""
    if self._joined is None or self._small_frames < SMALL_WARMUP_FRAMES:
      return
    if self._in_control and not self._both:
      return
    if not self._in_control:
      # a rest that has run its course frees the shadow again, on a fresh streak
      self._shadow_rest_over(time.monotonic())
    with self._lock:
      # the gate's answer for this link, set with it under the lock
      gate = self._shadow_why
      if self._in_control and gate is not None:
        return
      shadow = BESIDE if gate is None and self._both else gate
      wait = self._shadow_wait(gate) if shadow is not None and self._joined is not None else None
      if wait is None:
        joined, self._joined = self._joined, None
        if joined is not None:
          self._available = False
      else:
        joined = None
    if wait is not None:
      # said once a wait; the shadow turned off for the run was said as it was
      if not self._shadow_wait_said and self._shadow_off is None:
        self._shadow_wait_said = True
        self._log.warning("jetlink: link ready, the large model's shadow waits: %s", wait)
      return
    if joined is None:
      return
    client, spec = joined
    try:
      t0 = time.monotonic()
      big = self._build(client, spec)
      big.lat_delay = getattr(self._small, 'lat_delay', big.lat_delay)
      self._log.warning("jetlink: built the large model state in %.0f ms", (time.monotonic() - t0) * 1000)
    except Exception as e:
      self._log.exception("jetlink: could not bring up the large model, staying small")
      with self._lock:
        self._retired = Retired(client, NOT_UP, _said_error(e))
      # a shadow's on its own streak, as its let-go (_let_go)
      if shadow is not None:
        self._shadow_back_off()
      else:
        self._back_off()
      return
    self._big = big
    try:
      # its 1 Hz telemetry line carries linkdiag's two ints
      big.diag = self._diag
    except Exception:
      pass
    self._joined_at = time.monotonic()
    self._may_drive = shadow is not None and gate is None
    self._on_time = self._agreed = self._late = 0
    self._lately.clear()
    if not self._may_drive:
      # no wake: the record says the swap with the first answer, which wakes it
      self._handovers += 1
    if shadow is not None:
      # the drive gate: the large model runs every frame from this one, in
      # shadow, and never publishes; the small model drives every frame, so
      # nothing of the warm-up or the fade is armed
      self._shadowing = shadow
      self._shadow_frames = self._shadow_answers = self._shadow_held = 0
      self._shadow_said = 0.0
      # a clean stretch is measured from here: SHADOW_CLEAN_SECONDS without a
      # let-go starts the streak over
      self._shadow_since = time.monotonic()
      self._shadow_cost = ShadowBudget(SHADOW_COST_BUDGET)
      self._shadow_step = ShadowBudget(SHADOW_STEP_BUDGET)
      self._shadow_wait_said = False
      try:
        # its 1 Hz telemetry line says it does not drive (model_state's
        # `mode`): a drive's phone-driving time is counted from `drive` lines
        big.telemetry_mode = 'shadow'
      except Exception:
        pass
      try:
        # and no wait of its on the link holds the small model's frame past
        # SHADOW_IO_WAIT (model_state.io_wait); a model that does not take it
        # is held to its budget all the same (_run_shadow)
        big.io_wait = SHADOW_IO_WAIT
      except Exception:
        pass
      self._log.warning("jetlink: the large model runs in shadow%s: %s", '' if self._may_drive else ' and will not drive', shadow)
      return
    self._active = big

  def _demote(self, why: str, rule: str) -> None:
    """Back to the small model, from a reset history; `why` and `rule` as
    Retired has them. On the frame thread, so nothing here waits: the join
    thread reads the port, reports and closes the link, moments later. Counted
    as a lost link or a hand-back for lag, and backed off. A small model that
    ran every frame beside the large one (_history) is not reset, and what the
    two were apart is faded out."""
    big, self._big = self._big, None
    if why in LAGS:
      self._lags += 1
    else:
      self._drops += 1
    with self._lock:
      self._retired = Retired(big, why, rule, drove=True)
    self._back_off(up=self._fallback_gate and self._both and why == BEHIND and link_up(big))
    self._active = self._small
    self._handed_over()
    self._loading = True
    was = f'warm, {self._history} frames since its last reset'
    if self._reset_small is not None and (not self._both or self._history == 0):
      self._reset_small()
      was = 'cold, reset at the hand-back' + (f' ({self._warm_off})' if self._warm_off else '')
    if self._both:
      self._cold = {'why': why, 'was': was, 'small': self._small_point, 'big': self._big_point, 'after': []}
      self._fade, self._offset = FADE_FRAMES, None

  def _handed_over(self) -> None:
    self._handovers += 1
    self._record.set()

  def _close_retired(self, gone: Retired) -> None:
    """Say goodbye over the retired large model's link, then close it if it
    is dead. A live one stays, on `Link`, for the next attempt, which is a
    hello and a model request over it and not a reconnect: a model that fell
    behind, or failed on the comma's side, leaves one. Over a dead one, or one
    that dies of the goodbye, nobody hears it: that is kept for the next
    (_say_lost). A goodbye that raises costs the goodbye: this is the only
    thread that opens a link."""
    model = gone.model
    try:
      measured = self._measured(model)
      if link_up(model):
        self._say_leaving(getattr(model, 'client', model), **leaving(gone, up=True), **measured)
      if not link_up(model):
        self._lost = (time.monotonic(), gone._replace(model=None), measured)
    except Exception:
      self._log.exception("jetlink: could not say why the link is left")
    if link_up(model):
      return
    try:
      model.close()
    except Exception:
      self._log.exception('jetlink: closing the retired link')

  def _say_lost(self, client) -> bool:
    """First thing over a new link, on the join thread before anything else
    may use it: that the one before it was lost, and how. The server's own log
    cannot tell a link the comma gave up on from one that went quiet. False
    when the new one died of it, not one to hand over, and it is kept for the
    next. One that raises is dropped, as in _close_retired."""
    if self._lost is None or not link_up(client):
      return True
    lost, self._lost = self._lost, None
    try:
      at, gone, measured = lost
      self._say_leaving(client, **leaving(gone, up=False, ago=time.monotonic() - at), **measured)
    except Exception:
      self._log.exception("jetlink: could not say why the link is left")
    if link_up(client):
      return True
    self._lost = lost
    return False

  def _measured(self, model) -> dict:
    """What the comma measured over a large model's link (model_state.Trips)."""
    trips = getattr(model, 'trips', None)
    return trips.summary() if trips is not None else {}

  def _leave(self, model, reason: str) -> None:
    """Tell the server why the large model `model` stops using its link, with
    what the comma measured over it. Off the frame thread."""
    self._say_leaving(getattr(model, 'client', None), reason, **self._measured(model))

  def _say_leaving(self, client, reason: str, **more) -> None:
    """JetlinkClient.leave, which says nothing over a dead link."""
    leave = getattr(client, 'leave', None)
    if leave is None:
      return
    try:
      leave(reason, drops=self._drops, lags=self._lags, **more)
    except Exception:
      self._log.exception("jetlink: could not say why the link is left")

  def _back_off(self, up: bool = False) -> None:
    """Push the next attempt out, further each time one fails on its heels.

    Each failed cycle is a swap frame, a demote frame and the alerts that go
    with them. The first QUICK_RETRIES failures of a streak are retried in
    REJOIN_DELAY_QUICK; the ones after double from REJOIN_DELAY, to
    REJOIN_DELAY_MAX, or REJOIN_DELAY_UP for one that was late and no more, its
    link `up` and the large model coming back beside the small one. A join that
    held for STABLE_SECONDS starts a new streak.
    """
    held = time.monotonic() - self._joined_at if self._joined_at else 0.0
    stable = bool(self._joined_at) and held > STABLE_SECONDS
    self._failures = 1 if stable else self._failures + 1
    if stable:
      self._replugged = False   # a new streak may skip a backoff for a replug again
    self._joined_at = 0.0
    delay = rejoin_delay(self._failures, REJOIN_DELAY_UP if up else REJOIN_DELAY_MAX)
    self._rejoin_at = time.monotonic() + delay
    self._rejoin.set()
    self._log.warning("jetlink: next attempt in %.0f s (failure %d, link held %.0f s, drop %d, lag %d this drive)",
                      delay, self._failures, held, self._drops, self._lags)

  # -- background -------------------------------------------------------------

  def _report(self, stage: str, msg: str, code: str | None, args: dict | None = None) -> None:
    """Tell the UI what the join is waiting on.

    Offroad the record carries a provisioning run's progress; without this, a
    Jetson that is not plugged in looks like one about to load. No fraction to
    give, and the panel does not invent one.
    """
    # the count is the diagnosis. A link that runs for minutes and then goes,
    # again and again, is the cable, and the cable is the one thing the
    # driver can do something about
    self._progress.report(stage, 0.0, msg, drops=self._drops if self._drops >= DROPS_TO_BLAME_CABLE else 0,
                          code=code, args=args)

  def _note_link_loss(self, why: str) -> None:
    """Off the frame thread: what the comma's USB-C port sees now, next to the
    failure (gadget.cc_orientation). A host still on the cable means the data
    link alone went; the kernel logs the same edge as a Type-C disconnect.
    On a phone's cable that is a USB Ethernet adapter's the pin is the
    adapter's, which the comma hosts, so the adapter's carrier (the wire to
    the phone) is said instead, as the owner's live record has it."""
    carrier = ethernet_carrier()
    cc = gadget.cc_orientation() if carrier is None else None
    if carrier is not None:
      port = f"the Ethernet adapter's carrier is {'up' if carrier else 'down'}"
    elif cc is None:
      port = "port state unknown"
    else:
      port = f"port sees a host (cc {cc})" if cc else "port sees no host (cc 0)"
    # read now, before the teardown: a host back by the time the backoff starts
    # has still been replugged
    self._host_left = not gadget.host_attached()
    self._log.warning("jetlink: %s, %s; drop %d, lag %d this drive", why, port, self._drops, self._lags)
    msg, code = RECONNECTING.get(why, RECONNECTING[LOST])   # a why without words does not end this thread, as in leaving()
    self._report('connect', msg, 'reconnecting', {'why': code})

  def _timed_out(self, model, why: str) -> None:
    """A frame-path loss the frame thread handed over (_fall_back): one
    jetlinkTimeout line if it timed out. On the join thread, before the
    retired link is torn down, so its socket is still there to read."""
    loss, self._loss = self._loss, None
    if loss is None or why != LOST or not is_timeout(loss[0]):
      return
    self._log_timeout(loss[0], getattr(model, 'client', None), 'frame', self._frame_tid, self._output_at, loss[1])

  def _log_timeout(self, error, client, thread: str, tid, last_reply: float, at: float | None = None) -> None:
    """One jetlinkTimeout line (linkdiag), at most one a second: what the
    comma's side saw when the link timed out. Off the frame thread; never
    raises, never waits."""
    try:
      since = ((at or time.monotonic()) - last_reply) if last_reply else None
      fields = self._diag.timeout_fields(LOST, f'{type(error).__name__}: {error}', client, thread, tid, since)
      if fields is not None:
        self._event('jetlinkTimeout', **fields)
    except Exception:
      pass

  def _join_loop(self) -> None:
    """Open the link and get the engine ready. No tinygrad in here."""
    # off modeld's realtime core first. A thread started after
    # config_realtime_process(7, 54) inherits SCHED_FIFO and the single-core
    # affinity, and an equal-priority thread that wakes takes the core until
    # it blocks. Measured with these threads left as created: exec p95
    # 90.8 ms, max 159.9, 5% frame drops, enough for modeldLagging
    background_thread()
    self._join_tid = threading.get_native_id()
    while not self._stop.is_set():
      # no timeout: once joined there is nothing to poll for, the frames find
      # a dead link, and close() sets this. An idle wake per second is not
      # free on modeld's core
      self._rejoin.wait()
      if self._announce:
        # the large model's first frame is out. Before the retired one below,
        # whose reconnecting line is newer; woken for this alone, wait again.
        # A demote or close sets its own flag before the event, so clearing
        # the event and then looking misses neither
        self._announce = False
        self._progress.clear()
        self._rejoin.clear()
        if self._retired is None and not self._stop.is_set():
          continue
      with self._lock:
        retired, self._retired = self._retired, None
      if retired is not None:
        if not self._stop.is_set():
          # before the teardown below, which can block: the port is read about
          # when it let go. Not after close(), which has cleared the progress
          self._note_link_loss(retired.why)
          self._timed_out(retired.model, retired.why)
        # unbind and reader joins can block; only this thread does teardown,
        # and it finishes before opening another link
        self._close_retired(retired)
      if self._stop.is_set():
        return
      self._rejoin.clear()
      if self._wait_out_back_off():
        return
      self._report('connect', 'waiting for jetlink', 'waiting_for_host')
      try:
        # the connect can take minutes when the picked model still has to be
        # built, so it is handed the flag close() sets rather than polled
        client, spec = self._connect(self._stop.is_set)
        if not self._say_lost(client):
          # opened again from here, and not found dead by a frame
          client.close()
          raise LinkError("the link died as the loss of the last one was said over it")
      except Exception as e:
        # expected while the Jetson boots, so no stack trace. A failure that
        # knows when it is worth asking again says so (link.ModelMissing), and
        # what the panel should show meanwhile
        delay = getattr(e, 'retry_after', REJOIN_DELAY)
        if waiting := getattr(e, 'waiting', None):
          self._report('connect', waiting, getattr(e, 'code', None))
        self._log.warning("jetlink: not joined yet (%s), retrying in %.0fs", e, delay)
        if self._stop.wait(delay):
          return
        self._rejoin.set()
        continue
      # the drive gate, asked here, off the frame thread: files and the hello
      shadow = self._may_not_drive(client)
      with self._lock:
        if self._stop.is_set():
          client.close()
          return
        self._available = shadow is None
        self._shadow_why = shadow
        self._joined = (client, spec)
      if shadow is not None and self._shadow_off is not None:
        # nothing is offered and nothing swaps it in yet (_shadow_wait):
        # pinged, it stays until a rest ends or modeld does
        resting = bool(self._shadow_rest_until)
        self._log.warning("jetlink: link ready; the large model may not drive over it (%s), and the shadow is %s "
                          "(%s)", shadow, 'resting' if resting else 'off for this run', self._shadow_off)
        self._report('connect', SHADOW_REST if resting else SHADOW_OFF, 'shadow')
      elif shadow is not None:
        # nothing is offered: the first frame with nothing in control takes
        # it up in shadow (_maybe_swap), and it is pinged until then
        self._log.warning("jetlink: link ready, the large model will run in shadow: %s", shadow)
        self._report('connect', SHADOW, 'shadow')
      else:
        self._log.warning("jetlink: link ready, waiting for a window to swap")
        self._report('connect', READY_BESIDE if self._both else READY, 'ready_waiting_window')
      self._keep_alive()

  def _may_not_drive(self, client) -> str | None:
    """The drive gate (`shadow`) for a link that is ready: why its large
    model may not drive, or None. A gate that raises is a no, said once per
    error: the gate keeps the large model from driving, and a broken one must
    not be what lets it.

    Asked once per ready link, here, and never again for it: its answer
    holds for the link's life. The keepalive does not ask again: what it would
    change is only a link still waiting for its window, and it would read the
    gate's files every second for the whole of a gadget's drive."""
    ask = self._ask_shadow
    if ask is None:
      return None
    try:
      why = ask(client)
      self._shadow_error = None
      return None if why is None else str(why)
    except Exception as e:
      if self._shadow_error != (text := f"{type(e).__name__}: {e}"):
        self._shadow_error = text
        self._log.exception("jetlink: the drive gate failed; the large model runs in shadow")
      return f"the drive gate failed: {text}"

  def _control_said(self) -> str:
    """What is in control as the adapter says it (control_said), for the log
    alone. Never raises."""
    ask = self._ask_control_said
    if ask is None:
      return 'the adapter does not say what'
    try:
      said = ask()
      return said[:120] if isinstance(said, str) and said else 'the adapter said nothing'
    except Exception as e:
      return f'what is in control could not be read: {_said_error(e)}'

  def _note_gated(self, ready_at: float, sampled: float, said_at: float) -> tuple[float, float]:
    """On the join thread, once a KEEPALIVE_PERIOD while a ready link waits:
    the seconds it waited for nothing in control (_ready_gated_s, for
    jetlinkLink) and, once a GATED_LOG_PERIOD, the line that says so. The
    frame thread's state is only read. Never raises: (sampled, said_at) for
    the next call."""
    try:
      now = time.monotonic()
      if self._joined is None or not self._in_control or (self._both and self._shadow_why is None):
        return now, said_at
      self._ready_gated_s += max(0.0, now - sampled)
      if now - said_at >= GATED_LOG_PERIOD:
        said_at = now
        self._log.warning("jetlink: link ready %.0f s, waiting for nothing in control (%s)", now - ready_at,
                          self._control_said())
      return now, said_at
    except Exception:
      return sampled, said_at

  def _wait_out_back_off(self) -> bool:
    """Until the next attempt is due, or a host configures the gadget again
    after it went away. Once per failure streak: a host that flaps, a marginal
    cable, would otherwise cycle the swap and its alerts with no backoff at
    all. True once closed."""
    host_left, self._host_left = self._host_left or not gadget.host_attached(), False
    while (left := self._rejoin_at - time.monotonic()) > 0:
      if self._stop.wait(min(left, REPLUG_POLL)):
        return True
      attached = gadget.host_attached()
      if attached and host_left and not self._replugged:
        self._replugged = True
        self._log.warning("jetlink: the host configured the gadget again, retrying now")
        return False
      host_left = host_left or not attached
    return self._stop.is_set()

  def _keep_alive(self) -> None:
    """Ping a link that is waiting for a swap window.

    On a drive with no stop and no disengage that is the whole drive, and a
    host that reboots in there would otherwise be found at the swap: a build
    on a dead link, a demote and the backoff, all on modeld's thread.

    The client is taken out of _joined for the ping and put back after, so the
    frame loop sees a whole one or none, and never waits on the lock.

    Each wake also counts the second it waited for nothing in control, and
    says so once a GATED_LOG_PERIOD (_note_gated).
    """
    ready_at = sampled = said_at = time.monotonic()
    while not self._stop.is_set():
      if self._rejoin.wait(KEEPALIVE_PERIOD):
        return
      sampled, said_at = self._note_gated(ready_at, sampled, said_at)
      with self._lock:
        joined, self._joined = self._joined, None
      if joined is None:
        return  # swapped in on a frame, or closed under us
      state_before = getattr(joined[0], 'state_rx', None)
      try:
        # The state flag rides on the keepalive: while the phone model is not
        # driving, this PING is the only way its health and its thumbs marks
        # reach the comma. The client is out of _joined for the ping, so the
        # frame loop sees a whole link or none and no inference request can be
        # in flight when this goes out (the two modes never overlap).
        joined[0].ping(timeout=PING_TIMEOUT, want_state=True)
      except Exception as e:
        self._available = False
        self._log.warning("jetlink: the link died before it could be used (%s), reopening", e)
        if is_timeout(e):
          self._log_timeout(e, joined[0], 'join', self._join_tid, self._diag.reply_at)
        self._note_link_loss(LOST)
        try:
          joined[0].close()
        except Exception:
          self._log.exception('jetlink: closing the dead link')
        self._back_off()
        return
      # the timeout line's baseline: this answered ping (linkdiag; never raises)
      self._diag.sample(self._join_tid, self._frame_tid, reply=True)
      # A log path must never take the link handle with it: the client is out
      # of _joined here, and an exception would leave it nowhere.
      try:
        self._log_idle_state(joined[0], state_before)
      except Exception:
        self._log.exception('jetlink: could not log the idle phone state')
      with self._lock:
        stopped = self._stop.is_set()
        if not stopped:
          self._joined = joined
      if stopped:
        # close() ran during the ping and found nothing to close
        self._say_leaving(joined[0], P.LEAVE_STOPPED)
        joined[0].close()
        return

  def _log_idle_state(self, client, state_before) -> None:
    """A PONG that carried a state tail: the idle half of `jetlinkTelemetry`,
    and every thumbs mark in it.

    `state_before` is `client.state_rx` before the ping. A phone that predates
    the flag answers an empty PONG, so the counter does not move and there is
    nothing to log or to retry: the link is as good as it was. A malformed or
    oversized tail was already dropped by the client; this only sees a dict.
    """
    rx = getattr(client, 'state_rx', None)
    if not isinstance(rx, int) or isinstance(rx, bool) or rx == state_before:
      return
    state = getattr(client, 'last_state', None)
    if not isinstance(state, dict) or not state:
      return
    if self._marks is not None:
      try:
        self._marks.observe(state, time.monotonic())
      except Exception:
        if not self._marks_error_logged:
          self._marks_error_logged = True
          try:
            self._log.exception('jetlink: a thumbs mark could not be logged while idle')
          except Exception:
            pass
    now = time.monotonic()
    if now - self._last_idle_logged < IDLE_TELEMETRY_PERIOD:
      return
    self._last_idle_logged = now
    fields = telemetry_fields(state)
    diag = getattr(self, '_diag', None)
    if diag is not None:
      fields.update(diag.tel)
    fields['mode'] = 'idle'
    try:
      self._event('jetlinkTelemetry', dead=bool(getattr(client, 'dead', False)), **fields)
    except Exception:
      # A phone key that collides with the line's own names was dropped above;
      # a sink that still raises costs this line, never the link.
      if hasattr(self, '_idle_telemetry_errors'):
        self._idle_telemetry_errors += 1
      if not getattr(self, '_idle_telemetry_error_logged', False):
        self._idle_telemetry_error_logged = True
        try:
          self._log.exception('jetlink: could not log the idle telemetry line')
        except Exception:
          pass

  def _write_loop(self) -> None:
    """The runtime record (gadget.MODELD), once a second, on a hand-back and on
    the first answer after a swap: tmpfs IO, the link record and a catalog
    read for the name, so never on the frame thread, and off modeld's realtime
    core first (_join_loop). The last one, after close(), is stopping.

    status.runtime reads pid, at, stopping, state, active and last_output_at;
    handovers, held, sha256, name, checkpoint, transport, drops, lags and the
    shadow's (shadow, shadow_frames, shadow_held) have no reader in jetlink
    yet, they are for forks (StarPilot's sha and checkpoint, a drive's
    counts). The owner's Ethernet link counters go to the log from here too
    (_log_link)."""
    background_thread()
    pid, names, kinds = os.getpid(), {}, {}
    failing = linking = False
    while True:
      # before the record is built: a wake from here on is for the next one
      self._record.clear()
      stopping = self._stop.is_set()
      try:
        gadget.write_record(self._record_path, self._runtime(pid, names, kinds, stopping))
        failing = False
      except Exception:
        if not failing:   # once, not every second
          self._log.exception("jetlink: could not write the runtime record")
        failing = True
      try:
        self._log_link()
        linking = False
      except Exception:
        if not linking:
          self._log.exception("jetlink: could not log the Ethernet link's counters")
        linking = True
      if stopping:
        return
      # the 1 Hz baseline and telemetry ints (linkdiag): here, never on the frame thread
      self._diag.sample(self._join_tid, self._frame_tid)
      self._record.wait(gadget.RECORD_PERIOD)

  def _runtime(self, pid: int, names: dict, kinds: dict, stopping: bool) -> dict:
    big = self._big
    state = self.big_model_state
    swapped_at = self._joined_at   # after the state: a swap sets it before _active
    if state == 'running' and self._output_at < swapped_at:
      # swapped in and not answered yet: the swap is still landing, not a
      # model that stopped answering
      state = 'joining'
    spec = getattr(big, 'spec', None)
    sha = getattr(spec, 'sha256', None)
    if big is not None and swapped_at not in kinds:
      # once per swap: the gadget the link runs on does not change under it
      kinds.clear()
      kinds[swapped_at] = gadget.link_kind()
    active = big is not None and self._active is big
    shadowing = self._shadowing
    return {'pid': pid, 'at': time.monotonic(), 'stopping': stopping, 'state': state,
            'handovers': self._handovers, 'active': active,
            # a held frame published the one before it: only one that drives
            'last_output_at': self._output_at, 'held': active and bool(getattr(big, 'held', False)),
            'sha256': sha, 'name': self._name_of(sha, names) if sha else None,
            'checkpoint': getattr(spec, 'checkpoint', None),
            'transport': kinds.get(swapped_at) if big is not None else None, 'drops': self._drops,
            'lags': self._lags,
            # why the large model runs in shadow and may not drive (the drive
            # gate), whether it runs there until it may take over, its frames there and what they cost the small model's
            # (p95 ms over the budget's window); None and zeros while it is not
            'shadow': None if self._may_drive else shadowing, 'beside': self._may_drive, 'shadow_frames': self._shadow_frames if shadowing else 0,
            'shadow_held': self._shadow_held if shadowing else 0,
            'shadow_cost_p95_ms': self._shadow_cost.p95_ms() if shadowing else None,
            'shadow_step_p95_ms': self._shadow_step.p95_ms() if shadowing else None,
            # the shadow's own counts this run, apart from the drive's, when
            # its last streak of let-gos began (a clean stretch resets the
            # count), its let-gos this run (SHADOW_LET_GO_BUDGET, which no
            # rest or clean stretch gives back), how many rests it has taken
            # (0..SHADOW_RESTS_MAX, the number the panel shows), and why it is
            # off -- resting or off for the run -- or None
            'shadow_let_gos': self._shadow_let_gos, 'shadow_drops': self._shadow_drops,
            'shadow_lags': self._shadow_lags, 'shadow_rests': self._shadow_rests,
            'shadow_let_gos_run': self._shadow_let_gos_run,
            'shadow_off': self._shadow_off}

  def _log_link(self) -> None:
    """The owner's link counters for a phone's cable on a USB Ethernet
    adapter (its status record's 'eth', ethernet.Counters), to the drive's
    log as jetlinkLink once a LINK_LOG_PERIOD, with whether the large model
    runs in shadow. The writer's, never the frame thread's: a tmpfs read and
    a log line. Nothing without the adapter, or without a log line to say it."""
    if self._link_event is None:
      return
    now = time.monotonic()
    # half a period: the writer wakes once a RECORD_PERIOD, and a wake a
    # moment early must not skip a whole second
    if now - self._link_logged_at < LINK_LOG_PERIOD / 2:
      return
    record = gadget.owner_status()
    live = record is not None and gadget.owner_alive(record)
    eth = record.get('eth') if live and record.get('medium') == 'eth' else None
    if not isinstance(eth, dict):
      return
    self._link_logged_at = now
    # the line's own names (and cloudlog.event's) are never taken from the record
    own = ('shadow', 'beside', 'shadow_off', 'shadow_let_gos', 'shadow_rests', 'shadow_let_gos_run', 'ready_gated_s',
           'event', 'args', 'self')
    # and the seconds ready links waited for nothing in control (_note_gated)
    self._link_event('jetlinkLink', shadow=None if self._may_drive else self._shadowing, beside=self._may_drive, shadow_off=self._shadow_off,
                     shadow_let_gos=self._shadow_let_gos, shadow_rests=self._shadow_rests,
                     shadow_let_gos_run=self._shadow_let_gos_run, ready_gated_s=round(self._ready_gated_s, 1),
                     **{k: v for k, v in eth.items() if k not in own})

  def _name_of(self, sha: str, names: dict) -> str:
    """The index's name, kept once it is one. The sha's stand-in (a model the
    comma's index does not list yet, or a lookup that failed) is asked again
    after NAME_RETRY."""
    name, retry_at = names.get(sha, (None, 0.0))
    if time.monotonic() >= retry_at:
      try:
        name = self._name(sha) if self._name is not None else None
      except Exception:
        name = None
      real = bool(name) and name != sha[:16]
      name = name if real else sha[:16]
      names[sha] = (name, float('inf') if real else time.monotonic() + NAME_RETRY)
    return name

  def close(self) -> None:
    first = not self._stop.is_set()   # the leave is said once; cleanups close twice
    self._stop.set()
    self._available = False
    self._rejoin.set()
    # after the stop: the writer's next record is its last, and says stopping
    self._record.set()
    self._writer.join(1.0)
    self._progress.clear()
    with self._lock:
      joined, self._joined = self._joined, None
    if joined is not None:
      if first:
        self._say_leaving(joined[0], P.LEAVE_STOPPED)
      joined[0].close()
    # the large model goes, driving or in shadow
    big, self._big, self._shadowing, self._may_drive = self._big, None, None, False
    close = getattr(big, 'close', None)
    if close is not None:
      if first:
        self._leave(big, P.LEAVE_STOPPED)
      close()


def join(parts, cam_w: int, cam_h: int, small) -> JoiningModelState:
  """The model modeld runs: the small model now, the Jetson once it is there.
  Returns straight away; the join runs in the background.

  The warp is loaded and warmed here, before the frame loop exists, rather
  than at the swap on a driving frame. Sized from the recorded spec, which is
  what the link will hand back; another geometry is rejected.
  """
  from jetlink.openpilot import link as links
  op = parts.op
  face = op.model_face()
  ready: dict = {}
  link = links.Link(parts.log)
  # once, here on modeld's main thread: the journal seeds its seen-keys from
  # the durable file, and a swap frame must not do that I/O
  marks = parts.marks

  def prepare():
    from jetlink.openpilot.interface import FrameWarp, conformance
    from jetlink.openpilot.warp import Warp, prepare_reset
    # the gadget first, so the Jetson enumerates while the warp loads. Left to
    # the join thread the bind lands ~3 s later, behind the small model's
    # first frame, and can stall a frame by hundreds of ms
    links.present_early(link, background_thread)
    cached = parts.spec.load()
    if cached is not None:
      img_h, img_w = cached.model_hw
      geometry = (img_w * 2, img_h * 2)
    else:
      geometry = parts.warps.geometry()[2:]
    try:
      # the fork's own reset of its small model, else jetlink's from its shape
      ready['reset_small'] = getattr(op, 'small_reset', lambda small: None)(small) or prepare_reset(small)
      # the fork's own warp, else openpilot's driving warp pickle
      warp = getattr(op, 'model_warp', lambda *args: None)(small, cam_w, cam_h, *geometry)
      if warp is None:
        warp = Warp(parts.warps.load(cam_w, cam_h, *geometry), face.frame_size(cam_w, cam_h))
      elif problems := conformance(warp, FrameWarp):
        raise RuntimeError(f"the adapter's model_warp is not a warp: {', '.join(problems)}")
    except Exception:
      link.close()
      raise
    ready.update(warp=warp, geometry=geometry)

  def build(client, spec):
    img_h, img_w = spec.model_hw
    warp = ready.get('warp') if ready.get('geometry') == (img_w * 2, img_h * 2) else None
    if warp is None:
      raise RuntimeError('no prepared warp for the server model geometry')
    return JetlinkModelState(client, spec, warp, face=face, log=parts.log, event=op.event, marks=marks)

  def connect(should_stop=None):
    return links.open_link(parts, link, should_stop)

  return JoiningModelState(small, connect, build, prepare, reset_small=lambda: ready['reset_small'](),
                           progress=parts.progress, log=parts.log, in_control=op.in_control,
                           name=parts.models.name_for, warm_handback=warm_handback(op, parts.log),
                           marks=marks, event=op.event, shadow=links.drive_gate,
                           control_said=getattr(op, 'control_said', None), fallback_gate=fallback_gate(op, parts.log))


def warm_handback(op, log) -> bool:
  """The adapter's warm_handback() (interface.ModelSide), asked once: True
  and nothing else keeps both models running (BESIDE). Off without the member, and
  off, said, when it raises or answers something else."""
  ask = getattr(op, 'warm_handback', None)
  if ask is None:
    return False
  try:
    answer = ask()
  except Exception:
    log.exception("jetlink: the adapter's warm_handback() failed; every hand-back starts the small model cold")
    return False
  if answer is not True:
    if answer not in (False, None):
      log.error("jetlink: the adapter's warm_handback() answered %r, not True or False; the warm-up is off", answer)
    return False
  log.warning("jetlink: both models run on every frame, the small one kept warm for a hand-back (warm_handback)")
  return True


def fallback_gate(op, log) -> bool:
  """The adapter's fallback_gate() (interface.ModelSide), asked once: False and
  nothing else turns the fallback gate off (PROOF_GROWS). On without the
  member, and on, said, when it raises or answers something else. Which of the
  two it is, is said either way: a drive's log is read by it."""
  ask = getattr(op, 'fallback_gate', None)
  answer = True
  if ask is not None:
    try:
      answer = ask()
    except Exception:
      log.exception("jetlink: the adapter's fallback_gate() failed; the fallback gate stays on")
  if answer is not True and answer is not False:
    log.error("jetlink: the adapter's fallback_gate() answered %r, not True or False; the fallback gate stays on", answer)
    answer = True
  log.warning("jetlink: the fallback gate is %s", 'on' if answer else 'off, as before 2026-12-31')
  return answer
