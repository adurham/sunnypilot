"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

A ModelState whose policy runs on the Jetson.

Everything that touches the car stays on the comma: cameras, calibration, the
warp, the parser, controlsd, panda, CAN. The Jetson is a pure function, warped
frames and context in, 18452 floats out, and holds no control state.

The split is at `run_policy`. The warp stays on the comma's GPU: its input is a
2 MB camera buffer already there and its output the 393 KB the link carries
anyway. The history queues live on the Jetson, shipping them would cost ~10 MB
a frame instead of ~0.5 MB. modeld runs its warp as a JIT of its own, and
the link runs the same one; see warp.

A model that keeps its own history (openpilot #38916, Cinque Terre V3 on)
takes the same warped frame and the same scalars; its hidden state never
leaves the Jetson, so there is no prev_feat to send back. The spec says which.

What openpilot's modeld reads off a ModelState comes from the fork's adapter
(ModelFace): comma's constants, parser, smoothing and action function.
tinygrad is warp.Warp's to import: only modeld has it.
"""
from __future__ import annotations

import os
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from jetlink.openpilot import latency
from jetlink.protocol import NotFinite

SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
SLOW_FRAME = 0.05  # the full 20 Hz budget, not just the largest outliers
# How far into a frame end() waits for the reply before publishing the
# previous frame's output again (a held frame). Past this the camera frame
# would be dropped: modeld's own work around run() takes the rest of the 50 ms.
# A held frame is a plan one frame old, which the 10 s plan and the actuator
# delay both dwarf, where a dropped frame is the same stale plan plus a count
# toward selfdrived's modeldLagging. None waits the client's full deadline
HOLD_FRAME = 0.046
# Held frames the large model may make before it is behind rather than
# tailing: this many in a row, or more than HOLDS_ALLOWED within HOLD_WINDOW.
# A host at 40 ms a frame with a tail past 46 (an iPhone) holds a few frames
# in a hundred, each a plan one frame old; one at 60 ms holds every frame.
# More in a row than the client's deadline (link.INFERENCE_TIMEOUT, 0.2 s)
# lets a quiet host run to, so a run of holds is always a host that answers,
# late; one that has stopped answering fails the link first
# (JetlinkClient.infer_begin), as a lost link.
# 10, not 5 (2026-11-25): on the owner's 2026-11-24 drives the phone made
# exactly ONE run of 5 holds in 3.3 and 5.3 minutes - 0.57 % and 0.24 % of its
# frames past HOLD_FRAME - and each run handed the car back to the small model
# where the swap gate then stayed shut for the rest of the drive (MADS). With
# 10 those runs are tail, not a hand-back; a host that is actually behind still
# trips HOLDS_ALLOWED (20 in 10 s), which no run of 5 comes near. Every held
# frame is a plan ONE frame old, never older, so the cost of the longer run is
# bounded by the same one frame.
HOLDS_IN_A_ROW = 10
HOLDS_ALLOWED = 20
HOLD_WINDOW = 10.0
# The first frames after a swap, which the fork holds engagement off for (a
# second at 20 Hz): a single held frame among them is behind. A host cold from
# a reconnect proves itself here, before anyone can engage, rather than at the
# wheel, where a slow host's return is a soft disable within a second
PROVING_FRAMES = 20
# the first of them never hand back, held or not: the first after a join
# carries the history reset, and a Mac's is ~100 ms of CoreML warm-up. A
# single slow frame later is the comma's own stall, a warp or a send, which
# handing back would not fix; only held frames say the host is behind
SETTLING_FRAMES = 3
# frames between asks for the server's telemetry, which rides on the response:
# every second one, as modeld sent a chestnut's state (20 Hz over 10 Hz)
TELEMETRY_EVERY = 2
# telemetry goes to the log at most this often
TELEMETRY_PERIOD = 1.0
# frames Trips keeps the timings of: a minute at 20 Hz
TRIPS_KEPT = 1200
# A stretch of frames the link could not carry: what it cost the drive, and
# whose it was. A frame this end did not put on the link, or one whose oldest
# unanswered frame is older than STALL_MIN (three camera periods), opens an
# episode; the first frame answered in time closes it. The drive's log has a
# line a second as it is, so an episode is said at most once per
# STALL_LOG_PERIOD and once more when it ends: one line per stall.
STALL_MIN = 0.15
STALL_LOG_PERIOD = 5.0
# Keys the telemetry line owns. A phone key with one of these names is a second
# value for a keyword argument at the 1 Hz emit -- `dead` is passed by this
# file, `mode` is set below, and `event`/`args`/`self` are cloudlog's own
# signature -- so it raises TypeError out of the frame thread. They are dropped
# and counted instead (`telemetry_keys_dropped`).
RESERVED_TELEMETRY_KEYS = frozenset(('dead', 'mode', 'event', 'args', 'self'))


def telemetry_fields(state) -> dict:
  """`state`'s keys a `jetlinkTelemetry` line can carry: the phone's own, less
  the names the line and cloudlog's `event` already use.

  The schema is additive, so this copies everything else as it is; it never
  raises for a dict, and anything else is no fields at all.
  """
  if not isinstance(state, dict):
    return {}
  return {k: v for k, v in state.items() if k not in RESERVED_TELEMETRY_KEYS}


class Trips:
  """What the comma measures of its frames over the link: the whole run, warp
  to parsed output, which is the frame as modeld waits on it, against the
  server's own total, which is all the server can see. Summarised for the
  leave (JetlinkClient.leave), so a phone's log carries the half of the frame
  budget it cannot measure. Bounded to the last TRIPS_KEPT frames."""

  def __init__(self):
    self.frames = 0          # frames waited for and published
    self.over = 0            # frames past SLOW_FRAME, the whole 20 Hz budget
    self.held = 0            # frames whose reply was late and published the previous one
    self.started = time.monotonic()
    self._whole_ms: deque[float] = deque(maxlen=TRIPS_KEPT)
    self._server_ms: deque[float] = deque(maxlen=TRIPS_KEPT)

  def record(self, whole_s: float, server_us: int) -> None:
    self.frames += 1
    if whole_s > SLOW_FRAME:
      self.over += 1
    self._whole_ms.append(whole_s * 1e3)
    self._server_ms.append(server_us / 1e3)

  def summary(self) -> dict:
    """frames, over, held, span_s, and over the frames kept: p50_ms, p99_ms,
    max_ms of the whole frame and server_ms, the server's mean total."""
    out = {'frames': self.frames, 'over': self.over, 'held': self.held,
           'span_s': round(time.monotonic() - self.started, 1)}
    if self._whole_ms:
      whole = sorted(self._whole_ms)
      out.update(p50_ms=round(whole[len(whole) // 2], 1), p99_ms=round(whole[int(0.99 * (len(whole) - 1))], 1),
                 max_ms=round(whole[-1], 1), server_ms=round(sum(self._server_ms) / len(self._server_ms), 1))
    return out


@dataclass
class Frame:
  """One frame on its way to the host: when its warp started, was launched
  and finished, then its seq and send time once sent. The bytes are the
  warp's output (Warp.output)."""
  t0: float
  t1: float
  t2: float
  seq: int | None = None
  sent: float = 0.0
  telemetry: bool = False


class Stalls:
  """A stretch of the link that could not carry frames, as this end saw it:
  how long, how many frames it could not put on the link, how many it held,
  and the numbers that say whose the stall was.

  The comma's own send is its warp and sendmsg for the frames it did send
  (frame.sent - frame.t2) and its silence for the ones it could not; the
  phone's own answer is the reply's server total, the last one read. A phone
  that has stopped reading answers nothing, so its number is the last good
  one and the frames this end could not send are the evidence instead. When
  neither end's own work explains the wait, the cable is what is left."""

  def __init__(self):
    self.since: float | None = None   # monotonic; None while no episode is open
    self.last = 0.0
    self.said = 0.0
    self.reset()

  def reset(self) -> None:
    """Nothing of the last episode survives into this one: its frames, its
    skips, its side's worst numbers. Closing an episode used to leave them
    set, so a drive's second stall printed the first one's totals -- and its
    side, since a stale phone_s outvoted the new episode's comma_s."""
    self.frames = self.skipped = self.held = 0
    self.worst_wait = self.comma_s = self.phone_s = 0.0

  @property
  def stalled(self) -> bool:
    return self.since is not None

  def why(self) -> str:
    """Whose the stall was, from the two ends' own numbers."""
    if self.comma_s and self.comma_s >= max(2 * self.phone_s, 0.5 * self.worst_wait):
      return "comma's send"
    if self.phone_s and self.phone_s >= 0.5 * self.worst_wait:
      return 'phone'
    if self.skipped:
      return "phone's reader"
    return 'cable'

  def line(self) -> str:
    span = max(self.worst_wait, self.last - (self.since if self.since is not None else self.last))
    return (f"the {self.why()} stalled {span:.2f} s: {self.skipped} frames not sent, {self.held} held, the oldest "
            f"waited {self.worst_wait * 1e3:.0f} ms; the comma's own send {self.comma_s * 1e3:.1f} ms, the phone's "
            f"own answer {self.phone_s * 1e3:.1f} ms")

  def note(self, now: float, *, skipped: bool = False, held: bool = False, wait: float = 0.0,
           comma_s: float = 0.0, phone_s: float = 0.0) -> str | None:
    """Fold one frame in, and hand back the line to log: the one that ends an
    episode, and while one lasts no more often than STALL_LOG_PERIOD."""
    if not (skipped or held and wait >= STALL_MIN):
      if not self.stalled:
        return None
      self.last = now
      line = self.line()
      self.since = None
      self.reset()
      return line
    if not self.stalled:
      self.since = self.said = now
      self.reset()      # an episode counts its own frames, never the last one's
    self.last = now
    self.frames += 1
    self.skipped += int(skipped)
    self.held += int(held)
    self.worst_wait = max(self.worst_wait, wait)
    self.comma_s = max(self.comma_s, comma_s)
    self.phone_s = max(self.phone_s, phone_s)
    if now - self.said >= STALL_LOG_PERIOD:
      self.said = now
      return self.line()
    return None


class JetlinkModelState:
  """Duck-types openpilot's modeld ModelState, and modeld_v2's where it differs.

  The small model is whatever bundle the user picked, on whichever modeld that
  bundle needs. sunnypilot's modeld_v2 reads constants, smoothing and the
  action function off the ModelState; stock modeld has them as module
  constants. This is comma's large model, so they are comma's.

  A frame is prepare(), send() and end(); run() is all three, as modeld calls
  it. The joining model (joining.JoiningModelState) reads `behind` after each
  frame.
  """

  prev_desire: np.ndarray  # for tracking the rising edge of the pulse
  # the joining model's linkdiag.LinkDiag: its 1 Hz ints ride on the telemetry line
  diag = None
  # the telemetry line's `mode`: `drive`, or `shadow` from the joining model
  # while this runs without driving (its drive gate)
  telemetry_mode = 'drive'
  # the most a frame waits on the link, in send() and in end(), set by the
  # joining model while this runs in shadow (joining.SHADOW_IO_WAIT): there
  # the small model's frame waits on every call of this one, and a reply not
  # in by then is a held frame. None while it drives, which waits as the hold
  # and the client's deadline say, every call as it always was
  io_wait: float | None = None

  def __init__(self, client, spec, warp, *, face, log, event, marks=None):
    self._log = log
    # (name, **fields): a structured log line, cloudlog.event on a comma
    self._event = event
    # the phone's marks, one per process (parts.marks): a mark first seen while
    # the small model drove is not logged again when the large model swaps in
    self._marks = marks
    # one line if the marks path ever fails: it is a label, the frame is not
    self._marks_error_logged = False
    # the 1 Hz telemetry line: a phone key that collides with one of the line's
    # own names is dropped and counted, and a sink that still raises costs the
    # line (once-logged), never the frame that was writing it
    self.telemetry_keys_dropped = 0
    self.telemetry_errors = 0
    self._telemetry_error_logged = False
    self.face = face
    # the joining model sets it from the small model before the first frame,
    # and modeld writes it every frame after
    self.lat_delay = 0.0
    self.constants = face.constants
    self.LAT_SMOOTH_SECONDS = face.lat_smooth_seconds
    self.LONG_SMOOTH_SECONDS = face.long_smooth_seconds
    self.PLANPLUS_CONTROL = 1.0
    self.get_action_from_model = face.get_action_from_model

    self.client = client
    self.spec = spec
    # not chestnut hardware, but the same role: modelV2.big, the UI and the
    # model manager key off this flag
    self.chestnut = True

    # a warp.Warp or the adapter's model_warp, loaded and warmed ahead: its
    # first call links the JIT, and this runs on modeld's frame thread. Frames
    # go out of its output as they are, over either transport
    self.warp = warp

    self.input_shapes = spec.input_shapes
    self.output_slices = spec.output_slices
    # from the spec, not ModelConstants: the server derives its history stride
    # from the same field
    self.frame_skip = spec.frame_skip

    # compile_modeld.make_input_queues' packed_npy_inputs, minus the warp's
    # inputs and the GPU queues the server owns; for a stateful graph, minus
    # prev_feat too
    self.packed = np.zeros(spec.packed_nelem, dtype=np.float32)
    self.npy = {k: self.packed[at].reshape(shape) for k, (at, shape) in spec.packed_layout.items()}

    self.prev_desire = np.zeros(face.desire_len, dtype=np.float32)
    self.parser = face.parser()
    # the camera buffers modeld hands over, whatever the graph calls its inputs
    self.vision_input_names = ['img', 'big_img']
    self._need_reset = True
    self._frame_id = 0
    self._last_logged = 0.0
    self._last_hold_logged = 0.0
    self.trips = Trips()
    # what the link's stalls cost the drive and whose they were (STALL_MIN)
    self.stalls = Stalls()
    # what each frame cost, stage by stage, joined with the server's own stamps
    # by frame id: the numbers the slow-frame lines only carry for the frames
    # that already missed (latency, JetlinkModelState.log_telemetry)
    self.latency = latency.Latency()
    # the client says when a reply is read, a held frame's late one included:
    # nothing else ever looks at those, which censored every frame past the hold
    self.client.on_reply = self._replied
    self.client.on_stamps = self.latency.stamps
    # the frame prepared and not yet ended, if any
    self._frame: Frame | None = None
    # the newest output parsed, with what it parsed to: a held frame
    # publishes the dict again rather than parsing the array a second time,
    # which it must not, the parser's softmax working in place
    self._parsed: tuple[np.ndarray, dict] | None = None
    # when the large model held a frame, within HOLD_WINDOW, and how many in
    # a row; `behind` says why it should hand back after the last frame
    self._holds: deque[float] = deque()
    self._holds_in_a_row = 0
    self.behind: str | None = None
    # whether the last frame published the one before it: the runtime record's
    self.held = False
    # how much of the last frame went by waiting for its answer (s), within the
    # hold: the host's part of it. The rest is the comma's, a wake-up past the
    # hold included (joining.SHADOW_STEP_BUDGET)
    self.waited = 0.0

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    return {k: model_outputs[np.newaxis, v] for k, v in output_slices.items()}

  def log_telemetry(self) -> None:
    """The server's health, piggybacked on the previous response, to the log
    at 1 Hz, with what this end measured of the frames since the last line:
    chestnutState is comma's board on the wire and a Jetson's telemetry has no
    message of its own yet.

    The frame stages ride along rather than a line of their own: one line a
    second is a drive's worth of log as it is, and a frame's stages and the
    server's health are the same question asked of the same second.

    `mode` says which state machine produced the record: `drive` here (or
    `shadow`, telemetry_mode, while the joining model runs this without it
    driving), `idle` from the join loop's poll. The thumbs marks are logged
    the first time each is seen, before the 1 Hz gate, so a mark never waits
    for the next line."""
    telemetry = self.client.last_state
    if telemetry and self._marks is not None:
      # A label, once: no control state, no frame timing, and the reply that
      # carried it has already been read. Observe is hardened not to raise;
      # this is the frame's last line of defence if it ever does.
      try:
        self._marks.observe(telemetry, time.monotonic())
      except Exception:
        if not self._marks_error_logged:
          self._marks_error_logged = True
          try:
            self._log.exception('jetlink: a thumbs mark could not be logged; the frame continues')
          except Exception:
            pass
    now = time.monotonic()
    if now - self._last_logged < TELEMETRY_PERIOD:
      return
    # drains the window: the frames answered since the last line, joined with
    # the server's stamps where a newer phone sent them
    measured = self.latency.report()
    if not telemetry and not measured:
      return
    self._last_logged = now
    phone = telemetry_fields(telemetry)
    if isinstance(telemetry, dict):
      # a phone key named `dead` is a build bug to see, not to raise over
      self.telemetry_keys_dropped += len(telemetry) - len(phone)
    phone.update(measured)
    diag = self.diag
    if diag is not None:
      phone.update(diag.tel)
    phone['mode'] = self.telemetry_mode
    try:
      self._event("jetlinkTelemetry", dead=bool(self.client.dead), **phone)
    except Exception:
      self.telemetry_errors += 1
      if not self._telemetry_error_logged:
        self._telemetry_error_logged = True
        try:
          self._log.exception('jetlink: could not log the telemetry line; the frame continues')
        except Exception:
          pass
    send = getattr(self.client.t, 'last_send', None)
    if send:
      self._event("jetlinkSend", nonce=self.client.nonce, frame=self._frame_id, totals=self.client.t.send_totals.copy(), **send)

  def _replied(self, frame_id: int, at: float) -> None:
    """A reply read off the link, whichever call read it. A held frame's late
    answer lands here, a frame after the hold gave up on it: nothing else would
    ever look at it, which left every frame past HOLD_FRAME out of the record."""
    self.latency.replied(frame_id, at)

  def prepare(self, bufs: dict, transforms: dict[str, np.ndarray], inputs: dict[str, np.ndarray]) -> None:
    """Take this frame up: start the warp, and while the GPU runs it, read
    what the host has answered so far (a held frame's late reply) and pack
    the rest of the inputs. send() puts it on the link and end() waits for
    its answer."""
    t0 = time.perf_counter()
    self.warp.start(_address(bufs['img']), _address(bufs['big_img']), transforms['img'], transforms['big_img'])
    t1 = time.perf_counter()
    # the GPU is warping; nothing below is an input to it
    self.client.drain()
    self.log_telemetry()

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge.
    # Under whichever name the loop keyed it: stock modeld's desire_pulse, or a modeld_v2 bundle's own
    desire = inputs[next(k for k in inputs if k.startswith('desire'))]
    desire[0] = 0
    self.npy['desire'][:] = np.where(desire - self.prev_desire > .99, desire, 0)
    self.prev_desire[:] = desire
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['action_t']

    # free again once infer_begin returns: the gadget's io_submit and the
    # cable's sendmsg have copied it by then, before the next warp writes it
    self.warp.wait()
    self._frame = Frame(t0, t1, time.perf_counter())

  def send(self, want_telemetry: bool = False) -> None:
    """The prepared frame to the host. It asks for the server's telemetry
    when the log is due for it, or when told to: modeld asks on the frames it
    would have sent a chestnut's state on.

    With an output to hold, a frame the link cannot take without waiting for
    the host to drain earlier ones is not sent, and end() holds it: the same
    plan one frame old a late reply publishes, where waiting stalls the frame
    loop on a host that is behind."""
    frame = self._frame
    self._frame_id += 1
    frame.telemetry = want_telemetry or time.monotonic() - self._last_logged >= TELEMETRY_PERIOD
    # in shadow its own deadline (io_wait): a send that cannot finish in it
    # fails the link rather than hold the small model's frame
    bound = {} if self.io_wait is None else {'deadline': self.io_wait}
    try:
      frame.seq = self.client.infer_begin(self.warp.output, self.packed, self._frame_id, reset=self._need_reset,
                                          want_state=frame.telemetry, skip_if_busy=self._can_hold, **bound)
    except Exception:
      self._log.warning("jetlink: frame %d send failed: %s", self._frame_id, getattr(self.client.t, 'last_send', {}))
      raise
    frame.sent = time.perf_counter()
    # a frame the link could not take has no reply to wait for: it still cost
    # the warp, and it counts as held (send's docstring)
    self.latency.sent(self._frame_id, frame.t0, frame.t1, frame.t2, frame.sent if frame.seq is not None else None)
    if frame.seq is not None:
      self._need_reset = False
    else:
      self.latency.not_sent(self._frame_id)

  def end(self, after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray] | None:
    """The sent frame's output, as modeld blocks on a chestnut's, but not past
    HOLD_FRAME once there is an output to publish again: a frame that long
    is a dropped camera frame. Only a stall past the client's deadline, or an
    output that is not finite, raises, into the joining state's demotion to
    the small model. In shadow (io_wait) it waits no longer than io_wait
    either, and a frame held before any answer came gives None."""
    frame, self._frame = self._frame, None
    # publish health while the Jetson works
    if after_enqueue is not None:
      after_enqueue()
    waiting_from = time.perf_counter()
    hold = 0.0
    if frame.seq is None:
      model_output = None   # not sent (see send): held
    else:
      if self.io_wait is None:
        hold = self._hold_left(frame) if self._can_hold else None
      else:
        # in shadow: never past io_wait from now, nor past the hold, and a
        # frame with no output to hold yet is held all the same
        hold = min(self.io_wait, self._hold_left(frame)) if self._can_hold else self.io_wait
      try:
        model_output = self.client.infer_end(frame.seq, hold=hold)
      except NotFinite:
        # answered, so the leave's summary counts it
        self.trips.record(time.perf_counter() - frame.t0, self.client.last_timings[2])
        raise
    t4 = time.perf_counter()
    self.waited = t4 - waiting_from if hold is None else min(t4 - waiting_from, max(hold, 0.0))
    held = self.held = model_output is None
    # a held frame's own reply is still out, and lands in a later drain: its
    # lateness is measured from the hold's deadline when it does (_replied).
    # A frame that did come back is this frame loop's own wait, timed from
    # inside end()
    if held:
      self.latency.held(self._frame_id, frame.t0 + HOLD_FRAME)
    elif frame.seq is not None:
      self.latency.replied(self._frame_id, t4, waited_from=waiting_from)
    # whose a stall was, and how long: one line an episode (Stalls), with the
    # phone's own answer time off the reply that was just read
    line = self.stalls.note(time.monotonic(), skipped=frame.seq is None, held=held,
                            wait=self.client.waiting_for(),
                            comma_s=(frame.sent - frame.t2) if frame.seq is not None else 0.0,
                            phone_s=self.client.last_timings[2] / 1e6)
    if line is not None:
      self._log.warning("jetlink: %s", line)
    self.behind = self._note_hold(held)
    self.trips.record(t4 - frame.t0, self.client.last_timings[2])
    if held and self.client.last_output is None and self.io_wait is not None:
      # in shadow, held before any answer came: nothing to publish again,
      # and a shadow publishes nothing
      outputs = None
    else:
      outputs = self._outputs(self.client.last_output if held else model_output)
    # modeld has its outputs: the parse, the dict, and nothing after this
    self.latency.published(self._frame_id, time.perf_counter())
    # a frame past the budget is a dropped camera frame; send against reply
    # says which end it was. Held frames are a steady few on a marginal host,
    # so after the first they go to the log at TELEMETRY_PERIOD
    log_hold = held and (self.trips.held <= 3 or t4 - self._last_hold_logged >= TELEMETRY_PERIOD)
    if self._frame_id <= 3 or t4 - frame.t0 > SLOW_FRAME or log_hold:
      note = ''
      if held:
        self._last_hold_logged = t4
        note = f', held ({self.trips.held} so far{", not sent" if frame.seq is None else ""})'
      # persisted on the comma so a drive can separate server execution from
      # receive stalls once the Jetson is offline; server total excludes USB
      gpu_us, queue_us, total_us = self.client.last_timings
      receive = getattr(self.client.t, 'last_receive', {})
      # over the cable: how frames go, how many never came back, and what the
      # kernel dropped on the way in (softnet), since the link came up
      drops = getattr(self.client.t, 'net_drops', lambda: None)()
      cable = (f"; frames {'as datagrams' if self.client.t.datagrams else 'on the stream'}, "
               f"{self.client.frames_lost} lost, net drops {drops}" if drops is not None else '')
      self._log.warning("jetlink: frame %d warp %.1f data %.1f send %.1f wait %.1f ms%s; "
                        "server gpu %.1f queue %.1f total %.1f ms; ffs maxima prepare %.1f read_wait %.1f handoff %.1f ms%s",
                        self._frame_id, (frame.t1 - frame.t0) * 1e3, (frame.t2 - frame.t1) * 1e3,
                        (frame.sent - frame.t2) * 1e3, (t4 - waiting_from) * 1e3,
                        note,
                        gpu_us / 1e3, queue_us / 1e3, total_us / 1e3, receive.get('prepare', 0.0) * 1e3,
                        receive.get('read_wait', 0.0) * 1e3, receive.get('handoff', 0.0) * 1e3, cable)
    return outputs

  def run(self, bufs: dict, transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray]:
    self.prepare(bufs, transforms, inputs)
    self.send(after_enqueue is not None)
    return self.end(after_enqueue)

  @property
  def _can_hold(self) -> bool:
    """Is there an output to publish again instead of waiting (HOLD_FRAME)?"""
    return bool(HOLD_FRAME) and self.client.last_output is not None

  @staticmethod
  def _hold_left(frame) -> float:
    """What is left of the hold for `frame`, from its warp's start."""
    return HOLD_FRAME - (time.perf_counter() - frame.t0)

  def _note_hold(self, held: bool) -> str | None:
    """Why the large model should hand back after this frame, if it should:
    any held frame among its first PROVING_FRAMES past SETTLING_FRAMES,
    HOLDS_IN_A_ROW held frames running, or more than HOLDS_ALLOWED in
    HOLD_WINDOW. None while it is keeping up."""
    if not held:
      self._holds_in_a_row = 0
      return None
    self.trips.held += 1
    now = time.monotonic()
    self._holds.append(now)
    while now - self._holds[0] > HOLD_WINDOW:
      self._holds.popleft()
    self._holds_in_a_row += 1
    if self._frame_id <= SETTLING_FRAMES:
      return None
    if self._frame_id <= PROVING_FRAMES:
      return f'held frame {self._frame_id} of the first {PROVING_FRAMES}'
    if self._holds_in_a_row >= HOLDS_IN_A_ROW:
      return f'held {self._holds_in_a_row} frames in a row'
    if len(self._holds) > HOLDS_ALLOWED:
      return f'held {len(self._holds)} frames in {HOLD_WINDOW:.0f} s'
    return None

  def _outputs(self, model_output: np.ndarray) -> dict[str, np.ndarray]:
    """The output as modeld reads it. An array parsed before (a held frame's)
    gives the same dict again: the parser's softmax works in place on it."""
    if self._parsed is not None and self._parsed[0] is model_output:
      return self._parsed[1]
    # the server checks first (Status.NOT_FINITE, which the client raises as
    # this). This is for one that did not, or bytes the link changed: a raw
    # inf is a corrupt output even where the parser would clip it finite. A
    # sum allocates nothing, and any NaN or inf makes it one; these outputs
    # are far from overflow
    if not np.isfinite(model_output.sum()):
      raise NotFinite(f"frame {self._frame_id}: the output is not finite")
    outputs_dict = self.parser.parse_outputs(self.slice_outputs(model_output, self.output_slices))
    # a finite output can still parse to inf, by a parser that does not clip
    if not np.isfinite(sum(float(value.sum()) for value in outputs_dict.values())):
      raise NotFinite(f"frame {self._frame_id}: the parsed output is not finite")
    if SEND_RAW_PRED:
      outputs_dict['raw_pred'] = model_output.copy()
    self._parsed = (model_output, outputs_dict)
    return outputs_dict

  def close(self) -> None:
    """Let go of the link; the joining state calls this on a model it retires."""
    self.client.close()


def _address(buf) -> int:
  """Where a camera buffer modeld hands over (a VisionBuf) keeps its bytes."""
  return np.frombuffer(buf.data, dtype=np.uint8).ctypes.data
