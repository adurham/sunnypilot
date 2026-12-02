"""Unit tests for the two 2026-12-02 stall changes in front of selfdrived.

`test_observer_*` covers the logging path: one cloudlog event per episode (not per 100 Hz cycle), a
5 s per-kind floor, the trigger payload, and the fact that the observer is write-only - it returns
None and cannot change the event decision it is called next to.

`test_chestnut_*` covers moving ChestnutLoading/ChestnutActive to the params thread: the hot loop
reads attributes (no file access), the constructor still does one synchronous read, and a replay of
the big-model state machine gives the same ordered event list with the cached values as with the
direct per-cycle reads, with every edge shifted by at most one refresh period (0.1 s).
"""
import time

from openpilot.sunnypilot.selfdrive.selfdrived.stall_hardening import ChestnutCache, IOWaitSampler, LaggingLog

# modeld.py: frame_dropped_filter = FirstOrderFilter(0., 10., 1/20); one 3-frame skip -> 1.4706 %
ALPHA = 0.05 / 10.05


class Recorder:
  def __init__(self):
    self.calls = []

  def __call__(self, name, **kwargs):
    self.calls.append((name, kwargs))


class FakeClock:
  def __init__(self):
    self.t = 0.0

  def __call__(self):
    return self.t


class CountingParams:
  def __init__(self, loading=False, active=None):
    self.loading = loading
    self.active = active
    self.reads = 0

  def get_bool(self, key):
    assert key == "ChestnutLoading"
    self.reads += 1
    return self.loading

  def get(self, key):
    assert key == "ChestnutActive"
    self.reads += 1
    return self.active


def _modeld_series(n_warm=20, n_decay=77):
  """The measured shape of seg 85: zeros, one iteration that skipped 3 frames, then the 10 s filter decay."""
  out = []
  fid = 1000
  for _ in range(n_warm):
    out.append((0.0, fid))
    fid += 1
  p = 3 * ALPHA
  for k in range(n_decay):
    if k == 0:
      fid += 3  # previous publish 1019 -> 1023: delta 4, 3 frames skipped
    out.append((100.0 * p / (1.0 + p), fid))
    fid += 1
  for _ in range(20):
    out.append((0.0, fid))
    fid += 1
  return out


def test_modeld_logs_once_per_episode_with_trigger_inputs():
  rec = Recorder()
  clock = FakeClock()
  log = LaggingLog(log_fn=rec, clock=clock)
  for i, (perc, fid) in enumerate(_modeld_series()):
    clock.t = i * 0.05
    log.modeld(perc > 1.0, perc, fid, 33.6, False, 5000.0 + clock.t)

  assert len(rec.calls) == 1, "one event per episode, not one per 100 Hz cycle"
  name, kw = rec.calls[0]
  assert name == "selfdrived stall trigger"
  assert kw["kind"] == "modeldLagging"
  assert kw["framesSkipped"] == 3
  assert kw["frameDropPerc"] == 1.471
  assert kw["modelExecMs"] == 33.6
  assert kw["bigModelSettling"] is False


def test_modeld_episodes_are_rate_limited_per_kind():
  rec = Recorder()
  clock = FakeClock()
  log = LaggingLog(log_fn=rec, clock=clock)

  def modeld_episode(t0):
    clock.t = t0
    log.modeld(True, 1.471, 10, 33.0, False, t0)

  def clear(t0):
    clock.t = t0
    log.modeld(False, 0.0, 11, 33.0, False, t0)

  modeld_episode(1.0)
  clear(1.5)
  modeld_episode(2.0)        # second episode 1 s later: suppressed by the 5 s floor
  assert len(rec.calls) == 1
  clear(2.5)
  modeld_episode(7.0)        # > 5 s after the first
  assert len(rec.calls) == 2

  # a selfdrivedLagging storm does not consume the modeld budget
  for i in range(40):
    clock.t = 8.0 + i * 0.05
    log.selfdrived(i % 2 == 0, 12.0, 13.4)
  assert len(rec.calls) == 3
  assert [c[1]["kind"] for c in rec.calls] == ["modeldLagging", "modeldLagging", "selfdrivedLagging"]


def test_selfdrived_flapping_logs_once_per_episode():
  rec = Recorder()
  clock = FakeClock()
  log = LaggingLog(log_fn=rec, clock=clock)
  # 14 edges inside one second (the 2026-11-29 pattern) must collapse to one event
  for i in range(140):
    clock.t = i * 0.01
    log.selfdrived(i % 6 < 3, 12.5, 13.0)
  assert len(rec.calls) == 1
  kw = rec.calls[0][1]
  assert kw["kind"] == "selfdrivedLagging"
  assert kw["avgLoopMs"] == 13.0


def test_observer_never_changes_the_event_decision():
  """The observer sits next to `if frameDropPerc > 1 and not settling: events.add(...)`; it must be write-only."""
  rec = Recorder()
  log = LaggingLog(log_fn=rec, clock=FakeClock())
  with_observer, without_observer = [], []
  for i, (perc, fid) in enumerate(_modeld_series()):
    settling = 100 <= i < 110          # exercise the settling guard too
    decision = perc > 1.0 and not settling
    if decision:
      with_observer.append("modeldLagging")
    assert log.modeld(decision, perc, fid, 33.0, settling, 5000.0 + i * 0.05) is None
    if perc > 1.0 and not settling:
      without_observer.append("modeldLagging")
  assert with_observer == without_observer


def _replay(samples, period=None):
  """Mirror of selfdrived.py:201-229 (+ the modeldLagging guard) for the Chestnut-derived events.

  samples: (t, loading, active) per 100 Hz cycle. period=None reads every cycle (pre-change);
  a float reads through a cache refreshed every `period` s. chestnut is present and modelV2 alive,
  so big_failed is driven by ChestnutActive alone. Returns rising edges as (t, name).
  """
  cache_loading, cache_active = samples[0][1], samples[0][2]
  next_refresh = samples[0][0]
  big_loading = False
  prev_loading = False
  failed_prev = False
  edges = []
  for t, loading, active in samples:
    if period is not None and t >= next_refresh:
      cache_loading, cache_active = loading, active
      next_refresh = t + period
    cur_loading = cache_loading if period is not None else loading
    cur_active = cache_active if period is not None else active

    if big_loading and not cur_loading:
      edges.append((t, "bigModelReady"))
    big_loading = cur_loading
    if cur_loading and not prev_loading:
      edges.append((t, "bigModelLoading"))
    prev_loading = cur_loading

    failed = cur_active is False
    if failed and not failed_prev:
      edges.append((t, "bigModelFailed"))
    failed_prev = failed
  return edges


def _flag_samples(n=1200, dt=0.01):
  return [(i * dt, 1.003 <= i * dt < 6.007, None if i * dt < 6.5 else False) for i in range(n)]


def test_chestnut_replay_same_events_up_to_one_refresh():
  samples = _flag_samples()
  direct = _replay(samples)
  cached = _replay(samples, period=0.1)
  assert [n for _, n in direct] == [n for _, n in cached], (direct, cached)
  assert [n for _, n in direct] == ["bigModelLoading", "bigModelReady", "bigModelFailed"]
  for (ta, _), (tb, _) in zip(direct, cached, strict=True):
    assert 0.0 <= tb - ta <= 0.1 + 1e-9, (ta, tb)


def test_chestnut_cache_reads_once_at_construction_and_then_per_refresh():
  params = CountingParams(loading=True, active=False)
  cache = ChestnutCache(params)
  assert cache.loading is True and cache.active is False
  assert params.reads == 2, "the first cycle must see real values, as the old inline read did"
  for _ in range(1000):
    _ = cache.loading, cache.active
  assert params.reads == 2, "the 100 Hz loop must not touch /data"
  params.loading, params.active = False, True
  cache.refresh()
  assert (cache.loading, cache.active) == (False, True)
  assert params.reads == 4


def test_iowait_sampler_never_raises():
  s = IOWaitSampler()
  s.sample()
  time.sleep(0.01)
  s.sample()
  assert s.fraction >= 0.0
