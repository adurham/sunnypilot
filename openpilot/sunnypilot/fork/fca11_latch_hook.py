"""
fork (L5 A, 2026-12-12): keep the FCA11 braking-unavailable latch across a card restart inside the ONROAD SESSION.

The panda's hyundai_fca11_long_cut is cleared ONLY by hyundai_init, i.e. when pandad sets the safety mode, which it does
once per onroad session (selfdrive/pandad/panda_safety.cc). The car layer's mirror (Fca11LongBrake._pedal_cut /
_refused_cut -> fca11_unavailable) lives in card. If card restarts inside the session (a crash; manager respawns it),
the new Fca11LongBrake would start clean while the panda is still latched, and the L5 interlock (car_specific.py, which
follows the car layer's flag) would let long engage into a panda that refuses every brake frame. This hook closes it:

  * step(CS_SP), every card frame: on the RISING edge of CarStateSP.fca11Unavailable, write the session record
    {boot_id, route, cut_source} to SESSION_FILE (tmpfs: a reboot - which also re-inits the panda - removes it); on
    the FALLING edge (the car layer cleared it on proof) remove the record;
  * restore(CI), once at card start: if the record belongs to THIS session (same boot_id AND same non-empty CurrentRoute,
    the route loggerd writes at the start of every onroad session and the onroad transition clears), raise the latch
    again in the new instance (Fca11LongBrake.restore_session_latch: the same SOURCES, so it clears exactly like the
    original) and on the CarState it publishes from, so the first CarStateSP already carries it.

  * L5 X5: every finished refusal-WALL burst the car layer recorded (Fca11LongBrake.pop_wall_bursts: duration, refused
    frame bytes, speed, requested accel, the car layer's own class) is logged once as cloudlog event
    "fca11_wall_burst", with the panda's own view at that moment (pandaStates: controlsAllowed, heartbeatLost,
    safetyTxBlocked) - the panda refusal reason as far as the host can see it. Log-only.

restore() can only ever ADD a latch: a missing / unreadable / foreign record restores nothing. Every path is wrapped: a
broken hook can never take card's loop down. Off under process replay (REPLAY), where route names repeat across runs.
"""
import json
import os

from openpilot.common.swaglog import cloudlog

SESSION_FILE = "/dev/shm/fca11_session_latch.json"
BOOT_ID_FILE = "/proc/sys/kernel/random/boot_id"


def _read_text(path: str) -> str:
  try:
    with open(path) as fh:
      return fh.read().strip()
  except Exception:  # an unreadable id simply never matches
    return ""


class Fca11LatchHook:
  def __init__(self, params=None, path: str = SESSION_FILE, boot_id_path: str = BOOT_ID_FILE, enabled: bool = True):
    self.params = params
    self.path = path
    self.boot_id_path = boot_id_path
    self.enabled = bool(enabled)
    self.restored = False
    self._prev = False
    self._brake = None                 # L5 X5: the car layer's Fca11LongBrake (set by restore) - the burst source
    self.log_fn = cloudlog.event

  def session_key(self) -> tuple[str, str]:
    route = ""
    try:
      r = self.params.get("CurrentRoute") if self.params is not None else None
      route = r.decode() if isinstance(r, bytes) else (r or "")
    except Exception:
      route = ""
    return _read_text(self.boot_id_path), str(route)

  def restore(self, CI) -> bool:
    """Once, at card start, before the first frame: re-raise a latch an earlier card of THIS session persisted."""
    if not self.enabled:
      return False
    try:
      brake = getattr(getattr(CI, "CC", None), "fca11_brake", None)
      self._brake = brake
      if brake is None or not hasattr(brake, "restore_session_latch"):
        return False
      with open(self.path) as fh:
        rec = json.load(fh)
      boot_id, route = self.session_key()
      if not route or not boot_id or rec.get("boot_id") != boot_id or rec.get("route") != route:
        return False
      if not brake.restore_session_latch(int(rec.get("cut_source", 0) or 0)):
        return False
      cs = getattr(CI, "CS", None)
      if cs is not None:
        cs.fca11_unavailable = True
        cs.fca11_cut_source = int(brake.fca11_cut_source)
      self.restored = True
      self._prev = True
      return True
    except Exception:  # no record (the normal case) or a broken one: restore nothing
      return False

  def step(self, CS_SP, panda_states=None) -> None:
    """Every card frame: persist the latch on the rising edge of CarStateSP.fca11Unavailable, and drop the record on
    the falling edge (the car layer cleared it on proof: an accepted echo of our own actuating frame), so a card
    restarted after a clear does not bring a cleared latch back. L5 X5: then log any finished wall burst."""
    try:
      now = bool(getattr(CS_SP, "fca11Unavailable", False))
      if self.enabled and now and not self._prev:
        self._write(int(getattr(CS_SP, "fca11CutSource", 0) or 0))
      elif self.enabled and self._prev and not now:
        self._remove()
      self._prev = now
    except Exception:
      pass
    if self.enabled:
      self._log_bursts(panda_states)

  def _log_bursts(self, panda_states) -> None:
    try:
      pop = getattr(self._brake, "pop_wall_bursts", None)
      recs = pop() if pop is not None else []
      if not recs:
        return
      ps = panda_states[0] if panda_states else None   # card's SubMaster: the internal panda first
      panda = {} if ps is None else {"controlsAllowed": bool(ps.controlsAllowed), "heartbeatLost": bool(ps.heartbeatLost),
                                     "safetyTxBlocked": int(ps.safetyTxBlocked), "ignitionLine": bool(ps.ignitionLine)}
      for rec in recs:
        self.log_fn("fca11_wall_burst", panda=panda, **rec)
    except Exception:  # log-only: never take card's loop down
      pass

  def _remove(self) -> None:
    try:
      os.remove(self.path)
    except Exception:  # already gone: nothing to restore either way
      pass

  def _write(self, cut_source: int) -> None:
    try:
      boot_id, route = self.session_key()
      tmp = self.path + ".tmp"
      with open(tmp, "w") as fh:
        json.dump({"boot_id": boot_id, "route": route, "cut_source": int(cut_source)}, fh)
      os.replace(tmp, self.path)
    except Exception:  # the in-process latch and selfdrived's copy still hold
      pass
