"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

One provisioning run: `python -m jetlink.openpilot.provision --adapter MODULE`.

The heavy half of jetlink, numpy and the client, which is why it is a run and
not a daemon. The owner (jetlink.openpilot.owner, as jetlinkd) holds the gadget
for the whole time the link is enabled and starts a run when something
changes; the run borrows the endpoint files from it exactly as modeld does
(jetlink.comma.lending), so the gadget never leaves the bus and a parked car
keeps one resident jetlink process of about 13 MB instead of a run's 47. Only
the owner ever holds ep0: a run that gets no loan logs it and exits, and the
owner starts another.

The result is cached on the Jetson, recorded in the spec record and left
loaded on the server. The owner stops a run at the onroad transition with
SIGTERM, so every long wait polls `stop`; the server's build thread carries on
regardless and modeld picks the engine up over its own link.

What the owner cannot learn for itself it hears from the run: the server's
hello, passed on over the loan (lending.Loan.note_server), and whether the
round left work undone, which is the exit status: 0 when nothing is left,
anything else to be tried again once the owner's backoff has passed.

Where the comma's model store is the only one (Models.owns_store) a run also
sees to it that the picked model is in it, server or none (stock).
"""
from __future__ import annotations

import argparse
import signal
import time

from jetlink import protocol as P
from jetlink.comma import gadget, lending
from jetlink.openpilot import link

# how long to wait for the Jetson to enumerate before giving up on this run.
# The owner presented the gadget; a box that is asleep answers the bind in
# about 8 s, one that is off never does and the next run will find it
WAKE_TIMEOUT = 20.0
# how long a pick made on the server may take to become the comma's, which its
# model manager does within a second unless it is in the middle of a download
# (settle_pick)
PICK_SETTLE = 5.0


class ProvisioningRun:
  def __init__(self, parts):
    self.parts = parts
    self.log = parts.log
    self.client = None
    self.loan = None
    self.stop = False
    self.fetch_failed = False
    # the loan had no phone on the cable to provision over (lending.NO_HOST:
    # not work left undone, a host that is not there yet)
    self.no_host = False
    # the model this round is for, to notice another being picked (moved)
    self.round_for: dict | None = None
    # what this run has seen: is the server ready for the model with this hash?
    # The record of it is written in the background, so it may not say so yet
    self.seen: dict[str, bool] = {}

  # -- lifecycle ------------------------------------------------------------

  def request_stop(self, *_) -> None:
    self.stop = True

  def interrupted(self) -> bool:
    """should_stop for a round's long waits: the run is over, or this model is
    no longer the one to prepare."""
    return self.stop or self.moved()

  def moved(self) -> bool:
    """Is another model picked here than the one this round is for? Only where
    the pick here is the one that runs (Models.owns_store). One model by its ref
    or by its hash: while a round for it is under way the first copy of the
    index brings the one, and the model manager naming the pick the other. The
    slot is read at most every INDEX_TTL, so a wait may ask as often as it
    likes."""
    if not self.parts.models.owns_store():
      return False
    now, was = self.parts.models.selected_model(), self.round_for
    if now is None or was is None:
      return now is not was
    return not any(now[k] and now[k] == was[k] for k in ('ref', 'oid'))

  def let_go(self) -> None:
    """Give the link back with the run not over: a loan kept through a download
    of minutes leaves a phone that dials in talking to nobody."""
    self.close_link()
    loan, self.loan = self.loan, None
    if loan is not None:
      loan.close()

  def close_link(self) -> None:
    """Always go through this: a FunctionFS owner that exits without closing
    can wedge the driver until a reboot."""
    client, self.client = self.client, None
    if client is not None:
      try:
        client.leave(P.LEAVE_PROVISIONED)
        client.close()
      except Exception:
        self.log.exception("jetlink: error closing the link")

  def open_link(self) -> bool:
    """Borrow the link from the owner that started this run. Without a loan
    there is nothing to open: only the owner ever holds ep0."""
    if self.client is not None:
      return True
    try:
      self.loan = lending.borrow('provision')
      if self.loan is None:
        self.log.error("jetlink: the owner lent no link, nothing to provision over")
        return False
      self.client = link.connect(self.log, self.loan, deadline=5.0, name='provision')
      return True
    except TimeoutError:
      if self.loan is not None and getattr(self.loan, 'cable', False):
        # No phone dialed in for the whole loan. That is the cable's normal
        # state when nobody is in the car: nothing to provision over until the
        # phone dials, and its dial is what starts the next run (the owner
        # sees it in the port it holds). Not a failure to retry on a timer.
        self.no_host = True
        self.log.warning("jetlink: no phone on the cable, leaving it for the next dial")
        return False
      self.log.exception("jetlink: could not open the link")
      return False
    except Exception:
      self.log.exception("jetlink: could not open the link")
      return False

  # -- provisioning ---------------------------------------------------------

  def fetch_model(self):
    """Download the picked large model, if the comma has not got it whole.

    Minutes on a slow link, so it reports progress and stops when the owner
    stops the run; it is the one call in a run that blocks for long. A stall is
    retried within the run and resumed from where it stopped, by this run or
    the next (Models.fetch_shipped_model); a run gives up only once those
    retries are spent, and the .part waits for the next one.
    """
    if self.fetch_failed:
      return None
    parts = self.parts
    model = parts.models.selected_model() or {}
    size = model.get('size') or 0
    got = 0.0

    def progress(frac: float) -> None:
      nonlocal got
      got = frac
      got_mb, total_mb = int(frac * size) >> 20, size >> 20
      parts.progress.report('download', frac, f"downloading {got_mb} of {total_mb} MB" if size else 'downloading',
                            code='downloading', args={'got_mb': got_mb, 'total_mb': total_mb} if size else None)

    def retrying(error, delay: float) -> None:
      parts.progress.report('download', got, f"download stalled, retrying in {delay:.0f} s",
                            code='download_stalled', args={'retry_s': round(delay)})

    try:
      path = parts.models.fetch_shipped_model(progress=progress, should_stop=self.interrupted, retrying=retrying)
    except Exception:
      if self.stop:
        self.log.warning("jetlink: download stopped, the next run carries on from where it got to")
      elif self.moved():
        self.log.warning("jetlink: download stopped, another model was picked")
      else:
        # the owner starts another run after its backoff, which resumes the .part
        self.log.exception("jetlink: could not fetch the large model")
        parts.progress.report('failed', 1.0, 'download failed, retrying later', code='download_failed')
      self.fetch_failed = True
      return None
    if path is not None and model.get('oid'):
      link.remember_hash(path, model['oid'])   # the download proved it; the upload need not read it again
    return path

  def needs_download(self) -> bool:
    """Could the Jetson need the picked model from the comma? Only while its
    engine is not known to be built and the file is not here."""
    parts = self.parts
    entry = parts.models.selected_model()
    if entry is None:
      return False
    sha256, _ = link.identity(parts, entry)
    if parts.spec.engine_ready_for(sha256):
      return False
    return parts.models.shipped_model_path() is None

  def provision(self) -> bool:
    """Make the Jetson ready for the picked model; a host is attached. The
    hello settles which pick that is, the comma's or a newer one made on the
    server. A server without the model downloads it itself; only one that
    cannot (no internet, or too old) gets the bytes from the comma, fetched
    here then.

    With a store of its own (Models.owns_store) it is the other way round: the
    server gets the comma's copy, fetched here first if need be, and is asked to
    download one itself only when the comma could not and it says it does (its
    hello's `fetches`). A server that leaves models to the comma says no there,
    and is never asked."""
    from jetlink.client import EngineMissing
    parts = self.parts
    parts.progress.report('connect', 0.0, 'connecting', code='connecting')
    hello = self.hello()
    self.log.warning("jetlink: server %s trt %s", hello.get('device'), hello.get('trt_version'))
    parts.models.adopt()
    self.settle_pick()
    entry = parts.models.selected_model()
    if entry is None:
      # no catalog yet; not an error
      parts.spec.clear_ready()
      parts.progress.clear()
      return False
    sha256, nbytes = link.identity(parts, entry)

    # only needed if the server turns out not to have this model and cannot
    # get it; None is a legitimate state here, see EngineMissing below
    model_path = parts.models.shipped_model_path()

    self.log.warning("jetlink: provisioning %s (%d MB, sha %s)",
                     entry.get('name', sha256[:16]), nbytes >> 20, sha256[:16])

    ours_first = parts.models.owns_store()

    def ensure(path, fetch=True):
      return link.ensure(parts, self.client, sha256, nbytes, path, progress=parts.progress.report_with_eta,
                         should_stop=self.interrupted, ref=entry.get('ref'), fetch=fetch)

    try:
      spec = ensure(model_path, fetch=not ours_first)
    except EngineMissing:
      # the server has nothing to build from and could not download it, and
      # neither have we: fetch the model and hand it over in this run. The
      # owner lends the link for the whole run; leaving after the download
      # would put the build a WORKER_BACKOFF later
      if ours_first:
        # by the record it may have had the model, and it has dropped it since
        self.seen[sha256] = False
        parts.spec.clear_ready(sha256)
      if model_path is not None:
        raise
      model_path = self.fetch_model()
      if model_path is None:
        if not ours_first or hello.get('fetches') is not True or self.interrupted():
          raise
        self.log.warning("jetlink: the comma could not get the model, asking the server to download it")
      # a download of minutes can outlast the session; a hello starts a new one
      self.hello()
      spec = ensure(model_path)

    self.seen[spec.sha256] = True
    parts.progress.report('ready', 1.0, 'engine ready', code='engine_ready')
    self.log.warning("jetlink: engine ready for %s", spec.sha256[:16])
    return True

  def settle_pick(self) -> None:
    """Where the pick here is the one that runs, give the model manager a
    moment to settle it (Models.unsettled): a pick made on the server that was
    just asked of it, one the user just made, or a pick that names no model
    yet. So the round prepares the model that will run and not the one it
    replaces, which over the link is an upload and a build of minutes; and it
    ends with the pick named, since the owner takes a change it finds after a
    run as dealt with. One that comes later is a round of its own (moved). From
    here on the round is for the model this leaves picked."""
    models = self.parts.models
    if not models.owns_store():
      return
    deadline = time.monotonic() + PICK_SETTLE
    while models.unsettled() and time.monotonic() < deadline and not self.stop:
      time.sleep(0.1)
    self.round_for = models.selected_model()

  def ready(self) -> bool:
    """Has the server the picked model's engine, by what this run has seen, or
    else by the record?"""
    oid = (self.parts.models.selected_model() or {}).get('oid')
    return self.seen[oid] if oid in self.seen else self.parts.spec.engine_ready_for(oid)

  def stock(self) -> bool:
    """Is the comma's own store in order (Models.owns_store): the picked model's
    ONNX in it, whether or not the server has a copy, so that a server which
    drops its own, or never had it, gets it over the link and with no internet?
    Fetched here if not, the link given back first: minutes that need none of
    it. True when there is nothing (more) to do. Only for a model that is
    picked here: before that it is the server's word, or a default nobody
    chose."""
    models, progress = self.parts.models, self.parts.progress
    models.forget_slot()   # the pick may have got its name while the link was busy
    if models.selected_slot() is None or models.shipped_model_path() is not None:
      return True
    if self.interrupted():
      return False
    self.let_go()
    got = self.fetch_model() is not None
    if self.interrupted():
      return False
    if self.ready():
      # what drives has not changed, and a copy that has to wait for the
      # internet, or for room, is no failure of the big model
      progress.report('ready', 1.0, 'engine ready', code='engine_ready')
    elif got:
      progress.report('waiting', 0.0, 'downloaded, builds when the jetson is on', code='downloaded_waiting_host')
    return got

  def hello(self) -> dict:
    """Say hello with our pick, and pass the answer on to the owner, which
    needs its sleep_after to decide whether letting go of the gadget is worth
    what it costs, never speaks the protocol to learn it, and keeps the
    server's pick and whether it downloads for the comma (Models.heard)."""
    models = self.parts.models
    sent = models.hello_pick()
    hello = models.heard(self.client.hello(timeout=10.0, pick=sent), sent)
    if self.loan is not None:
      self.loan.note_server(hello)
    return hello

  # -- the parked car -------------------------------------------------------

  def without_jetson(self) -> None:
    """No Jetson came to the bind: a car whose Jetson is switched with the
    ignition has none while parked. Only the Jetson needs the model, and one
    that can download it gets it itself when it is on; the comma fetches it
    now only for a Jetson that cannot (no internet when it was last here, or
    too old to say), so the build can start the moment it is. With a store of
    its own the comma always does, after this (stock)."""
    if self.parts.models.owns_store() or not self.has_work():
      return
    if self.needs_download():
      if server_fetches():
        self.parts.progress.report('waiting', 0.0, 'the jetson downloads it when it is on', code='waiting_for_host')
        return
      if self.fetch_model() is None:
        return
    self.parts.progress.report('waiting', 0.0, 'downloaded, builds when the jetson is on',
                               code='downloaded_waiting_host')

  def has_work(self) -> bool:
    """Is there a reason to wake the Jetson? Only things the link can fix count."""
    spec = self.parts.spec.load()
    if spec is None or not self.parts.spec.engine_ready_for(spec.sha256):
      return True
    selected = self.parts.models.selected_model()
    return selected is not None and selected.get('oid') != spec.sha256

  def shutdown_jetson(self, reason: str) -> None:
    """hardwared is shutting the comma down and wants the Jetson off too.
    The request file is removed whatever happens: hardwared is waiting on it."""
    self.log.warning("jetlink: shutting the jetson down: %s", reason)
    try:
      if not self.open_link():
        raise RuntimeError("could not open the link")
      if not self.wait_for_jetson():
        raise TimeoutError(f"no jetson attached within {WAKE_TIMEOUT:.0f} s")
      # a hello first: the gadget can have stayed bound since the last
      # borrower, and the server's session with it. This client's seqs start
      # at 1 again, and the session drops anything at or below the last seq
      # it saw as a replay; only a hello starts it over
      self.hello()
      resp = self.client.shutdown(reason, timeout=5.0)
      self.log.warning("jetlink: jetson answered the shutdown request: %s", resp)
    except Exception:
      self.log.exception("jetlink: could not shut the jetson down")
    finally:
      gadget.finish_shutdown()

  # -- one run --------------------------------------------------------------

  def wait_for_jetson(self) -> bool:
    """Has a host enumerated within WAKE_TIMEOUT? A sleeping Jetson wakes to the bind."""
    return gadget.wait_for_host(WAKE_TIMEOUT, bounce=self.bounce, should_stop=lambda: self.stop,
                                mode=self.parts.settings.mode())

  def bounce(self) -> bool:
    """Ask the owner to bounce the gadget, over the lease. On a phone's cable
    the client's rebind is a no-op: nothing is stuck in an endpoint file."""
    try:
      return bool(self.client.rebind()) if self.client is not None else False
    except Exception:
      self.log.exception("jetlink: could not bounce the gadget")
      return False

  def run(self) -> bool:
    """One provisioning round, and another while the pick here moved during the
    last: the owner looks at the params only between runs, and takes what it
    finds after one as dealt with. True when there is nothing left to do, which
    main() makes the exit status the owner reads."""
    # the setting alone, as the owner that started this run reads it
    if self.parts.settings.mode() == 'off':
      return True

    reason = gadget.pending_shutdown()
    if reason is not None:
      self.shutdown_jetson(reason)
      return True

    # without a warp for this camera the engine would never run; the offroad
    # alert says so, and waking the Jetson to build one would not change it
    if not self.parts.warps.built():
      self.log.warning("jetlink: no warp built for this camera, nothing to provision for")
      return True

    if not self.parts.models.owns_store():
      return self.round()
    while True:
      self.round_for = self.parts.models.selected_model()
      finished = self.round()
      self.parts.models.forget_slot()
      if self.stop or not self.moved():
        return finished
      self.log.warning("jetlink: another model was picked meanwhile, going again for it")
      self.let_go()   # the owner lends one link at a time, this run's last one included
      self.fetch_failed = self.no_host = False

  def round(self) -> bool:
    """What the link is needed for, then the comma's own store where it has one
    (Models.owns_store). In that order: a server that has the model is ready in
    one round trip, and one that lacks it has it fetched and handed over inside
    provision()."""
    models = self.parts.models
    # Nothing to build, unless a model was picked on the server since: a
    # Jetson awake on the bus is asked, which costs a hello and no wake. A
    # phone's cable is there only once the app dials in; one that has is asked
    # where its models come from here, since it may have dropped one as well
    if gadget.link_kind(self.parts.settings.mode()) == 'usb':
      there = gadget.host_attached()
    else:
      there = models.owns_store() and gadget.link_peer() is not None
    if not self.has_work() and not there:
      self.log.warning("jetlink: nothing to provision")
      return not models.owns_store() or self.stock()
    finished = self.over_the_link()
    if not models.owns_store():
      return finished
    had = models.shipped_model_path() is not None
    if not self.stock():
      self.no_host = False   # work of the comma's own is left, which waits for no phone
      return False
    if self.no_host and not had and models.shipped_model_path() is not None:
      # that was a download of minutes, and a phone that dialed in meanwhile was
      # left to this run by the owner, as every dial during a run is
      self.no_host = False
      finished = self.over_the_link()
    return finished

  def over_the_link(self) -> bool:
    """The round's half that needs the link: open it, wait for the host, and
    provision. The link is closed again whatever happened."""
    finished = False
    try:
      if not self.open_link():
        return False
      if not self.wait_for_jetson():
        self.log.warning("jetlink: no jetson within %.0f s, leaving it for the next run", WAKE_TIMEOUT)
        self.close_link()
        self.without_jetson()
        return False
      finished = self.provision()
    except Exception as e:
      if self.moved() and not self.stop:
        self.log.warning("jetlink: left the model that was picked (%s)", e)
      else:
        self.log.exception("jetlink: provisioning failed")
        if self.parts.models.owns_store() and self.ready():
          # it was only asked: what it has by the record drives as before
          self.parts.progress.report('ready', 1.0, 'engine ready', code='engine_ready')
        else:
          self.parts.progress.report('failed', 1.0, 'see the log', code='failed')
    finally:
      self.close_link()
    return finished


def server_fetches() -> bool:
  """Did the server the comma last spoke to say it downloads a model itself
  (its hello's `fetches`, as the owner keeps it)? No for one too old to say."""
  return (gadget.read_record(gadget.SERVER) or {}).get('fetches') is True


def main(argv: list[str] | None = None) -> None:
  """One provisioning round over the fork's adapter, as the owner starts it.
  Exits 0 when nothing is left to do, lending.NO_HOST when no phone was on the
  cable (nothing to do until one dials), and 1 when the owner should try
  again."""
  from jetlink.openpilot.interface import load_adapter
  from jetlink.openpilot.parts import for_this_process
  p = argparse.ArgumentParser(prog='python -m jetlink.openpilot.provision', description=main.__doc__)
  p.add_argument('--adapter', required=True, help="the fork's adapter module")
  args = p.parse_args(argv)
  d = ProvisioningRun(for_this_process(load_adapter(args.adapter)))
  # the owner stops this at the onroad transition; closing the link properly is
  # what keeps the driver healthy for modeld
  signal.signal(signal.SIGTERM, d.request_stop)
  signal.signal(signal.SIGINT, d.request_stop)
  finished = d.run()
  raise SystemExit(0 if finished else (lending.NO_HOST if d.no_host else 1))


if __name__ == "__main__":
  main()
