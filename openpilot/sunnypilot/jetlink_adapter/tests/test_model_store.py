"""
One model store, this device's (FORK.md row 232): the phone's big models come from model_root()/jetlink, over the cable.

Until 2026-12-31 the phone's app picked the model and downloaded it, and this device was told neither. Now the Big Model pick here
names it, the provisioning run fetches its ONNX here, phone or none, and a phone that lacks it is sent that copy with the messages
there were (ENGINE_REQ, need_upload, UPLOAD_CHUNK, UPLOAD_DONE). A pick made in the app is asked of the model manager.

Real here: the provisioning run as jetlinkd starts it, jetlink's lender, client, framing and model library, the resuming and hashing
download, this fork's adapter over the real Params, and the model manager's own lines for a request, a pick with no name and the
link. Faked: the internet, and the phone, which speaks the protocol over a socket and does with a hello and a model request what
JetlinkKit does (Session, EngineHost.request, PickStore.meet; read off its source 2026-12-31). That app knows nothing of this lane.
jetlink's guard fails a test that reaches the machine's own /data, /dev/shm, /sys or ~/.comma.
"""
import contextlib
import hashlib
import io
import json
import random
import signal
import socket
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest import mock

from jetlink import protocol as P
from jetlink.comma import gadget, lending
from jetlink.openpilot import link, models, provision, warp
from jetlink.registry import index as registry_index
from jetlink.registry import lfs
from jetlink.transport.base import LinkError
from jetlink.transport.tcp import TcpTransport

from openpilot.common.params import Params
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS, pick
from openpilot.sunnypilot.jetlink_adapter.tests.test_ethernet_join import Adapter, TheCar
from openpilot.sunnypilot.jetlink_adapter.tests.test_pick import SENTINEL, SMALL, now
from openpilot.sunnypilot.models import manager

CHUNK = 64 << 10
# how long a run waits for what will not come (a phone, the model manager), and for what will: that wait ends as soon as it has
SHORT, LONG = 0.4, 30.0


def onnx(name: str, ref: str, kb: int) -> dict:
  """A model as the index has one, and its bytes."""
  data = random.Random(name).randbytes(kb << 10)
  return {'name': name, 'short_name': name[:2].upper(), 'ref': ref, 'oid': hashlib.sha256(data).hexdigest(), 'size': len(data), 'data': data}


IMPALA, SPRINGBOCK = onnx('Impala Model', 'a' * 40, 300), onnx('Springbock Model', 'b' * 40, 200)
INDEX = {'schema': 1, 'default': SPRINGBOCK['ref'], 'models': [{k: v for k, v in m.items() if k != 'data'} for m in (IMPALA, SPRINGBOCK)]}


class Internet:
  """What this device can reach of it: jetlink's index, and the ONNX files by their hash, a chunk at a time. `during` is called before each
  chunk with the model's name and how much of it has gone out."""

  def __init__(self):
    self.on = True
    self.fetched: list[tuple[str, int]] = []   # (model, from which byte) per download begun
    self.during = lambda name, sent: None

  def open(self, request, timeout=None):
    url = request if isinstance(request, str) else request.full_url
    if not self.on:
      raise urllib.error.URLError('no internet')
    if url == registry_index.INDEX_URL:
      return contextlib.nullcontext(io.BytesIO(json.dumps(INDEX).encode()))
    model = next(m for m in (IMPALA, SPRINGBOCK) if url.endswith(m['oid']))
    asked = None if isinstance(request, str) else request.get_header('Range')
    start = int(asked.removeprefix('bytes=').removesuffix('-')) if asked else 0
    self.fetched.append((model['name'], start))
    body, internet = io.BytesIO(model['data']), self
    body.seek(start)

    class Response:
      status = 206 if asked else 200

      def read(self, n):
        internet.during(model['name'], body.tell())
        if not internet.on:
          raise ConnectionResetError('the internet went away')
        return body.read(n)
    return contextlib.nullcontext(Response())

  def hrefs(self, endpoints, pointer, **_):
    if self.on:
      yield 'test', f'https://lfs.test/{pointer.oid}'


class Phone(threading.Thread):
  """The Jetlink app on the cable: it dials whenever nobody holds its line, and serves the session. `has` are the models on it, `picked` the
  one its app picked, an hour ago."""

  def __init__(self, internet: Internet, has=(), picked: dict | None = None, fetches: bool = True):
    super().__init__(daemon=True)
    self.internet, self.fetches = internet, fetches
    self.has = {m['oid']: m['data'] for m in has}
    self.pick = {**self.identity(picked), 'at': now() - 3600, 'by': 'here'} if picked else None
    self.heard: dict | None = None
    self.hellos: list[dict | None] = []    # the pick in each of this device's hellos
    self.requests: list[dict] = []         # its ENGINE_REQs
    self.at_request = lambda: None         # called at each
    self.mute = False                      # hangs up at a hello
    self.uploaded: list[str] = []          # models it was sent, by name
    self.downloaded: list[str] = []        # models it got from the internet itself
    self.errors: list[BaseException] = []
    self.gone = threading.Event()

  @staticmethod
  def identity(m: dict) -> dict:
    return {'ref': m['ref'], 'sha256': m['oid'], 'nbytes': m['size'], 'name': m['name']}

  def use(self, m: dict) -> None:
    """Use Model, in the app."""
    self.pick = {**self.identity(m), 'at': now(), 'by': 'here'}

  def run(self):
    while not self.gone.wait(0.02):
      try:
        sock = socket.create_connection(gadget.CABLE_ADDR, timeout=0.2)
      except OSError:
        continue   # nobody listens
      transport = TcpTransport(sock)
      try:
        self.serve(transport)
      except LinkError:
        pass       # this device hung up
      except BaseException as e:
        self.errors.append(e)
      finally:
        transport.close()

  def serve(self, t: TcpTransport) -> None:
    request, received = None, {}
    while not self.gone.is_set():
      try:
        msg = t.recv(timeout=0.1)
      except LinkError as e:
        if 'timed out' in str(e) or type(e).__name__ == 'LinkTimeout':
          continue
        raise
      if msg.msg_type == P.Msg.HELLO_REQ:
        if self.mute:
          return
        theirs = json.loads(bytes(msg.payload))['client'].get('pick')
        self.hellos.append(theirs)
        t.send_json(P.Msg.HELLO_RESP, msg.seq, {'protocol': P.VERSION, 'device': 'iPhone', 'cached_models': sorted(self.has), 'loaded': None,
                                                'engine_state': 'none', 'sleep_after': 0, 'pick': self.meet(theirs), 'fetches': self.fetches})
      elif msg.msg_type == P.Msg.ENGINE_REQ:
        request, received = json.loads(bytes(msg.payload)), {}
        self.requests.append(request)
        self.at_request()
        t.send_json(P.Msg.ENGINE_RESP, msg.seq, self.answer(request))
      elif msg.msg_type == P.Msg.UPLOAD_CHUNK:
        payload = bytes(msg.payload)
        received[int.from_bytes(payload[:8], 'little')] = payload[8:]
      elif msg.msg_type == P.Msg.UPLOAD_DONE:
        data = b''.join(received[at] for at in sorted(received))
        if hashlib.sha256(data).hexdigest() != request['sha256']:
          t.send_json(P.Msg.ENGINE_RESP, msg.seq, {'state': 'failed', 'detail': 'sha256 mismatch after upload', 'sha256': request['sha256']})
          continue
        self.has[request['sha256']] = data
        self.uploaded.append(self.name_of(request['sha256']))
        t.send_json(P.Msg.ENGINE_RESP, msg.seq, self.answer(request))

  def answer(self, request: dict) -> dict:
    """EngineHost.request: a model it has is ready (its builds take no time here); one it lacks is need_upload, unless the request says it
    may download it and it can."""
    sha = request['sha256']
    if sha not in self.has and request.get('fetch') and self.fetches:
      self.has[sha] = next(m['data'] for m in (IMPALA, SPRINGBOCK) if m['oid'] == sha)
      self.downloaded.append(self.name_of(sha))
    if sha not in self.has:
      return {'state': 'need_upload', 'sha256': sha, 'chunk': CHUNK, 'detail': 'have 0 of the model'}
    return {'state': 'ready', 'sha256': sha, 'chunk': CHUNK, 'detail': '', 'spec': {
      'sha256': sha, 'nbytes': request['nbytes'], 'frame_skip': request['frame_skip'], 'checkpoint': None,
      'input_shapes': {'new_img': [2, 6, 128, 256]}, 'output_shapes': {'outputs': [1, 18452]}, 'output_slices': {}}}

  @staticmethod
  def name_of(sha: str) -> str:
    return next(m['name'] for m in (IMPALA, SPRINGBOCK) if m['oid'] == sha)

  def meet(self, theirs: dict | None) -> dict | None:
    """PickStore.meet: the newer of the two picks, which is kept, by what this device named last where that settles it."""
    def same(a, b):
      return a is not None and b is not None and (a['ref'] == b['ref'] if a.get('ref') and b.get('ref') else a.get('sha256') == b.get('sha256'))
    before, self.heard = self.heard, theirs
    if theirs is not None and not same(self.pick, theirs):
      if self.pick is None or self.pick['by'] == 'comma' or same(before, self.pick):
        newer = True
      elif same(before, theirs) and abs(before['at'] - theirs['at']) < 1:
        newer = False
      else:
        newer = now() - theirs['age_s'] > self.pick['at']
      if newer:
        self.pick = {**{k: theirs[k] for k in ('ref', 'sha256', 'nbytes', 'name')}, 'at': now() - theirs['age_s'], 'by': 'comma'}
    return {**{k: self.pick[k] for k in ('ref', 'sha256', 'nbytes', 'name', 'by')}, 'age_s': round(now() - self.pick['at'], 1)} if self.pick else None


class TheStore(TheCar):
  """The car parked with the phone picked: jetlinkd's lender on its socket, and whatever a test plugs in."""

  def setUp(self):
    super().setUp()
    self.internet = Internet()
    with socket.socket() as s:
      s.bind(('127.0.0.1', 0))
      cable = s.getsockname()
    for target, name, value in ((gadget, 'CABLE_ADDR', cable), (gadget, 'log', gadget.log), (lending, 'BORROW_TIMEOUT', SHORT),
                                (provision, 'PICK_SETTLE', SHORT), (models, 'DOWNLOAD_RETRY_DELAYS', (0.01,)), (models, 'INDEX_TTL', 0.05),
                                (models, 'INDEX_MISS_RETRY', 0.0), (lfs, 'CHUNK', CHUNK), (lfs, 'lfs_hrefs', self.internet.hrefs),
                                (urllib.request, 'urlopen', self.internet.open), (warp.Warps, 'built', lambda _: True)):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)
    link._hashed.clear()
    self.params = Params()
    self.params.put(KEYS.offroad, True, block=True)
    self.store = Path(manager.Paths.model_root()) / 'jetlink'
    self.assertTrue(self.store.is_relative_to(self.root))
    # jetlinkd as far as a run needs it: it lends its cable to one borrower at a time, and keeps what the server said and whether a phone
    # is dialed in
    gadget.note_link('cable')
    self.loans = 0
    self.lender = lending.Lender(lambda: True, lambda: True, cable=lambda: True, vacate=self.lent, server=self.note_server)
    self.assertTrue(self.lender.start())
    self.addCleanup(self.lender.stop)

  def lent(self) -> None:
    self.loans += 1

  @staticmethod
  def note_server(_, fields: dict) -> None:
    gadget.write_record(gadget.SERVER, fields)

  # -- what a test sets up --

  def picks(self, m: dict | None) -> None:
    """"On the phone" here, with a model or (None) as the car had it on 2026-12-31."""
    if m is None:
      self.params.put(pick.SLOT, SENTINEL, block=True)
    else:
      pick.pick(self.params, pick.PHONE, {k: m[k] for k in ('name', 'short_name', 'ref', 'oid', 'size')})

  def index_here(self) -> None:
    gadget.write_record(self.store / 'index.json', INDEX)

  def file_here(self, m: dict) -> None:
    self.store.mkdir(parents=True, exist_ok=True)
    self.path(m).write_bytes(m['data'])

  def plug_in(self, **kwargs) -> Phone:
    lending.BORROW_TIMEOUT = LONG
    phone = Phone(self.internet, **kwargs)
    phone.start()
    gadget.note_link('cable', '127.0.0.1')
    self.addCleanup(self.unplug, phone)
    return phone

  def unplug(self, phone: Phone) -> None:
    phone.gone.set()
    phone.join(5)
    self.assertEqual(phone.errors, [])

  def model_manager(self) -> None:
    """The model manager's own lines of a tick, from now on and for the life of the test."""
    provision.PICK_SETTLE = LONG
    m = manager.ModelManagerSP.__new__(manager.ModelManagerSP)
    m.params, m.source_models, m._download_ref, m._index_synced, m._index_retry = Params(), {'qcom': [SMALL], 'chestnut': []}, None, -1, 0.0
    stop, failed = threading.Event(), []

    def ticks():
      while not stop.wait(0.02):
        try:
          m._refresh_phone_models()
          m._process_download_requests()
          pick.name_model(m.params)
          pick.follow(m.params)
        except Exception as e:
          failed.append(e)
    t = threading.Thread(target=ticks, daemon=True)
    t.start()

    def done():
      stop.set()
      t.join(5)
      self.assertEqual(failed, [])
    self.addCleanup(done)

  # -- what a test looks at --

  def until(self, what) -> None:
    end = time.monotonic() + LONG
    while not what() and time.monotonic() < end:
      time.sleep(0.01)
    self.assertTrue(what())

  def path(self, m: dict) -> Path:
    return self.store / f"{m['oid'][:16]}.onnx"

  def have(self) -> list[str]:
    """The models here, whole and right."""
    return [m['name'] for m in (IMPALA, SPRINGBOCK) if self.path(m).is_file() and self.path(m).read_bytes() == m['data']]

  def picked(self) -> str | None:
    return (jetlink_adapter.link_model(self.params.get(pick.SLOT)) or {}).get('ref')

  def says(self) -> str | None:
    return (self.params.get(KEYS.progress) or {}).get('code')

  def run_it(self, stop_at=None) -> int:
    """One run as jetlinkd starts it (its argv, in this process), and its exit status. `stop_at` is called with the run before it starts."""
    handlers = {s: signal.getsignal(s) for s in (signal.SIGTERM, signal.SIGINT)}
    run, ops = provision.ProvisioningRun, []

    class Watched(run):
      def __init__(this, parts):
        super().__init__(parts)
        ops.append(parts.op)
        if stop_at is not None:
          stop_at(this)
    try:
      with mock.patch.object(provision, 'ProvisioningRun', Watched), self.assertRaises(SystemExit) as end:
        provision.main(['--adapter', 'openpilot.sunnypilot.jetlink_adapter'])
    finally:
      for s, handler in handlers.items():
        signal.signal(s, handler)
      for op in ops:   # what it wrote in the background is written once its Params are gone
        while op._stores:
          op._stores.popitem()[1]._finalizer()
    return end.exception.code


DONE, NO_PHONE, AGAIN = 0, lending.NO_HOST, 1


class TestTheComasCopy(TheStore):
  def test_it_is_fetched_with_no_phone_on_the_cable(self):
    self.index_here()
    self.picks(IMPALA)
    lent = []

    def during(name, sent):
      if not lent:
        self.until(lambda: not self.lender.lent)   # jetlinkd hears of the end of a loan on a thread of its own
      lent.append(self.lender.lent)
    self.internet.during = during
    self.assertEqual(self.run_it(), NO_PHONE)
    self.assertEqual((self.have(), self.says()), (['Impala Model'], 'downloaded_waiting_host'))
    self.assertEqual(set(lent), {False}, 'a phone that dials in during a download of minutes must find jetlinkd listening')
    # and it is there: nothing more to fetch, the next time or any
    self.assertEqual((self.run_it(), self.internet.fetched), (NO_PHONE, [('Impala Model', 0)]))

  def test_with_nothing_to_do_a_phone_that_is_there_is_asked_and_none_is_waited_for(self):
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    self.assertEqual((self.run_it(), len(phone.hellos), self.loans), (DONE, 1, 1))
    self.assertEqual((self.run_it(), len(phone.hellos), self.loans), (DONE, 2, 2))
    self.assertEqual([r['sha256'] for r in phone.requests], [IMPALA['oid']] * 2)
    phone.gone.set()
    gadget.note_link('cable')
    self.assertEqual((self.run_it(), self.loans), (DONE, 2), 'jetlinkd listens for a phone itself')

  def test_a_phone_that_dropped_its_copy_is_sent_it_when_it_dials_in(self):
    # an app installed again, or one that made room: by the record it had the model, and the next drive would have found out
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    self.assertEqual(self.run_it(), DONE)
    phone.has.clear()
    self.internet.on = False
    self.assertEqual((self.run_it(), phone.uploaded, phone.downloaded, self.says()), (DONE, ['Impala Model'], [], 'engine_ready'))
    # and with no copy here either, and nobody to get one: the page says it failed, and it is work to do from then on
    self.path(IMPALA).unlink()
    phone.has.clear()
    phone.fetches = False
    self.assertEqual((self.run_it(), self.says(), self.params.get(KEYS.spec)['ready']), (AGAIN, 'failed', False))

  def test_a_phone_that_does_not_answer_has_what_it_had(self):
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    self.assertEqual(self.run_it(), DONE)
    phone.mute = True
    self.assertEqual((self.run_it(), self.says()), (AGAIN, 'engine_ready'))

  def test_a_phone_that_lacks_it_is_sent_it_over_the_cable(self):
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in()
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((phone.uploaded, phone.downloaded, self.have()), (['Impala Model'], [], ['Impala Model']))
    self.assertEqual(self.says(), 'engine_ready')
    # by its hash, its size and nothing else: it is not asked to download it
    self.assertEqual({(r['sha256'], r['nbytes'], r.get('fetch', False)) for r in phone.requests}, {(IMPALA['oid'], IMPALA['size'], False)})

  def test_a_phone_that_has_it_is_ready_at_once_and_the_copy_is_fetched_all_the_same(self):
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    asked = []
    self.internet.during = lambda name, sent: asked.append(len(phone.requests))
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((phone.uploaded, phone.downloaded, self.have(), self.says()), ([], [], ['Impala Model'], 'engine_ready'))
    self.assertEqual(set(asked), {1}, 'the phone first: what drives does not wait for a copy')

  def test_with_the_copy_here_a_phone_needs_no_internet_at_either_end(self):
    # an app installed again, or another phone
    self.index_here()
    self.picks(IMPALA)
    self.file_here(IMPALA)
    self.internet.on = False
    phone = self.plug_in(fetches=False)
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((phone.uploaded, self.says()), (['Impala Model'], 'engine_ready'))

  def test_nor_does_it_need_the_index(self):
    # the pick keeps its own hash and size
    self.picks(IMPALA)
    self.file_here(IMPALA)
    self.internet.on = False
    phone = self.plug_in(fetches=False)
    self.assertEqual((self.run_it(), phone.uploaded), (DONE, ['Impala Model']))

  def test_a_copy_that_is_not_the_model_is_never_sent(self):
    self.index_here()
    self.picks(IMPALA)
    self.store.mkdir(parents=True, exist_ok=True)
    self.path(IMPALA).write_bytes(bytes(IMPALA['size']))
    phone = self.plug_in()
    self.assertEqual((self.run_it(), phone.uploaded), (AGAIN, []))

  def test_a_download_that_a_drive_stops_goes_on_where_it_was(self):
    self.index_here()
    self.picks(IMPALA)

    def at_ignition(run):
      self.internet.during = lambda name, sent: run.request_stop() if sent >= 2 * CHUNK else None
    self.assertEqual(self.run_it(at_ignition), AGAIN)
    self.assertEqual(self.have(), [])
    self.internet.during = lambda name, sent: None
    self.assertEqual((self.run_it(), self.have()), (NO_PHONE, ['Impala Model']))
    self.assertEqual([name for name, _ in self.internet.fetched], ['Impala Model'] * 2)
    self.assertGreaterEqual(self.internet.fetched[1][1], 2 * CHUNK)


class TestWhoFetches(TheStore):
  """The comma, and only when it cannot, a phone that says it can. The phone's half of one store is to answer `fetches` false."""

  def setUp(self):
    super().setUp()
    self.index_here()
    self.picks(IMPALA)

  def test_a_comma_with_no_internet_asks_a_phone_that_has_it(self):
    self.internet.on = False
    phone = self.plug_in()
    self.assertEqual(self.run_it(), AGAIN, 'the copy here is still to be fetched')
    self.assertEqual((phone.downloaded, phone.uploaded), (['Impala Model'], []))
    self.assertEqual([r.get('fetch', False) for r in phone.requests], [False, True], 'the comma first')
    self.assertEqual(self.says(), 'engine_ready', 'the phone has its model: a copy that waits is no failure')
    self.internet.on = True
    self.assertEqual((self.run_it(), self.have()), (DONE, ['Impala Model']))

  def test_a_phone_that_leaves_models_to_the_comma_is_never_asked(self):
    self.internet.on = False
    phone = self.plug_in(fetches=False)
    self.assertEqual((self.run_it(), self.says()), (AGAIN, 'failed'))
    self.assertFalse(any('fetch' in r for r in phone.requests))
    self.internet.on = True
    self.assertEqual((self.run_it(), phone.uploaded, phone.downloaded), (DONE, ['Impala Model'], []))

  def test_with_no_phone_and_no_internet_it_is_tried_again(self):
    # not NO_HOST, which waits for a phone to dial: this waits for the internet
    self.internet.on = False
    self.assertEqual((self.run_it(), self.says()), (AGAIN, 'download_failed'))

  def test_no_room_here_is_no_failure_of_a_phone_that_is_ready(self):
    phone = self.plug_in(has=[IMPALA])
    with mock.patch.object(lfs.shutil, 'disk_usage', return_value=mock.Mock(free=0)):
      self.assertEqual((self.run_it(), self.says()), (AGAIN, 'engine_ready'))
    self.assertEqual((phone.requests[0]['sha256'], self.have()), (IMPALA['oid'], []))

  def test_control_without_a_store_of_its_own_the_phone_is_asked_first(self):
    # the rollback: delete Adapter.owns_models
    with mock.patch.object(Adapter, 'owns_models', lambda _: False):
      phone = self.plug_in()
      self.assertEqual(self.run_it(), DONE)
    self.assertEqual((phone.downloaded, phone.uploaded, self.have()), (['Impala Model'], [], []))
    self.assertNotIn('store', phone.hellos[0])


class TestWhoPicks(TheStore):
  """This device. The phone's app asks."""

  def test_the_hello_says_which_model_and_whose_store_it_comes_from(self):
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    self.run_it()
    said = dict(phone.hellos[0])
    self.assertLess(said.pop('age_s'), 60)
    self.assertLess(abs(said.pop('at') - now()), 60)
    self.assertEqual(said, {'ref': IMPALA['ref'], 'sha256': IMPALA['oid'], 'nbytes': IMPALA['size'], 'name': 'Impala Model', 'store': 'comma'})
    # what this fork's phone app makes of it today: a newer pick than its own, so it shows it
    self.assertEqual((phone.pick['ref'], phone.pick['by']), (IMPALA['ref'], 'comma'))

  def first_run(self, index: str) -> None:
    """The car on 2026-12-31: a pick with no model named, no index and no copy here, the phone running what its app picked. Whenever the
    internet comes, the phone runs on as it did, and the model gets its name here and its copy, once."""
    self.picks(None)
    phone = self.plug_in(has=[IMPALA], picked=IMPALA)
    if index == 'before the phone':
      self.model_manager()
      self.until((self.store / 'index.json').exists)
    elif index == 'during the run':
      models.INDEX_TTL = 2.0   # jetlink's own: the run has just looked at the pick, and goes by that for as long
      phone.at_request = lambda: self.picked() or self.model_manager() or self.until(self.picked)
    self.assertEqual(self.run_it(), DONE)
    if index == 'after it':
      self.assertEqual((self.picked(), self.have()), (None, []))
      self.model_manager()
      self.until(self.picked)
      self.assertEqual(self.run_it(), DONE)   # the one jetlinkd starts for a pick that changed after a run
    self.assertEqual((self.picked(), self.have(), self.params.get(KEYS.link)), (IMPALA['ref'], ['Impala Model'], 2))
    self.assertEqual((phone.uploaded, phone.downloaded, {r['sha256'] for r in phone.requests}), ([], [], {IMPALA['oid']}))
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((self.internet.fetched, phone.pick['ref']), ([('Impala Model', 0)], IMPALA['ref']))

  def test_the_cars_own_first_run_with_the_internet_there_first(self):
    self.first_run('before the phone')

  def test_the_cars_own_first_run_with_the_internet_coming_during_it(self):
    self.first_run('during the run')

  def test_the_cars_own_first_run_with_the_internet_after_it(self):
    self.first_run('after it')

  def test_a_phone_with_no_pick_runs_the_default_and_the_pick_here_says_so(self):
    # and the round that begins for it is the one that ends: the first index brings the default its hash, and the model manager the pick
    # its name, and neither is another model
    self.picks(None)
    phone = self.plug_in()
    phone.at_request = lambda: self.picked() or self.model_manager() or self.until(self.picked)
    with mock.patch.object(models, 'DEFAULT_BIG_MODEL_REF', SPRINGBOCK['ref']):
      self.assertEqual(self.run_it(), DONE)
    self.assertEqual((self.picked(), phone.uploaded, self.have()), (SPRINGBOCK['ref'], ['Springbock Model'], ['Springbock Model']))
    self.assertEqual(self.loans, 1, 'the run went again for the model it had just prepared')

  def test_a_pick_in_the_phones_app_becomes_the_pick_here_and_comes_from_here(self):
    self.model_manager()
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    self.assertEqual(self.run_it(), DONE)
    phone.use(SPRINGBOCK)
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((self.picked(), self.params.get(KEYS.link)), (SPRINGBOCK['ref'], 2))
    self.assertEqual((phone.uploaded, phone.downloaded, self.have()), (['Springbock Model'], [], ['Impala Model', 'Springbock Model']))
    self.assertNotIn(IMPALA['oid'], [r['sha256'] for r in phone.requests[1:]], 'the model it replaces was asked for again')
    # both ends name one model from here on
    phone.hellos.clear()
    self.assertEqual((self.run_it(), phone.hellos[-1]['ref'], phone.pick['ref']), (DONE, SPRINGBOCK['ref'], SPRINGBOCK['ref']))

  def test_until_the_model_manager_answers_the_pick_here_runs(self):
    # it is in the middle of a download, say
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA, SPRINGBOCK])
    phone.heard = {**phone.identity(IMPALA), 'at': self.at()}   # it has heard this pick before
    phone.use(SPRINGBOCK)
    self.run_it()
    self.assertEqual({r['sha256'] for r in phone.requests}, {IMPALA['oid']})
    self.assertEqual((self.params.get(KEYS.select), self.picked()), (SPRINGBOCK['ref'], IMPALA['ref']))

  def at(self) -> float:
    return Path(self.params.get_param_path(pick.SLOT)).stat().st_mtime

  def test_a_model_this_device_has_nowhere_to_get_from_is_not_asked_for(self):
    # a file imported in the app, and one of a ref nothing was published for
    self.index_here()
    self.picks(IMPALA)
    phone = self.plug_in(has=[IMPALA])
    for ref, name in ((None, 'his own'), ('c' * 40, 'ADM')):
      with self.subTest(name):
        phone.heard = {**phone.identity(IMPALA), 'at': self.at()}
        phone.pick = {'ref': ref, 'sha256': 'f' * 64, 'nbytes': 7, 'name': name, 'at': now(), 'by': 'here'}
        self.assertEqual(self.run_it(), DONE)
        self.assertIsNone(self.params.get(KEYS.select))
        self.assertEqual((self.picked(), {r['sha256'] for r in phone.requests}), (IMPALA['ref'], {IMPALA['oid']}))
        self.assertTrue(self.log.has(f'{name} was picked on the server; '), self.log.lines())


class TestAnotherPickMeanwhile(TheStore):
  """jetlinkd looks at the pick between runs only, and a run can take many minutes."""

  def setUp(self):
    super().setUp()
    self.index_here()
    self.picks(IMPALA)

  def pick_during(self, name: str, m: dict, at: int = 2 * CHUNK) -> None:
    def during(fetching, sent):
      if fetching == name and sent >= at and self.picked() != m['ref']:
        self.picks(m)
        time.sleep(0.1)   # past the library's look at the slot
    self.internet.during = during

  def test_the_download_of_the_one_it_replaces_is_left(self):
    self.pick_during('Impala Model', SPRINGBOCK)
    self.assertEqual(self.run_it(), NO_PHONE)
    self.assertEqual(self.have(), ['Springbock Model'])
    self.assertLess(self.path(IMPALA).with_name(self.path(IMPALA).name + '.part').stat().st_size, IMPALA['size'])
    self.assertNotEqual(self.says(), 'download_failed')

  def test_with_the_phone_waiting_for_it_too(self):
    # the run holds the link through that download, and the owner lends one at a time
    phone = self.plug_in()
    self.pick_during('Impala Model', SPRINGBOCK)
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((self.have(), phone.uploaded, self.loans), (['Springbock Model'], ['Springbock Model'], 2))
    self.assertEqual(self.says(), 'engine_ready')

  def test_a_phone_that_dials_in_during_the_download_is_served_by_the_same_run(self):
    # jetlinkd leaves such a dial to the run
    phones = []

    def during(fetching, sent):
      if not phones:
        phones.append(self.plug_in())
    self.internet.during = during
    self.assertEqual(self.run_it(), DONE)
    self.assertEqual((phones[0].uploaded, self.have(), self.says()), (['Impala Model'], ['Impala Model'], 'engine_ready'))


if __name__ == '__main__':
  unittest.main()
