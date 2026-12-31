"""
"On the phone" in Models > Big Model (FORK.md rows 148 and 232, review G40): one pick says where the big model runs, which model
that is and what is on the USB-C cable, and JetlinkLink follows the first. Held here, on the real Params, the real model manager's
tick, the real migration, jetlink's own model library and each modeld's own line that decides whether there is a chestnut:
- the file every reader of the link reads says where the pick runs, whoever changed it and whichever model it names;
- nothing of upstream's drops the pick, loads it, or downloads something for it, and the modeld that runs is the small model's;
- a pick that names no model, which was the only kind before, is named after what the phone runs, once that is known;
- a big model asked for by its ref is the phone's from then on, and one it cannot run is refused;
- a link set by hand, which was the only way before that, becomes the pick when manager starts;
- a cable is never a chestnut with the phone picked, nor a guess for any other pick than a chestnut's (review J5; every
  combination is in test_chestnut_gate.py);
- a big model that did not load is 'failed', not one log line.
"""
import ast
import os
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import capnp
from jetlink.comma import gadget
from jetlink.registry.index import NetworkError, parse_index

from openpilot.cereal import custom
from openpilot.common.hardware import usb
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS, pick
from openpilot.sunnypilot.jetlink_adapter.tests.test_ethernet_join import TheCar
from openpilot.sunnypilot.models import helpers, manager
from openpilot.sunnypilot.models.fetcher import ModelFetcher
from openpilot.sunnypilot.system.params_migration import run_migration

OPENPILOT = Path(__file__).resolve().parents[3]  # .../openpilot
Runner = custom.ModelManagerSP.Runner


def model(ref: str, version: int = helpers.REQUIRED_JSON_VERSION, name: str | None = None, short_name: str | None = None):
  """A downloaded model of upstream's catalogs."""
  supercombo = custom.ModelManagerSP.Model(type='supercombo', artifact=custom.ModelManagerSP.Artifact(fileName=f'{ref}.pkl'))
  return custom.ModelManagerSP.ModelBundle(ref=ref, internalName=short_name or ref, displayName=name or f'{ref} (December 18, 2026)',
                                           runner='tinygrad', status='downloaded', minimumSelectorVersion=version, models=[supercombo])


# jetlink's model index as it was served on 2026-12-31, cut to two: the model this car's phone runs, and the index's default
IMPALA = {'ref': 'ac0f90ebba3987bd7cfb64c6d902b14d69a14dfe', 'oid': '4372a461bf5f28e4b85d9e9c9606f7c4d20430e195e4bba87b3db7d76c1f776d',
          'size': 766137036, 'name': 'Impala Model (December 08, 2026)', 'short_name': 'IM'}
SPRINGBOCK = {'ref': '2acfece9d7154f096c6ea80fb6a12a2923c0fa50', 'oid': '833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432',
              'size': 766137036, 'name': 'Springbock Model (December 08, 2026)', 'short_name': 'SM'}
INDEX = {'schema': 1, 'default': SPRINGBOCK['ref'], 'models': [IMPALA, SPRINGBOCK]}

# the car's own two picks (routes 1f7 and 1f8), beside JetlinkLink = 2 set by hand. Comma has published no ONNX of ADM, so the phone
# cannot run it; of upstream's other big model here it has
SMALL, BIG = model('C1.1'), model('ADM')
BIG_ONNX = model(IMPALA['ref'], name=IMPALA['name'], short_name=IMPALA['short_name'])
CATALOG = {'qcom': [SMALL], 'chestnut': [BIG, BIG_ONNX]}
# the slot as the car had it on 2026-12-31: the phone, and no word of which model
SENTINEL = {'index': 0, 'internalName': 'On the phone', 'displayName': 'On the phone', 'status': 'downloaded', 'generation': 0,
            'runner': 'jetlink', 'is20hz': False, 'ref': 'jetlink-phone', 'minimumSelectorVersion': 21}


def now() -> float:
  """The wall clock, which is what a pick is dated by on both ends."""
  return time.time()  # noqa: TID251


class Case(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    # the adapter reads the setting as a file, by params.cc's rule for a PC; the store is this test's own
    self.link_file = Path(self.params.get_param_path(KEYS.link))
    self.assertEqual(jetlink_adapter._params_dir(), self.link_file.parent)
    # jetlink's model library is the real one, on this test's files: its index is what `online` serves (None: no internet)
    self.online, self.fetches = None, 0
    for p in (mock.patch.object(jetlink_adapter, '_hooks', None), mock.patch('jetlink.registry.index.fetch_index', self.fetch_index),
              mock.patch.object(gadget, 'SERVER', self.link_file.parent.parent / 'server.json')):
      p.start()
      self.addCleanup(p.stop)

  def fetch_index(self):
    self.fetches += 1
    if self.online is None:
      raise NetworkError('no internet')
    return self.online, parse_index(self.online)

  def index_here(self, data=INDEX) -> None:
    """This device's copy of the index, as jetlink keeps it."""
    gadget.write_record(Path(Paths.model_root()) / 'jetlink' / 'index.json', data)

  def phone_said(self, runs: dict | None) -> None:
    """The phone's last hello as jetlinkd keeps it (Owner.note_server): the pick its app has, or none."""
    pick = {'ref': runs['ref'], 'sha256': runs['oid'], 'nbytes': runs['size'], 'name': runs['name'], 'at': now() - 3600} if runs else None
    gadget.write_record(gadget.SERVER, {'device': 'iPhone', 'pick': pick, 'fetches': True})

  def named(self) -> str | None:
    """The ref of the model the pick for the link names."""
    return (jetlink_adapter.link_model(self.params.get(pick.SLOT)) or {}).get('ref')

  def slot(self, source: str, bundle) -> None:
    key = helpers.ACTIVE_BUNDLE_KEYS[source]
    self.params.remove(key) if bundle is None else self.params.put(key, bundle.to_dict(), block=True)

  def by_hand(self, link: int) -> None:
    self.params.put(KEYS.link, link, block=True)

  def link(self) -> int:
    return self.params.get(KEYS.link, return_default=True)


class EndOfTick(BaseException):
  """Past main_thread's `except Exception`, which would hide it."""


class TheManager(Case):
  """One real tick of ModelManagerSP.main_thread."""

  def tick(self, chestnut: bool = False, catalog=None, download=None, m=None):
    """`download` in place of the manager's, which is a failure otherwise; 'real' for its own, with nothing on the network. `m` is a
    manager that has ticked before."""
    failed = mock.Mock()
    of_the_manager = {'_process_artifact': mock.AsyncMock()} if download == 'real' else \
                     {'download': download or mock.Mock(side_effect=AssertionError('a download'))}
    state = {'deviceState': SimpleNamespace(chestnutPresent=chestnut)}
    sm = mock.MagicMock(**{'__getitem__.side_effect': state.__getitem__})
    with mock.patch.object(manager.messaging, 'PubMaster'), mock.patch.object(manager.messaging, 'SubMaster', return_value=sm), \
         mock.patch.object(ModelFetcher, 'get_bundles_for_source', lambda _, source: (catalog or CATALOG)[source]), \
         mock.patch.object(helpers, '_bundle_is_valid_locally', return_value=True), \
         mock.patch.object(helpers, 'chestnut_present', return_value=chestnut), \
         mock.patch.multiple(manager.ModelManagerSP, **of_the_manager), \
         mock.patch.object(manager.Ratekeeper, 'keep_time', side_effect=EndOfTick), \
         mock.patch.object(manager.cloudlog, 'exception', failed):
      m = m or manager.ModelManagerSP()
      with self.assertRaises(EndOfTick):
        m.main_thread()
    self.assertEqual(failed.call_args_list, [])
    return m


class TestTheModelManager(TheManager):
  def test_the_link_follows_the_pick_whoever_changed_it(self):
    self.index_here()
    impala = jetlink_adapter.onnx_model(IMPALA['ref'])
    for what, change, link in (('the phone', lambda: self.slot('chestnut', None) or pick.pick(self.params, pick.PHONE), 2),
                               ('the phone, with a model of upstream\'s own list', lambda: pick.pick(self.params, pick.PHONE, impala), 2),
                               ('the same model on a computer', lambda: pick.pick(self.params, pick.COMPUTER, impala), 1),
                               ("a chestnut's model, from anywhere", lambda: self.slot('chestnut', BIG), 0),
                               ('a computer', lambda: pick.pick(self.params, pick.COMPUTER), 1),
                               ('Default', lambda: self.slot('chestnut', None), 0),
                               ('the phone again', lambda: pick.pick(self.params, pick.PHONE), 2),
                               ("Default on sunnylink's page, which empties the slot", lambda: self.params.put(pick.SLOT, {}, block=True), 0),
                               ('a hand on the setting, not on the pick', lambda: self.by_hand(2), 0)):
      with self.subTest(what):
        change()
        self.tick()
        self.assertEqual(self.link(), link)

  def test_a_chestnuts_model_says_so_in_the_tick_its_download_finishes(self):
    # the drive may start before the next one, which stops the manager. The manager's own _download_bundle, on a car with nothing picked
    self.by_hand(2)
    self.params.put('ModelManager_DownloadRef', BIG.ref, block=True)
    self.tick(download='real')
    self.assertEqual((pick.picked(self.params), self.link()), (None, 0))
    self.assertEqual((self.params.get(pick.SLOT)['ref'], jetlink_adapter.target(self.params.get(pick.SLOT))), (BIG.ref, pick.CHESTNUT))
    self.assertEqual(helpers.get_selected_bundle(self.params, 'chestnut').models[0].artifact.fileName, f'{BIG.ref}.pkl')
    # the small slot's own never does: at boot upstream copies it into an empty big one
    self.slot('chestnut', None)
    self.params.put('ModelManager_DownloadRef', SMALL.ref, block=True)
    self.tick(download='real')
    self.assertNotIn('overrides', self.params.get(helpers.ACTIVE_BUNDLE_KEYS['qcom']))

  def test_nothing_of_upstreams_drops_the_phone_or_downloads_for_it(self):
    self.index_here()
    # a pick that names no model, one of upstream's own list, whose file it would check, and one that list does not have
    for small, named in ((SMALL, None), (None, None), (SMALL, IMPALA), (None, IMPALA), (SMALL, SPRINGBOCK)):
      for chestnut in (False, True):
        with self.subTest(small=small and small.ref, named=named and named['name'], chestnut=chestnut):
          self.slot('qcom', small)
          self.slot('chestnut', None)
          pick.pick(self.params, pick.PHONE, named and jetlink_adapter.onnx_model(named['ref']))
          m = self.tick(chestnut)
          self.assertEqual((pick.picked(self.params), self.link(), self.named()), (pick.PHONE, 2, named and named['ref']))
          self.assertIsNone(self.params.get('ModelManager_DownloadRef'), 'a small model was fetched for the phone')
          # what this device runs, and the list the page takes for its small models, a chestnut there or not
          self.assertEqual(m.active_bundle and m.active_bundle.ref, small and small.ref)
          self.assertEqual([b.ref for b in m.available_models], [SMALL.ref])
    # control: a chestnut's model does need a custom small one beside it
    self.slot('qcom', None)
    self.slot('chestnut', BIG)
    self.tick(download=mock.Mock())
    self.assertIsNotNone(self.params.get('ModelManager_DownloadRef') or None, 'control')

  def test_a_new_catalog_version_drops_models_and_not_the_phone(self):
    self.index_here()
    for named in (None, jetlink_adapter.onnx_model(IMPALA['ref'])):
      with self.subTest(named=named and named['name']):
        pick.pick(self.params, pick.PHONE, named)
        self.slot('qcom', SMALL)
        with mock.patch.object(helpers, 'REQUIRED_JSON_VERSION', helpers.REQUIRED_JSON_VERSION + 1):
          self.tick(catalog={'qcom': [], 'chestnut': []})
          self.assertIsNone(self.params.get(pick.ACTIVE_BUNDLE_KEYS['qcom']), 'control: an old model is dropped')
          self.assertEqual((pick.picked(self.params), self.link(), self.named()), (pick.PHONE, 2, named and named['ref']))

  def test_the_modeld_that_runs_is_the_small_models(self):
    # with a chestnut on the port too: a runner neither modeld has would leave the drive without one
    self.index_here()
    for small, runner in ((SMALL, Runner.tinygrad), (None, Runner.stock)):
      for named in (None, jetlink_adapter.onnx_model(IMPALA['ref'])):
        with self.subTest(small=small and small.ref, named=named and named['name']), mock.patch.object(helpers, 'chestnut_present', return_value=True):
          self.slot('qcom', small)
          pick.pick(self.params, pick.PHONE, named)
          self.assertEqual(helpers.get_active_model_runner(self.params, force_check=True), runner)


class TestTheModelItNames(TheManager):
  """Where the pick runs and which model it names are two things, and only the first is what is on the cable."""

  def setUp(self):
    super().setUp()
    self.index_here()
    self.impala, self.springbock = (jetlink_adapter.onnx_model(m['ref']) for m in (IMPALA, SPRINGBOCK))

  def written(self) -> int:
    return os.stat(self.params.get_param_path(pick.SLOT)).st_mtime_ns

  def test_what_the_slot_holds(self):
    pick.pick(self.params, pick.PHONE, self.impala)
    raw = self.params.get(pick.SLOT)
    self.assertEqual({k: raw[k] for k in ('ref', 'runner', 'displayName', 'internalName', 'minimumSelectorVersion')},
                     {'ref': IMPALA['ref'], 'runner': 'jetlink', 'displayName': IMPALA['name'], 'internalName': 'IM', 'minimumSelectorVersion': 21})
    self.assertFalse(raw.get('models'), 'a file for this device to load, or to download')
    self.assertEqual({o['key']: o['value'] for o in raw['overrides']}, {'target': 'jetlink-phone', 'sha256': IMPALA['oid'], 'nbytes': '766137036'})
    # and as jetlink reads it, whatever became of the index: which is what the hello carries (test_model_store.py)
    self.assertEqual(jetlink_adapter.link_model(raw), {'ref': IMPALA['ref'], 'displayName': IMPALA['name'], 'sha256': IMPALA['oid'], 'nbytes': 766137036})

  def test_a_real_ref_never_turns_the_link_off(self):
    # it did, by the letter of the old rule: the link was on for the two names of a place, and off for any model's ref
    for where, link in ((pick.PHONE, 2), (pick.COMPUTER, 1)):
      for named in (self.impala, self.springbock):
        with self.subTest(where, named=named['name']):
          pick.pick(self.params, where, named)
          for _ in range(2):
            self.assertEqual((pick.picked(self.params), self.link(), self.named()), (where, link, named['ref']))
            self.tick()
            run_migration(self.params)

  def test_choosing_the_place_again_keeps_the_model(self):
    pick.pick(self.params, pick.PHONE, self.impala)
    at = self.written()
    pick.pick(self.params, pick.PHONE)
    pick.pick(self.params, pick.PHONE, self.impala)
    self.tick()
    # not written again: the param's date is when the pick was made, and the phone goes by it (PickStore)
    self.assertEqual((self.named(), self.written()), (IMPALA['ref'], at))
    pick.pick(self.params, pick.COMPUTER)
    self.assertEqual((self.named(), pick.picked(self.params), self.link()), (IMPALA['ref'], pick.COMPUTER, 1))
    # a chestnut's model is not one the phone was picked to run
    self.slot('chestnut', BIG)
    pick.pick(self.params, pick.PHONE)
    self.assertEqual((self.named(), pick.picked(self.params)), (None, pick.PHONE))

  def test_a_link_pick_that_does_not_say_where_is_still_on_the_link(self):
    # a param written from elsewhere, say. The setting says which, and it never goes off for it
    pick.pick(self.params, pick.PHONE, self.impala)
    bare = {k: v for k, v in self.params.get(pick.SLOT).items() if k != 'overrides'}
    for link, where in ((2, pick.PHONE), (1, pick.COMPUTER), (0, pick.PHONE)):
      with self.subTest(link=link):
        self.by_hand(link)
        self.params.put(pick.SLOT, bare, block=True)
        self.assertEqual(pick.picked(self.params), where)
        pick.follow(self.params)
        self.assertEqual(self.link(), link or 2)

  def test_what_is_no_pick_for_the_link(self):
    for bundle in (None, {}, [], 'jetlink-phone', {'ref': IMPALA['ref'], 'runner': 'tinygrad'}, {'ref': ['jetlink-phone'], 'runner': 'tinygrad'},
                   {'ref': IMPALA['ref'], 'runner': 'tinygrad', 'overrides': [{'key': 'target', 'value': 'jetlink-phone'}]},
                   {'runner': 'tinygrad', 'overrides': [{'key': ['target']}, 7, None]}, {'runner': 'tinygrad', 'overrides': {'target': 'jetlink-phone'}}):
      with self.subTest(bundle=bundle):
        self.assertNotIn(jetlink_adapter.target(bundle), jetlink_adapter.LINKS)
        self.assertIsNone(jetlink_adapter.link_model(bundle))


class TestAPickThatNamesNoModel(TheManager):
  """The car's own slot of 2026-12-31, a link set by hand, or "On the phone" picked with the phone away: which model that is, the
  phone's app says, and from then on it is picked here."""

  def setUp(self):
    super().setUp()
    self.params.put(pick.SLOT, SENTINEL, block=True)
    self.by_hand(2)

  def test_the_cars_own_first_boot(self):
    # the phone is on its cable, running the Impala Model; this device has never had an index
    self.online = INDEX
    run_migration(self.params)
    self.tick()
    self.assertEqual((self.named(), self.link(), pick.picked(self.params)), (None, 2, pick.PHONE), 'nobody here knows before its hello')
    self.phone_said(IMPALA)
    self.tick()
    self.assertEqual((self.named(), self.link(), pick.picked(self.params)), (IMPALA['ref'], 2, pick.PHONE))
    self.assertEqual(jetlink_adapter.link_model(self.params.get(pick.SLOT))['sha256'], IMPALA['oid'])
    at = os.stat(self.params.get_param_path(pick.SLOT)).st_mtime_ns
    self.phone_said(SPRINGBOCK)   # once: a pick made in the app after this one is asked for (TestAModelAskedFor)
    self.tick()
    self.assertEqual((self.named(), os.stat(self.params.get_param_path(pick.SLOT)).st_mtime_ns), (IMPALA['ref'], at))

  def test_a_phone_with_no_pick_runs_the_default(self):
    self.index_here()
    self.phone_said(None)
    self.tick()
    self.assertEqual(self.named(), SPRINGBOCK['ref'])

  def test_without_an_index_here_it_is_left_as_it_is(self):
    # never online: the phone runs what it has, as before
    self.phone_said(IMPALA)
    self.tick()
    self.assertEqual((self.named(), self.link()), (None, 2))

  def test_a_file_of_the_phones_own_is_left_as_it_is(self):
    # imported in the app, so no index has it. The next hello may say another, and jetlink's readers look at the owner's record of it
    # every 2 s: what is made a pick may not be that old
    self.index_here()
    self.phone_said({**IMPALA, 'ref': None, 'oid': 'f' * 64, 'name': 'a file of his own'})
    self.tick()
    self.assertEqual((self.named(), self.link()), (None, 2))
    self.phone_said(SPRINGBOCK)
    self.tick()
    self.assertEqual((self.named(), self.link()), (SPRINGBOCK['ref'], 2))

  def test_a_model_the_phone_knows_by_its_file_alone_gets_its_ref(self):
    self.index_here()
    self.phone_said({**IMPALA, 'ref': None})
    self.tick()
    self.assertEqual(self.named(), IMPALA['ref'])

  def test_nothing_else_is_named(self):
    self.index_here()
    self.phone_said(IMPALA)
    for bundle in (BIG, None):
      with self.subTest(bundle and bundle.ref):
        self.slot('qcom', SMALL)
        self.slot('chestnut', bundle)
        self.tick()
        self.assertEqual((self.params.get(pick.SLOT) or {}).get('ref'), bundle and bundle.ref)
        self.assertEqual(self.link(), 0)


class TestAModelAskedFor(TheManager):
  """ModelManager_DownloadRef while the big model runs on the phone: this device's page, sunnylink's, or a pick made in the phone's app
  (jetlink's Models.adopt). `tick` fails on any download."""

  def setUp(self):
    super().setUp()
    self.index_here()
    pick.pick(self.params, pick.PHONE, jetlink_adapter.onnx_model(SPRINGBOCK['ref']))

  def ask(self, ref: str, **kwargs) -> None:
    self.params.put('ModelManager_DownloadRef', ref, block=True)
    self.tick(**kwargs)

  def test_it_is_the_phones_from_then_on_and_nothing_is_downloaded_in_upstreams_format(self):
    self.ask(IMPALA['ref'])
    self.assertEqual((self.named(), pick.picked(self.params), self.link()), (IMPALA['ref'], pick.PHONE, 2))
    self.assertIsNone(self.params.get('ModelManager_DownloadRef'))

  def test_a_model_only_the_index_lists(self):
    # the phone's app shows the whole index, and upstream's list for a chestnut is another one
    self.ask(IMPALA['ref'], catalog={'qcom': [SMALL], 'chestnut': [BIG]})
    self.assertEqual((self.named(), self.link()), (IMPALA['ref'], 2))
    self.assertIsNone(self.params.get('ModelManager_DownloadRef'))

  def test_one_with_no_onnx_is_refused_and_the_pick_stands(self):
    with mock.patch.object(pick.cloudlog, 'error') as said:
      self.ask(BIG.ref)
    self.assertEqual((self.named(), pick.picked(self.params), self.link()), (SPRINGBOCK['ref'], pick.PHONE, 2))
    self.assertIsNone(self.params.get('ModelManager_DownloadRef'))
    self.assertIn('ADM', said.call_args.args[0])

  def test_a_small_model_is_upstreams_as_ever(self):
    download = mock.Mock(side_effect=lambda bundle, path, source: self.slot(source, bundle))
    self.ask(SMALL.ref, download=download)
    self.assertEqual([c.args[2] for c in download.call_args_list], ['qcom'])
    self.assertEqual((self.named(), self.link()), (SPRINGBOCK['ref'], 2))

  def test_a_ref_nobody_knows_is_left_where_it_is(self):
    self.ask('c' * 40)
    self.assertEqual(self.params.get('ModelManager_DownloadRef'), 'c' * 40)
    self.assertEqual((self.named(), self.link()), (SPRINGBOCK['ref'], 2))

  def test_without_the_phone_it_is_a_chestnuts(self):
    self.slot('chestnut', None)
    self.slot('qcom', SMALL)
    self.ask(IMPALA['ref'], download='real')
    self.assertEqual((self.params.get(pick.SLOT)['ref'], self.params.get(pick.SLOT)['runner']), (IMPALA['ref'], 'tinygrad'))
    self.assertEqual((jetlink_adapter.target(self.params.get(pick.SLOT)), self.link()), (pick.CHESTNUT, 0))


class TestTheListOfWhatThePhoneRuns(TheManager):
  """jetlink's model index on this device: fetched by the model manager while the phone is picked, as fresh as upstream's list."""

  def setUp(self):
    super().setUp()
    self.online = INDEX
    self.slot('qcom', SMALL)

  def synced(self, at: int) -> None:
    self.params.put('ModelManager_LastSyncTime_Chestnut', at, block=True)

  def test_it_is_fetched_with_upstreams_list_and_not_every_tick(self):
    self.synced(100)
    m = self.tick()
    self.assertEqual(self.fetches, 0, 'nobody runs a model of it')
    pick.pick(self.params, pick.PHONE)
    for _ in range(3):
      m = self.tick(m=m)
    self.assertEqual(self.fetches, 1)
    self.assertEqual(jetlink_adapter.onnx_model(IMPALA['ref'])['oid'], IMPALA['oid'])
    self.synced(200)   # an hour later, or the refresh button
    self.tick(m=m)
    self.assertEqual(self.fetches, 1, 'at most once a minute')
    with mock.patch.object(manager, 'INDEX_RETRY', 0.0):
      m._index_retry = 0.0
      for _ in range(3):
        self.tick(m=m)
    self.assertEqual(self.fetches, 2)

  def test_offline_it_asks_again_and_keeps_what_it_had(self):
    self.index_here()
    self.online = None
    pick.pick(self.params, pick.PHONE)
    with mock.patch.object(manager, 'INDEX_RETRY', 0.0):
      m = self.tick()
      self.tick(m=m)
    self.assertEqual(self.fetches, 2)
    self.assertIsNotNone(jetlink_adapter.onnx_model(IMPALA['ref']))


class TestTheReaders(Case):
  """JetlinkLink stays a file with a number in it, for what reads it before Python or without Params."""

  def launch_draws_nothing(self) -> bool:
    """launch_chffrplus.sh's own test, on this store."""
    script = (OPENPILOT.parent / 'launch_chffrplus.sh').read_text().splitlines()
    [line] = [line.strip() for line in script if 'JetlinkLink' in line and line.strip().startswith('if ')]
    test = line.removeprefix('if ').removesuffix('; then').replace('/data/params/d', str(self.link_file.parent))
    return subprocess.run(['bash', '-c', test.replace('jetlink/comma/jetlink-root.sh', __file__)], check=False).returncode == 0

  def test_every_reader_reads_the_pick(self):
    # in processes that are already running: a pick needs no reboot
    from jetlink.openpilot.settings import FileParams, Settings
    hooks = mock.patch.object(jetlink_adapter, '_hooks', None)   # this process's, over this test's store
    hooks.start()
    self.addCleanup(hooks.stop)
    for ref, said, mode in ((pick.PHONE, b'2', 'ios'), (pick.COMPUTER, b'1', 'usb'), (None, b'0', 'off')):
      with self.subTest(ref):
        if ref is None:
          self.slot('chestnut', None)
          pick.follow(self.params)
        else:
          pick.pick(self.params, ref)
        self.assertEqual(self.link_file.read_bytes(), said)
        self.assertEqual(jetlink_adapter.link_on(), ref is not None)
        self.assertEqual(Settings(FileParams(self.link_file.parent), jetlink_adapter._adapter_class().KEYS).mode(), mode)
        self.assertEqual(self.launch_draws_nothing(), ref is not None)
        self.assertEqual(jetlink_adapter.should_run(False, self.params, None), ref is not None, "manager's jetlinkd")

  def test_never_picked_is_off_and_writes_nothing(self):
    pick.follow(self.params)
    self.assertFalse(self.link_file.exists())
    self.assertFalse(self.launch_draws_nothing())


class TestALinkSetByHand(Case):
  """manager's start. Without this, the first boot of this build would have read the car's chestnut model as the pick, turned
  its owner's phone off, and taken the adapter in its port for a chestnut."""

  def test_the_cars_own_settings(self):
    self.slot('qcom', SMALL)
    self.slot('chestnut', BIG)
    self.by_hand(2)
    run_migration(self.params)
    self.assertEqual((pick.picked(self.params), self.link()), (pick.PHONE, 2))
    self.assertEqual(helpers.get_selected_bundle(self.params, 'qcom').ref, SMALL.ref)

  def test_every_other_start(self):
    for link, big, picked in ((2, None, pick.PHONE),        # what an older build leaves: it drops the runner it does not know
                              (1, None, pick.COMPUTER), (0, None, None), (0, BIG, None), (None, BIG, None)):
      with self.subTest(link=link, big=big and big.ref):
        self.slot('qcom', None)
        self.slot('chestnut', big)
        self.params.remove(KEYS.link) if link is None else self.by_hand(link)
        for _ in range(2):   # and again at the next one
          run_migration(self.params)
          self.assertEqual((pick.picked(self.params), self.link()), (picked, link or 0))
          if picked is None and big is not None:
            self.assertEqual(helpers.get_selected_bundle(self.params, 'chestnut').ref, big.ref)

  def test_an_older_build_drops_the_pick_and_keeps_the_link(self):
    # a rollback: its schema has no such runner, so its model manager resets the slot, and JetlinkLink is its setting again. With a model
    # named or not: the build before 2026-12-31 knows the runner and not the ref, and picks the phone again at its start, as above
    self.index_here()
    pick.pick(self.params, pick.PHONE, jetlink_adapter.onnx_model(IMPALA['ref']))
    raw = self.params.get(pick.SLOT)
    self.assertEqual(raw['runner'], 'jetlink')
    with self.assertRaises(capnp.lib.capnp.KjException):
      custom.ModelManagerSP.ModelBundle(**{**raw, 'runner': 'a runner this build does not know'})
    self.assertEqual(self.link_file.read_bytes(), b'2')


def of_modeld_v2(*names: str) -> dict:
  """Functions of modeld_v2's own, compiled from its source: importing it would start a GPU."""
  tree = ast.parse((OPENPILOT / 'sunnypilot/modeld_v2/modeld.py').read_text())
  functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
  assert len(functions) == len(names), names
  scope: dict = {'os': os}
  exec(compile(ast.Module(functions, []), 'modeld_v2', 'exec'), scope)
  return {name: scope[name] for name in names}


class TheCable(Case):
  """The car's own port: its hubs, the modem on the other controller, and a cable in it with nothing enumerated. And the files of the
  models it has picked, on disk, which is what makes modeld_v2 ask what is on that port at all."""

  def setUp(self):
    super().setUp()
    for bundle in (SMALL, BIG, BIG_ONNX):
      self.on_disk(bundle)
    self.sys = Path(tempfile.mkdtemp())
    (self.sys / 'bus').mkdir()
    self.addCleanup(mock.patch.stopall)
    mock.patch.object(usb, 'USB_DEVICES_PATH', self.sys / 'bus').start()
    mock.patch('openpilot.selfdrive.modeld.helpers.USB_DEVICES_PATH', self.sys / 'bus').start()
    mock.patch.object(usb, 'TYPEC_CC_ORIENTATION_PATH', self.sys / 'cc').start()
    mock.patch.object(usb, 'UDC_PATH', self.sys / 'udc').start()
    (self.sys / 'cc').write_text('1\n')   # a cable is on the port
    self.device('a600000', 'usb3', '1d6b', '0002', '09')
    self.device('a600000', 'usb4', '1d6b', '0003', '09')
    self.device('a800000', 'usb1', '1d6b', '0002', '09')
    self.device('a800000', '1-1', '2c7c', '0125', 'ef')

  @staticmethod
  def on_disk(bundle) -> None:
    path = Path(Paths.model_root()) / bundle.models[0].artifact.fileName
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b'a model')

  def usb_host(self, said: str) -> None:
    """What this device's own controller says of a host on the cable: a phone or a computer, for which it is the gadget."""
    state = self.sys / 'udc' / 'a600000.dwc3' / 'state'
    state.parent.mkdir(parents=True, exist_ok=True)
    state.write_text(said + '\n')

  def device(self, controller, name, vendor, product, device_class, said='something'):
    d = self.sys / 'devices' / f'{controller}.ssusb' / f'{controller}.dwc3' / name
    d.mkdir(parents=True)
    for file, value in (('idVendor', vendor), ('idProduct', product), ('bDeviceClass', device_class), ('product', said)):
      (d / file).write_text(value + '\n')
    (self.sys / 'bus' / name).symlink_to(d, target_is_directory=True)

  def modelds_say(self) -> dict[str, bool]:
    """The CHESTNUT line of each modeld's main(), as it is written, over its own names."""
    said = {}
    for name, path in (('modeld', 'selfdrive/modeld/modeld.py'), ('modeld_v2', 'sunnypilot/modeld_v2/modeld.py')):
      main = next(n for n in ast.parse((OPENPILOT / path).read_text()).body if isinstance(n, ast.FunctionDef) and n.name == 'main')
      [line] = [n.value for n in main.body if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', None) == 'CHESTNUT']
      from openpilot.selfdrive.modeld.helpers import chestnut_present
      # this repo's own source: importing either modeld to run the line would start a GPU
      said[name] = bool(eval(compile(ast.Expression(line), path, 'eval'), {
        'jetlink_adapter': jetlink_adapter, 'chestnut_present': chestnut_present, 'cable_connected': usb.cable_connected,
        'usb_host_connected': usb.usb_host_connected, 'chestnut_compiled': lambda: True,
        'get_active_bundle': helpers.get_active_bundle, **of_modeld_v2('_pkl_exists', '_find_driving_pkl')}))
    return said


class TestWhatIsOnTheCable(TheCable):
  """Review J5, on that port: with the RTL8156 that is always in it, and without."""

  def test_with_the_phone_picked_nothing_on_the_cable_is_a_chestnut(self):
    self.slot('qcom', SMALL)
    pick.pick(self.params, pick.PHONE)
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})   # the phone itself: no device of the comma's
    self.device('a600000', '4-1', '0bda', '8156', '00')
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})
    self.device('a600000', '4-2', 'add1', '0001', '00', usb.CHESTNUT_USB_PRODUCT)
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False}, 'the small model would have been loaded on it')

  def test_without_the_phone_the_adapter_is_no_chestnut_and_a_bare_cable_is_a_guess_for_a_chestnuts_model_only(self):
    self.slot('qcom', SMALL)
    self.slot('chestnut', BIG)   # what the car has had since before the phone, its file on disk: it does not say what it runs on
    pick.follow(self.params)
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False}, 'a big model on disk is no chestnut on the port')
    self.params.put(pick.SLOT, pick.for_chestnut(BIG.to_dict()), block=True)
    self.assertEqual(self.modelds_say(), {'modeld': True, 'modeld_v2': True}, "upstream's guess, for a model picked to run on one")
    self.device('a600000', '4-1', '0bda', '8156', '00')
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})
    self.device('a600000', '4-2', 'add1', '0001', '00', usb.CHESTNUT_USB_PRODUCT)
    self.assertEqual(self.modelds_say(), {'modeld': True, 'modeld_v2': True}, 'a chestnut that is there is one')

  def test_a_usb_host_on_the_cable_is_no_chestnut(self):
    # a computer, or a phone that is not the pick: this device is the gadget then, so nothing enumerates here and only its own
    # controller says that somebody is on the cable
    self.params.put(pick.SLOT, pick.for_chestnut(BIG.to_dict()), block=True)
    for said, chestnut in (('not attached', True), ('suspended', False), ('configured', False)):
      with self.subTest(said):
        self.usb_host(said)
        self.assertEqual(self.modelds_say(), {'modeld': chestnut, 'modeld_v2': chestnut})

  def test_a_chestnut_in_its_rom_is_still_on_its_way(self):
    self.slot('chestnut', BIG)
    self.device('a600000', '4-1', '174c', '2464', '00')
    self.assertEqual(self.modelds_say(), {'modeld': True, 'modeld_v2': True})

  def test_turning_the_phone_off_on_this_car(self):
    # Default, then a boot: upstream fills the empty big slot with the small model until the model manager has looked at it,
    # and with the adapter in the port that was a chestnut, 20 s of waiting and "Big Model Failed" at the ignition
    self.slot('qcom', SMALL)
    pick.pick(self.params, pick.PHONE)
    self.device('a600000', '4-1', '0bda', '8156', '00')
    self.slot('chestnut', None)
    pick.follow(self.params)
    run_migration(self.params)
    self.assertEqual(helpers.get_selected_bundle(self.params, 'chestnut').ref, SMALL.ref, 'control: the slot was filled')
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})


class TestHowItIsDoing(unittest.TestCase):
  """pick.state(), what the page is told."""

  def status(self, **said):
    from jetlink.openpilot.status import Status
    return Status(**{'enabled': True, 'mode': 'ios', 'transport': 'iOS over USB', 'present': True, 'port': 'host', 'ready': True,
                     'reason': None, 'progress': None, 'model': 'x', 'default_model': 'x', **said})

  def test_onroad_modeld_decides(self):
    for want, seen, said in (
      ('loading', False, {}),                                        # modeld is starting
      ('failed', True, {}),                                          # it drives and never joined: the load failed
      ('failed', True, {'running': 'unavailable'}),
      ('loading', True, {'running': 'joining'}), ('loading', True, {'running': 'retrying'}),
      ('loading', True, {'running': 'joining', 'present': False, 'reason': 'the link says no'}),   # a live join tries again
      ('waiting', True, {'running': 'ready'}),
      ('loading', True, {'running': 'running'}),                     # swapped in, no answer yet
      ('driving', True, {'running': 'running', 'active': True}),
      ('shadow', True, {'running': 'joining', 'shadow': True}),
      ('failed', True, {'shadow': True}),
    ):
      with self.subTest(want=want, seen=seen, **said):
        self.assertEqual(pick.state(self.status(**said), True, seen), want)

  def test_parked_the_links_files_do(self):
    for want, said in (
      ('ready', {}), ('ready', {'ready': False, 'standin': 'the last one built'}), ('loading', {'ready': False}),
      ('absent', {'present': False}),
      ('shadow', {'shadow': True}), ('shadow', {'shadow': True, 'present': False}),
      ('failed', {'reason': 'no warp built for this camera'}), ('failed', {'progress': {'stage': 'failed'}}),
      ('failed', {'enabled': False}),                                # a chestnut is on the port
      ('ready', {'progress': {'stage': 'connect'}}),                 # the last drive's line, which nobody clears
    ):
      with self.subTest(want=want, **said):
        self.assertEqual(pick.state(self.status(**said), False, True), want)

  def test_without_a_snapshot(self):
    for on, want in ((True, 'failed'), (False, 'loading')):
      with mock.patch.object(jetlink_adapter, 'link_on', return_value=on):
        self.assertEqual(pick.state(None, True, True), want)

  def test_every_answer_is_one_the_page_knows(self):
    self.assertEqual(len(set(pick.STATES)), 7)


class TestALoadThatFails(TheCar):
  """The defect that hid for eight drives: modeld's attach() raises inside jetlink and hands the small model back. Through this
  fork's hooks on the car's files."""

  def test_it_is_failed_once_modeld_drives(self):
    from jetlink.openpilot import link, warp
    small = object()
    with mock.patch.object(link, 'present_early'), \
         mock.patch.object(warp.Warps, 'load', side_effect=AttributeError("'QCOMDevice' object has no attribute '_gpu_alloc'")):
      self.assertTrue(jetlink_adapter.prepare(False))
      self.assertIs(jetlink_adapter.attach(small, small, 1928, 1208), small)
    self.assertTrue(self.log.has('jetlink load failed'), 'control: this is that failure')
    self.the_car()   # its owner's heartbeat, now
    status = jetlink_adapter.status()
    self.assertIsNone(status.reason, 'control: the link itself has nothing to say against it')
    self.assertEqual(pick.state(status, True, False), 'loading')
    self.assertEqual(pick.state(status, True, True), 'failed')


if __name__ == '__main__':
  unittest.main()
