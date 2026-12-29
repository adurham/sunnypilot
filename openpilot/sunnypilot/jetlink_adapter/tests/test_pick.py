"""
"On the phone" in Models > Big Model (FORK.md row 148, review G40): one pick says where the big model runs and what is on
the USB-C cable, and JetlinkLink follows it. Held here, on the real Params, the real model manager's tick, the real migration
and each modeld's own line that decides whether there is a chestnut:
- the file every reader of the link reads says what the pick says, whoever changed the pick;
- nothing of upstream's drops the pick, loads it, or downloads something for it, and the modeld that runs is the small model's;
- a link set by hand, which was the only way before, becomes the pick when manager starts;
- a cable is never a chestnut with the phone picked, nor when something else has enumerated on it (review J5);
- a big model that did not load is 'failed', not one log line.
"""
import ast
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import capnp

from openpilot.cereal import custom
from openpilot.common.hardware import usb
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


def model(ref: str, version: int = helpers.REQUIRED_JSON_VERSION):
  """A downloaded model of upstream's catalogs."""
  supercombo = custom.ModelManagerSP.Model(type='supercombo', artifact=custom.ModelManagerSP.Artifact(fileName=f'{ref}.pkl'))
  return custom.ModelManagerSP.ModelBundle(ref=ref, internalName=ref, displayName=f'{ref} (December 18, 2026)', runner='tinygrad',
                                           status='downloaded', minimumSelectorVersion=version, models=[supercombo])


# the car's own two picks (routes 1f7 and 1f8), beside JetlinkLink = 2 set by hand
SMALL, BIG = model('C1.1'), model('ADM')
CATALOG = {'qcom': [SMALL], 'chestnut': [BIG]}


class Case(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    # the adapter reads the setting as a file, by params.cc's rule for a PC; the store is this test's own
    self.link_file = Path(self.params.get_param_path(KEYS.link))
    self.assertEqual(jetlink_adapter._params_dir(), self.link_file.parent)

  def slot(self, source: str, bundle) -> None:
    key = helpers.ACTIVE_BUNDLE_KEYS[source]
    self.params.remove(key) if bundle is None else self.params.put(key, bundle.to_dict(), block=True)

  def by_hand(self, link: int) -> None:
    self.params.put(KEYS.link, link, block=True)

  def link(self) -> int:
    return self.params.get(KEYS.link, return_default=True)


class EndOfTick(BaseException):
  """Past main_thread's `except Exception`, which would hide it."""


class TestTheModelManager(Case):
  """One real tick of ModelManagerSP.main_thread."""

  def tick(self, chestnut: bool = False, catalog=None, download=None):
    failed = mock.Mock()
    state = {'deviceState': SimpleNamespace(chestnutPresent=chestnut)}
    sm = mock.MagicMock(**{'__getitem__.side_effect': state.__getitem__})
    with mock.patch.object(manager.messaging, 'PubMaster'), mock.patch.object(manager.messaging, 'SubMaster', return_value=sm), \
         mock.patch.object(ModelFetcher, 'get_bundles_for_source', lambda _, source: (catalog or CATALOG)[source]), \
         mock.patch.object(helpers, '_bundle_is_valid_locally', return_value=True), \
         mock.patch.object(helpers, 'chestnut_present', return_value=chestnut), \
         mock.patch.object(manager.ModelManagerSP, 'download', download or mock.Mock(side_effect=AssertionError('a download'))), \
         mock.patch.object(manager.Ratekeeper, 'keep_time', side_effect=EndOfTick), \
         mock.patch.object(manager.cloudlog, 'exception', failed):
      m = manager.ModelManagerSP()
      with self.assertRaises(EndOfTick):
        m.main_thread()
    self.assertEqual(failed.call_args_list, [])
    return m

  def test_the_link_follows_the_pick_whoever_changed_it(self):
    for what, change, link in (('the phone', lambda: self.slot('chestnut', None) or pick.pick(self.params, pick.PHONE), 2),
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

  def test_a_download_that_finishes_is_a_pick_in_the_same_tick(self):
    # the drive may start before the next one, which stops the manager
    pick.pick(self.params, pick.PHONE)
    self.params.put('ModelManager_DownloadRef', BIG.ref, block=True)
    self.tick(download=mock.Mock(side_effect=lambda bundle, path, source: self.slot(source, bundle)))
    self.assertEqual((pick.picked(self.params), self.link()), (None, 0))

  def test_nothing_of_upstreams_drops_the_phone_or_downloads_for_it(self):
    for small in (SMALL, None):
      for chestnut in (False, True):
        with self.subTest(small=small and small.ref, chestnut=chestnut):
          self.slot('qcom', small)
          pick.pick(self.params, pick.PHONE)
          m = self.tick(chestnut)
          self.assertEqual((pick.picked(self.params), self.link()), (pick.PHONE, 2))
          self.assertIsNone(self.params.get('ModelManager_DownloadRef'), 'a small model was fetched for the phone')
          # what this device runs, and the list the page takes for its small models, a chestnut there or not
          self.assertEqual(m.active_bundle and m.active_bundle.ref, small and small.ref)
          self.assertEqual([b.ref for b in m.available_models], [SMALL.ref])
    # control: a chestnut's model does need a custom small one beside it
    self.slot('chestnut', BIG)
    self.tick(download=mock.Mock())
    self.assertIsNotNone(self.params.get('ModelManager_DownloadRef') or None, 'control')

  def test_a_new_catalog_version_drops_models_and_not_the_phone(self):
    pick.pick(self.params, pick.PHONE)
    self.slot('qcom', SMALL)
    with mock.patch.object(helpers, 'REQUIRED_JSON_VERSION', helpers.REQUIRED_JSON_VERSION + 1):
      self.tick(catalog={'qcom': [], 'chestnut': []})
      self.assertIsNone(self.params.get(pick.ACTIVE_BUNDLE_KEYS['qcom']), 'control: an old model is dropped')
      self.assertEqual((pick.picked(self.params), self.link()), (pick.PHONE, 2))

  def test_the_modeld_that_runs_is_the_small_models(self):
    # with a chestnut on the port too: a runner neither modeld has would leave the drive without one
    for small, runner in ((SMALL, Runner.tinygrad), (None, Runner.stock)):
      with self.subTest(small=small and small.ref), mock.patch.object(helpers, 'chestnut_present', return_value=True):
        self.slot('qcom', small)
        pick.pick(self.params, pick.PHONE)
        self.assertEqual(helpers.get_active_model_runner(self.params, force_check=True), runner)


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
    # a rollback: its schema has no such runner, so its model manager resets the slot, and JetlinkLink is its setting again
    pick.pick(self.params, pick.PHONE)
    raw = self.params.get(pick.SLOT)
    self.assertEqual(raw['runner'], 'jetlink')
    with self.assertRaises(capnp.lib.capnp.KjException):
      custom.ModelManagerSP.ModelBundle(**{**raw, 'runner': 'a runner this build does not know'})
    self.assertEqual(self.link_file.read_bytes(), b'2')


class TestWhatIsOnTheCable(Case):
  """Review J5, on the car's own port: the RTL8156 that is always in it, its hubs, and the modem on the other controller."""

  def setUp(self):
    super().setUp()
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
        'get_active_bundle': helpers.get_active_bundle, '_find_driving_pkl': lambda bundle: bundle and bundle.models and bundle.ref}))
    return said

  def test_with_the_phone_picked_nothing_on_the_cable_is_a_chestnut(self):
    self.slot('qcom', SMALL)
    pick.pick(self.params, pick.PHONE)
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})   # the phone itself: no device of the comma's
    self.device('a600000', '4-1', '0bda', '8156', '00')
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})
    self.device('a600000', '4-2', 'add1', '0001', '00', usb.CHESTNUT_USB_PRODUCT)
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False}, 'the small model would have been loaded on it')

  def test_without_the_phone_the_adapter_is_no_chestnut_and_a_bare_cable_still_is(self):
    self.slot('qcom', SMALL)
    self.slot('chestnut', BIG)
    pick.follow(self.params)
    self.assertEqual(self.modelds_say(), {'modeld': True, 'modeld_v2': True}, "upstream's guess: a chestnut on its way")
    self.device('a600000', '4-1', '0bda', '8156', '00')
    self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})
    self.device('a600000', '4-2', 'add1', '0001', '00', usb.CHESTNUT_USB_PRODUCT)
    self.assertEqual(self.modelds_say(), {'modeld': True, 'modeld_v2': True}, 'a chestnut that is there is one')

  def test_a_usb_host_on_the_cable_is_no_chestnut(self):
    # a computer, or a phone that is not the pick: this device is the gadget then, so nothing enumerates here and only its own
    # controller says that somebody is on the cable
    self.slot('chestnut', BIG)
    state = self.sys / 'udc' / 'a600000.dwc3' / 'state'
    state.parent.mkdir(parents=True)
    for said, chestnut in (('not attached', True), ('suspended', False), ('configured', False)):
      with self.subTest(said):
        state.write_text(said + '\n')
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
