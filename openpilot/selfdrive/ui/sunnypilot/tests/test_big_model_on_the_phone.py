"""
Models > Big Model with the phone in it (FORK.md rows 148 and 232, review G40): the row that picks it, the models it can run, and
the one place that says how it is doing. And no chestnut on the screen that is not in the port. The pages' own methods on a real
Params store; the widgets around them are not built.
"""
import time
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import raylib_nb as rl
from jetlink.comma import gadget
from jetlink.openpilot.status import Status

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.modeld.helpers import chestnut_present
from openpilot.selfdrive.ui.sunnypilot import model_info
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import models as page
from openpilot.selfdrive.ui.sunnypilot.mici.layouts import models as mici
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS, pick
from openpilot.sunnypilot.jetlink_adapter.tests import test_chestnut_gate as gate
from openpilot.sunnypilot.jetlink_adapter.tests.test_pick import BIG, BIG_ONNX, IMPALA, INDEX, SMALL, SPRINGBOCK
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS
from openpilot.system.ui.widgets import DialogResult

GREEN, RED, GOLD = page.ON_COLOR, rl.RED, rl.GOLD


def status(**said) -> Status:
  """jetlink's snapshot: the phone's app connected and its model built, but for `said`."""
  return Status(**{'enabled': True, 'mode': 'ios', 'transport': 'iOS over USB', 'present': True, 'port': 'host', 'ready': True,
                   'reason': None, 'progress': None, 'model': 'x', 'default_model': 'x', **said})


class Case(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    self.lists = {'qcom': [SMALL], 'chestnut': [BIG, BIG_ONNX]}   # the first was never published as an ONNX, the second was
    self.seen = False
    gadget.write_record(Path(Paths.model_root()) / 'jetlink' / 'index.json', INDEX)
    for target, name, value in ((ui_state, 'params', self.params), (ui_state, 'jetlink', None), (ui_state, 'started', False),
                                (jetlink_adapter, '_hooks', None),
                                (ui_state, 'chestnut_present', False), (ui_state, 'chestnut_state', ChestnutState.DISCONNECTED),
                                (ui_state, 'received_since_started', lambda service: self.seen)):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)
    for module in (model_info, page):
      p = mock.patch.object(module, 'bundles_for_source', lambda source: self.lists[source])
      p.start()
      self.addCleanup(p.stop)
    self.params.put(ACTIVE_BUNDLE_KEYS['qcom'], SMALL.to_dict(), block=True)
    self.page = object.__new__(page.ModelsLayout)

  def link(self) -> int:
    return self.params.get(KEYS.link, return_default=True)

  def listed(self, source: str) -> list[str]:
    return [node.ref for folder in self.page._source_folders(set(), source) for node in folder.nodes]

  def runs(self, model: dict = IMPALA) -> None:
    """The phone picked, with a model."""
    pick.pick(self.params, pick.PHONE, jetlink_adapter.onnx_model(model['ref']))

  def choose(self, ref: str, result=DialogResult.CONFIRM) -> None:
    self.page._selection_source = 'chestnut'
    self.page.model_dialog = SimpleNamespace(selection_ref=ref)
    self.page._on_model_selected(result)


class TestTheRow(Case):
  def test_the_phone_is_one_more_big_model_and_needs_no_model_list(self):
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, BIG.ref, BIG_ONNX.ref])
    self.assertEqual(self.listed('qcom'), ['Default', SMALL.ref])
    self.lists = {'qcom': [], 'chestnut': []}   # never online: upstream says there is nothing to pick
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE])
    self.assertEqual(self.listed('qcom'), [])
    names = [node.data['display_name'] for node in self.page._source_folders(set(), 'chestnut')[0].nodes]
    self.assertEqual(names[1], 'On the phone')

  def test_a_computer_is_listed_only_while_it_is_the_pick(self):
    pick.pick(self.params, pick.COMPUTER)
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, pick.COMPUTER, BIG_ONNX.ref])
    self.assertEqual(self.page._slot_active_ref('chestnut'), pick.COMPUTER)
    pick.pick(self.params, pick.COMPUTER, jetlink_adapter.onnx_model(IMPALA['ref']))   # whichever model it runs
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, pick.COMPUTER, BIG_ONNX.ref])
    self.choose(pick.PHONE)
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, BIG_ONNX.ref])

  def test_with_the_phone_picked_the_list_is_what_it_can_run(self):
    self.runs()
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, BIG_ONNX.ref])
    self.assertEqual(self.listed('qcom'), ['Default', SMALL.ref])
    self.choose('Default')
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, BIG.ref, BIG_ONNX.ref], 'a chestnut runs either')
    # before this device has an index nobody can say: no model is offered that may not run
    (Path(Paths.model_root()) / 'jetlink' / 'index.json').unlink()
    jetlink_adapter._hooks = None
    pick.pick(self.params, pick.PHONE)
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE])

  def test_choosing_one_asks_the_model_manager_for_it_and_keeps_the_phone(self):
    # who picks it for the phone and downloads nothing (test_pick.TestAModelAskedFor)
    self.runs(SPRINGBOCK)
    self.choose(BIG_ONNX.ref)
    end = time.monotonic() + 5
    while self.params.get('ModelManager_DownloadRef') is None and time.monotonic() < end:
      time.sleep(0.01)   # the page writes it in the background
    self.assertEqual(self.params.get('ModelManager_DownloadRef'), BIG_ONNX.ref)
    self.assertEqual((pick.picked(self.params), self.link()), (pick.PHONE, 2))

  def test_the_dialog_opens_on_the_pick(self):
    for model, ref in ((IMPALA, BIG_ONNX.ref), (SPRINGBOCK, pick.PHONE)):   # the second is on no list of upstream's here
      with self.subTest(model['name']), mock.patch.object(page, 'TreeOptionDialog') as dialog, mock.patch.object(page.gui_app, 'push_widget'):
        self.runs(model)
        self.page._open_source_dialog('chestnut')
        self.assertEqual(dialog.call_args.args[2], ref)

  def test_choosing_it_turns_the_link_on_and_choosing_anything_else_off(self):
    self.choose(pick.PHONE, DialogResult.CANCEL)
    self.assertEqual(self.link(), 0)
    self.choose(pick.PHONE)
    self.assertEqual((self.page._slot_active_ref('chestnut'), self.link()), (pick.PHONE, 2))
    self.choose('Default')
    self.assertEqual((self.page._slot_active_ref('chestnut'), self.link()), ('Default', 0))

  def test_the_page_does_not_say_it_failed_until_the_params_thread_has_looked(self):
    with mock.patch.object(jetlink_adapter, 'status', return_value=status(present=False)):
      self.choose(pick.PHONE)
    self.assertEqual((model_info.link_state(), model_info.big_model_state()), ('absent', None))

  def test_a_big_model_still_downloading_does_not_take_its_place(self):
    for ref, left in ((BIG.ref, None), (SMALL.ref, SMALL.ref)):
      with self.subTest(ref):
        self.params.put('ModelManager_DownloadRef', ref, block=True)
        self.choose(pick.PHONE)
        self.assertEqual(self.params.get('ModelManager_DownloadRef'), left)

  def test_the_comma_fours_page_offers_it_too(self):
    BIG_ONNX.overrides = [{'key': 'folder', 'value': 'Deep RL'}]
    self.addCleanup(lambda: setattr(BIG_ONNX, 'overrides', []))

    class Button:
      def __init__(self, text, **_):
        self.text = text

      def set_click_callback(self, callback):
        self.click = callback

    m = object.__new__(mici.ModelsLayoutMici)
    shown = []   # what the page puts on the screen: a button that is only made picks nothing
    with mock.patch.object(mici, 'BigButton', Button), mock.patch.object(m, '_push_selection_view', shown.append, create=True), \
         mock.patch.object(m, '_pop_to_main', create=True):
      m._select_hardware('qcom')
      self.assertEqual([b.text for b in shown.pop()], [model_info.default_model_name('qcom').lower(), ''])   # '': the folder of SMALL
      m._select_hardware('chestnut')
      self.assertEqual([b.text for b in shown.pop()][2:], ['', 'deep rl'])
      self.runs()   # and with the phone picked, of the ones it can run
      m._select_hardware('chestnut')
      self.assertEqual([b.text for b in shown.pop()][1:], ['on the phone', 'deep rl'])
      m._select_folder('Deep RL')
      self.assertEqual([b.text for b in shown.pop()], [IMPALA['name'].lower()])
      self.choose('Default')
      self.lists = {'qcom': [], 'chestnut': []}
      m._select_hardware('chestnut')
      default, phone = shown.pop()
      self.assertEqual((default.text, phone.text), (model_info.default_model_name('chestnut').lower(), 'on the phone'))
      phone.click()
      self.assertEqual(self.link(), 2)
      default.click()
      self.assertEqual(self.link(), 0)


class TestHowItIsDoing(Case):
  """One story in one place: the words, the colors and which model is said to drive, for everything the link can be doing."""

  def show(self, started=False, seen=False, **said):
    ui_state.jetlink, ui_state.started, self.seen = status(**said), started, seen
    segments = self.page._slot_segments()
    # (label, _), (name, color), the bar, (label, _), (name, color)
    small, big = segments[1], segments[4]
    self.assertEqual((small[0], big[0]), (f'● {SMALL.internalName}', '● On the phone'))
    return self.page._status_note(), small[1], big[1], model_info.big_model_state(), model_info.carrying_model()[0]

  def setUp(self):
    super().setUp()
    self.choose(pick.PHONE)

  def test_a_load_that_failed_is_said_in_upstreams_words(self):
    note, small, big, state, carries = self.show(started=True, seen=True)
    self.assertEqual(note, 'Big model unavailable, C1.1 is driving until the next drive.')
    self.assertEqual((small, big, state, carries), (GREEN, RED, 'failed', 'qcom'))

  def test_every_other_state(self):
    plain = rl.LIGHTGRAY
    for said, words, small, big, state, carries in (
      ({'started': True}, 'C1.1 drives until the big model is ready.', GREEN, GOLD, 'loading', 'qcom'),
      ({'started': True, 'seen': True, 'running': 'ready'}, 'It takes over by itself once the two models agree.', GREEN, plain, None, 'qcom'),
      ({'started': True, 'seen': True, 'running': 'running', 'active': True}, 'If it fails, C1.1 takes over.', plain, GREEN, None, 'chestnut'),
      ({'started': True, 'seen': True, 'running': 'joining', 'shadow': True}, 'USB Ethernet adapter', GREEN, plain, None, 'qcom'),
      ({'present': False}, 'Nothing is connected to run the big model. C1.1 drives until it is.', GREEN, plain, None, 'qcom'),
      ({}, 'C1.1 drives until then.', GREEN, plain, None, 'qcom'),
      ({'reason': 'no warp built for this camera'}, 'Big model unavailable, C1.1', GREEN, RED, 'failed', 'qcom'),
    ):
      with self.subTest(**said):
        got = self.show(**said)
        self.assertIn(words, got[0])
        self.assertEqual(got[1:], (small, big, state, carries))

  def test_a_model_of_the_phones_says_so(self):
    # once the pick names one, its name is what the page has, and it is not on this device
    self.runs()
    ui_state.jetlink, ui_state.started, self.seen = status(running='running', active=True), True, True
    self.assertEqual(self.page._slot_segments()[4], ('● IM', GREEN, None, None))
    self.assertEqual(model_info.carrying_model(), ('chestnut', 'IM', f"{IMPALA['name']}, on the phone"))
    self.assertEqual(model_info.model_info(), ('chestnut', f"{IMPALA['name']}, on the phone", SMALL.displayName))
    self.assertEqual(mici._model_info(), (f"{IMPALA['name']}, on the phone".lower(), 'small model', SMALL.displayName.lower()))
    # the same model on a chestnut is upstream's, by its own name
    self.params.put(ACTIVE_BUNDLE_KEYS['chestnut'], pick.for_chestnut(BIG_ONNX.to_dict()), block=True)
    self.assertEqual(model_info.picked_names('chestnut'), ('IM', IMPALA['name']))
    self.assertEqual(model_info.picked_names('qcom'), (SMALL.internalName, SMALL.displayName))

  def test_a_model_on_its_way_says_how_far(self):
    for code, words in (('downloading', 'Downloading the big model: 120 of 730 MB.'),
                        ('upload', 'Sending the big model to the phone: 120 of 730 MB.'),
                        ('download', 'The phone is downloading the big model: 120 of 730 MB.')):
      with self.subTest(code):
        moving = {'stage': 'x', 'code': code, 'args': {'got_mb': 120, 'total_mb': 730}}
        note = self.show(progress=moving)[0]
        self.assertTrue(note.endswith(f'C1.1 drives until then. {words}'), note)
        self.assertNotIn('MB', self.show(progress=moving, started=True, seen=True, running='ready')[0], "the last run's line, which nobody clears")
    for progress in (None, {}, {'code': 'downloading'}, {'code': 'downloading', 'args': None}, {'code': 'build', 'args': {'eta_s': 7}},
                     {'code': 'engine_ready'}):
      with self.subTest(progress=progress):
        self.assertTrue(self.show(progress=progress)[0].endswith('C1.1 drives until then.'))

  def test_the_small_models_name_is_the_pick_or_its_default(self):
    self.params.remove(ACTIVE_BUNDLE_KEYS['qcom'])
    ui_state.started, self.seen = True, True
    ui_state.jetlink = None   # jetlink cannot be used on this build
    self.assertEqual(self.page._status_note(), f"Big model unavailable, {model_info.default_model_name('qcom')} is driving until the next drive.")

  def test_a_chestnut_on_the_port_does_not_change_who_drives(self):
    ui_state.chestnut_present, ui_state.chestnut_state = True, ChestnutState.ACTIVE
    note, small, _, state, carries = self.show(started=True, seen=True, enabled=False)
    self.assertEqual((small, state, carries), (GREEN, 'failed', 'qcom'))
    self.assertIn('Big model unavailable, C1.1', note)

  def test_without_the_phone_the_page_is_upstreams(self):
    self.choose('Default')
    ui_state.jetlink = None
    self.assertIsNone(model_info.link_state())
    self.assertEqual((self.page._status_note(), model_info.big_model_state(), model_info.carrying_model()[0]), ('', None, 'qcom'))
    ui_state.chestnut_present, ui_state.chestnut_state = True, ChestnutState.FAILED
    self.assertEqual(model_info.big_model_state(), 'failed')
    self.assertEqual(self.page._status_note(), f"Big model unavailable, {model_info.default_model_name('qcom')} is driving until the next drive.")

  def test_the_comma_fours_page_says_it_too(self):
    self.show(started=True, seen=True)
    self.assertEqual(mici._model_info(), (SMALL.displayName.lower(), 'big model', 'unavailable'))
    self.show(started=True, seen=True, running='running', active=True)
    self.assertEqual(mici._model_info(), ('on the phone', 'small model', SMALL.displayName.lower()))


class TestTheUisState(Case):
  def test_the_links_status_is_read_only_while_it_is_on(self):
    # off the frame loop, in the params thread, and never with the link off: it is files, a dozen of them
    with mock.patch.object(jetlink_adapter, 'status', return_value='the snapshot') as read, \
         mock.patch.object(ui_state, 'screensaver_enabled', False):
      type(ui_state).update_params(ui_state)
      self.assertIsNone(ui_state.jetlink)
      read.assert_not_called()
      pick.pick(self.params, pick.PHONE)
      type(ui_state).update_params(ui_state)
      self.assertEqual(ui_state.jetlink, 'the snapshot')
      self.choose('Default')
      type(ui_state).update_params(ui_state)
      self.assertIsNone(ui_state.jetlink)
      read.assert_called_once()



class TestNoChestnutThatIsNotThere(gate.Table):
  """The UI's half of test_chestnut_gate's table: for every pick and everything that can be in the port, what the icons are drawn from
  (ui_state.chestnut_state) and what the Models page says. It was "loading", then "Big model unavailable", at every drive that started
  with a cable in; the files of the models are on disk here too."""

  def setUp(self):
    super().setUp()
    self.seen, self.started = False, False
    messages = {'selfdriveState': SimpleNamespace(enabled=False), 'selfdriveStateSP': SimpleNamespace(mads=SimpleNamespace(enabled=False)),
                'modelV2': SimpleNamespace(big=False)}   # the small model's, whatever happens here
    self.sm = mock.MagicMock(frame=9, updated={'selfdriveState': False}, alive={'modelV2': True})
    self.sm.__getitem__.side_effect = lambda service: messages.get(service) or SimpleNamespace(chestnutPresent=chestnut_present())
    p = mock.patch.multiple(ui_state, params=self.params, sm=self.sm, jetlink=None, started=False, _started_prev=False, _engaged_prev=False,
                            _offroad_transition_callbacks=[], chestnut_present=False, chestnut_compiled=False, chestnut_alert=False,
                            chestnut_active=None, chestnut_loading=False, usb_connected=False, chestnut_state=ChestnutState.DISCONNECTED,
                            received_since_started=lambda service: self.seen, screensaver_enabled=False)
    p.start()
    self.addCleanup(p.stop)

  def look(self) -> None:
    """The params thread's, as every 5 s."""
    ui_state.usb_connected = False
    type(ui_state).update_params(ui_state)

  def frame(self, started: bool, seen: bool) -> ChestnutState:
    ui_state.started, self.seen = started, seen
    ui_state._update_status()
    ui_state._update_chestnut_state()
    return ui_state.chestnut_state

  def test_every_pick_on_every_cable(self):
    for picked in gate.PICKS:
      self.hold(picked)
      for cable in gate.CABLES:
        with self.subTest(picked, cable=cable):
          self.plug(cable)
          self.look()
          parked, starting, driving = self.frame(False, False), self.frame(True, False), self.frame(True, True)
          if not gate.is_one(picked, cable):
            self.assertEqual((starting, driving), (ChestnutState.DISCONNECTED,) * 2)
            self.assertFalse(ui_state.chestnut_present)
            if gate.CABLES[cable] != gate.YES:
              self.assertEqual(parked, ChestnutState.DISCONNECTED)
          else:
            self.assertTrue(ui_state.chestnut_present, 'control: a chestnut that is there, or was picked, is shown')
            self.assertNotEqual(starting, ChestnutState.DISCONNECTED)

  def test_the_page_says_nothing_of_one_either(self):
    # what the car showed: the phone turned off on it, a boot, and a cable in the port
    self.hold('Default, and a boot: upstream copies the small model there')
    for cable in gate.CABLES:
      if gate.CABLES[cable] != gate.YES:
        with self.subTest(cable):
          self.plug(cable)
          self.look()
          self.frame(True, False)
          for seen in (False, True):
            self.frame(True, seen)
            self.assertIsNone(model_info.big_model_state())
            self.assertEqual(model_info.carrying_model()[0], 'qcom')
            self.assertEqual(object.__new__(page.ModelsLayout)._status_note(), '')

  def test_a_small_model_is_no_big_one(self):
    # upstream counts the active slot's, which is the small model's with no chestnut in the port, and never takes it back
    self.slot('qcom', SMALL)
    self.slot('chestnut', None)
    self.look()
    self.assertFalse(ui_state.chestnut_compiled)
    for bundle, there in ((BIG, True), (None, False)):
      self.slot('chestnut', bundle)
      self.look()
      self.assertEqual(ui_state.chestnut_compiled, there)

  def test_a_chestnut_beside_the_phone_has_nothing_wrong_with_it(self):
    self.hold('on the phone, naming its model')
    self.plug('a chestnut')
    self.look()
    self.assertEqual((self.frame(False, False), self.frame(True, True)), (ChestnutState.READY, ChestnutState.DISCONNECTED))
