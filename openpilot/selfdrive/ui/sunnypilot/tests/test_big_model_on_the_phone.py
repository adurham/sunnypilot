"""
Models > Big Model with the phone in it (FORK.md row 148, review G40): the row that picks it, and the one place that says how
it is doing. The pages' own methods on a real Params store; the widgets around them are not built.
"""
from types import SimpleNamespace
from unittest import mock

import raylib_nb as rl
from jetlink.openpilot.status import Status

from openpilot.common.hardware import usb
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot import model_info
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import models as page
from openpilot.selfdrive.ui.sunnypilot.mici.layouts import models as mici
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS, pick
from openpilot.sunnypilot.jetlink_adapter.tests.test_pick import BIG, SMALL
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
    self.lists = {'qcom': [SMALL], 'chestnut': [BIG]}
    self.seen = False
    for target, name, value in ((ui_state, 'params', self.params), (ui_state, 'jetlink', None), (ui_state, 'started', False),
                                (ui_state, 'chestnut_present', False), (ui_state, 'chestnut_state', ChestnutState.DISCONNECTED),
                                (ui_state, 'received_since_started', lambda service: self.seen)):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)
    for module in (model_info, page, mici):
      p = mock.patch.object(module, 'bundles_for_source', lambda source: self.lists[source])
      p.start()
      self.addCleanup(p.stop)
    self.params.put(ACTIVE_BUNDLE_KEYS['qcom'], SMALL.to_dict(), block=True)
    self.page = object.__new__(page.ModelsLayout)

  def link(self) -> int:
    return self.params.get(KEYS.link, return_default=True)

  def listed(self, source: str) -> list[str]:
    return [node.ref for folder in self.page._source_folders(set(), source) for node in folder.nodes]

  def choose(self, ref: str, result=DialogResult.CONFIRM) -> None:
    self.page._selection_source = 'chestnut'
    self.page.model_dialog = SimpleNamespace(selection_ref=ref)
    self.page._on_model_selected(result)


class TestTheRow(Case):
  def test_the_phone_is_one_more_big_model_and_needs_no_model_list(self):
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, BIG.ref])
    self.assertEqual(self.listed('qcom'), ['Default', SMALL.ref])
    self.lists = {'qcom': [], 'chestnut': []}   # never online: upstream says there is nothing to pick
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE])
    self.assertEqual(self.listed('qcom'), [])
    names = [node.data['display_name'] for node in self.page._source_folders(set(), 'chestnut')[0].nodes]
    self.assertEqual(names[1], 'On the phone')

  def test_a_computer_is_listed_only_while_it_is_the_pick(self):
    pick.pick(self.params, pick.COMPUTER)
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, pick.COMPUTER, BIG.ref])
    self.assertEqual(self.page._slot_active_ref('chestnut'), pick.COMPUTER)
    self.choose(pick.PHONE)
    self.assertEqual(self.listed('chestnut'), ['Default', pick.PHONE, BIG.ref])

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

  def test_a_drive_does_not_start_on_a_chestnut_that_is_not_there(self):
    # the same rule as modeld's: what is on the cable was "Big model unavailable" at every drive with the adapter in the port
    sm = mock.MagicMock(frame=9, updated={'selfdriveState': False})
    sm.__getitem__.side_effect = lambda service: SimpleNamespace(chestnutPresent=False, enabled=False, mads=SimpleNamespace(enabled=False))
    for picked, taken, present in ((None, False, True), (None, True, False), (pick.PHONE, False, False), (pick.PHONE, True, False)):
      with self.subTest(picked=picked, taken=taken), mock.patch.multiple(
           ui_state, sm=sm, _started_prev=False, started=True, chestnut_compiled=True, usb_connected=True, _offroad_transition_callbacks=[],
           _engaged_prev=False), mock.patch.object(jetlink_adapter, '_port_taken', return_value=taken), \
           mock.patch.object(usb.Path, 'glob', return_value=[]):
        self.choose(picked or 'Default')
        ui_state._update_status()
        self.assertEqual(ui_state.chestnut_present, present)
