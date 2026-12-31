"""
A big model's file on disk and a cable in the port are no chestnut (FORK.md row 232).

modeld loads the big model on a chestnut when there is one, and until 2026-12-31 a cable with nothing enumerated on it was taken for
one on its way as soon as the picked model's file was on disk. It is on this car, a chestnut's model picked before the phone was, and
with this device the store the phone's models come from there will be more: ten seconds of waiting, an onroad cycle, ten more and
"Big Model Failed", with the phone's own cable. So now there is one when a chestnut's USB id is on the port, or when the big model
was picked to run on one; and never with the model picked to run on the phone.

Here every pick this device can hold against everything that can be in its port, the files of the models on disk throughout: each
modeld's own line for it, over modeld_v2's own look for the file. The UI's half of the same table is in
selfdrive/ui/sunnypilot/tests/test_big_model_on_the_phone.py, which needs a display.
"""
import shutil
import unittest

from openpilot.common.hardware import usb
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import pick
from openpilot.sunnypilot.jetlink_adapter.tests.test_pick import BIG, IMPALA, SENTINEL, SMALL, TheCable, of_modeld_v2
from openpilot.sunnypilot.models import helpers

# what the Big Model slot can hold, by JetlinkLink: a pick, and whether that names the phone, a chestnut or neither
PHONE, CHESTNUT, NEITHER = 'the phone', 'a chestnut', 'neither'
PICKS = {
  'on the phone, naming its model': PHONE,
  'on the phone, naming none': PHONE,
  'on the phone, the setting a tick behind': PHONE,
  'the link on by hand, over a model of before': PHONE,
  "a chestnut's model of before the phone": NEITHER,
  'Default, and a boot: upstream copies the small model there': NEITHER,
  'Default': NEITHER,
  "a chestnut's model, picked to run on one": CHESTNUT,
}
# what can be in the port, and whether that is a chestnut: no, yes, or nothing that says (a bare cable)
NO, YES, BARE = 'no', 'yes', 'bare'
CABLES = {
  'nothing': NO,
  "the phone's cable before the phone has enumerated this device": BARE,
  "the phone's cable": NO,
  'the USB Ethernet adapter before it has enumerated': BARE,
  'the USB Ethernet adapter': NO,
  'a chestnut before it has enumerated': BARE,
  'a chestnut in its ROM': YES,
  'a chestnut': YES,
}


def is_one(picked: str, cable: str) -> bool:
  """The rule. A bare cable is the only thing a pick can turn into a chestnut, and the phone the only one that turns a chestnut into none."""
  kind, there = PICKS[picked], CABLES[cable]
  return kind != PHONE and (there == YES or (there == BARE and kind == CHESTNUT))


class Table(TheCable):
  """`hold` a pick and `plug` something in, by their names above."""

  def hold(self, picked: str) -> None:
    self.index_here()
    self.slot('qcom', SMALL)
    self.slot('chestnut', None)
    self.by_hand(0)
    if picked == 'on the phone, naming its model':
      pick.pick(self.params, pick.PHONE, jetlink_adapter.onnx_model(IMPALA['ref']))
    elif picked == 'on the phone, naming none':
      self.params.put(pick.SLOT, SENTINEL, block=True)
      self.by_hand(2)
    elif picked == 'on the phone, the setting a tick behind':
      pick.pick(self.params, pick.PHONE, jetlink_adapter.onnx_model(IMPALA['ref']))
      self.by_hand(0)
    elif picked == 'the link on by hand, over a model of before':
      self.slot('chestnut', BIG)
      self.by_hand(2)
    elif picked == "a chestnut's model of before the phone":
      self.slot('chestnut', BIG)
    elif picked == 'Default, and a boot: upstream copies the small model there':
      self.slot('chestnut', SMALL)
    elif picked == "a chestnut's model, picked to run on one":
      self.params.put(pick.SLOT, pick.for_chestnut(BIG.to_dict()), block=True)
    else:
      self.assertEqual(picked, 'Default')

  def plug(self, cable: str) -> None:
    self.assertIn(cable, CABLES)
    (self.sys / 'bus' / '4-1').unlink(missing_ok=True)
    shutil.rmtree(self.sys / 'devices' / 'a600000.ssusb' / 'a600000.dwc3' / '4-1', ignore_errors=True)
    (self.sys / 'cc').write_text('0\n' if cable == 'nothing' else '1\n')
    self.usb_host('configured' if cable == "the phone's cable" else 'not attached')
    enumerated = {'the USB Ethernet adapter': ('0bda', '8156', '00', 'USB 10/100/1G/2.5G LAN'),
                  'a chestnut in its ROM': ('174c', '2464', '00', 'AS2364'), 'a chestnut': ('add1', '0001', '00', usb.CHESTNUT_USB_PRODUCT)}
    if cable in enumerated:
      self.device('a600000', '4-1', *enumerated[cable])


class TestTheGate(Table):
  def test_every_pick_on_every_cable(self):
    for picked in PICKS:
      self.hold(picked)
      for cable in CABLES:
        with self.subTest(picked, cable=cable):
          self.plug(cable)
          want = is_one(picked, cable)
          # stock modeld has no compiled big model in this fork (chestnut_compiled), so its line is asked as if it had. modeld_v2's needs
          # the picked model's file as well, which only an empty slot has not
          self.assertEqual(self.modelds_say(), {'modeld': want, 'modeld_v2': want and picked != 'Default'})

  def test_the_file_is_there_whenever_the_table_says_no(self):
    # control: it is the gate that says no, not a missing file
    find = of_modeld_v2('_pkl_exists', '_find_driving_pkl')['_find_driving_pkl']
    for picked in PICKS:
      with self.subTest(picked):
        self.hold(picked)
        self.assertEqual(find(helpers.get_active_bundle(self.params, chestnut=True)) is not None, picked not in (
          'Default', 'on the phone, the setting a tick behind'))

  def test_the_car_as_it_is(self):
    # 2026-12-31: 794 MB of a chestnut's model on disk, the phone picked with no word of which model, and the adapter in the port
    self.hold('on the phone, naming none')
    for cable in ('the USB Ethernet adapter before it has enumerated', 'the USB Ethernet adapter', "the phone's cable"):
      with self.subTest(cable):
        self.plug(cable)
        self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})
    # and with the phone turned off on it: Default, a boot, and the same port
    self.hold('Default, and a boot: upstream copies the small model there')
    for cable in ('the USB Ethernet adapter before it has enumerated', 'the USB Ethernet adapter', "the phone's cable"):
      with self.subTest(cable, picked='Default'):
        self.plug(cable)
        self.assertEqual(self.modelds_say(), {'modeld': False, 'modeld_v2': False})

  def test_a_pick_that_does_not_read_is_no_reason_for_a_chestnut(self):
    self.plug('a chestnut before it has enumerated')
    slot = self.link_file.parent / pick.SLOT
    for raw in (b'', b'{', b'[]', b'7', b'null', b'{"overrides": 7}', b'{"overrides": [{"key": "target"}]}'):
      with self.subTest(raw=raw):
        slot.write_bytes(raw)
        self.assertFalse(jetlink_adapter.chestnut_fitted(False, True))
    slot.unlink()
    slot.mkdir()
    self.assertFalse(jetlink_adapter.chestnut_fitted(False, True))


if __name__ == '__main__':
  unittest.main()
