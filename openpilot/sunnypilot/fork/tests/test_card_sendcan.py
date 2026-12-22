"""card.py hands the panda exactly the frames the car layer built: nothing filters, reorders or rewrites them in between.

Every CAN frame this car sends goes CarInterface.apply -> can_list_to_can_capnp -> 'sendcan'. The test
test_no_send_filter_between_apply_and_sendcan lived in test_fca11_shadow_hook.py and was deleted with Shadow mode (sync-cons S2
drop 3/5) although it guards live code. Restored for the 7875c7bb3a sync, which edits these very lines: upstream passes the
capnp CC_SP straight on (convert_carControlSP is gone)."""
import ast
import re
import types
import unittest
from pathlib import Path
from unittest import mock

from openpilot.selfdrive.car import card

CARD = Path(card.__file__)
FRAMES = [(0x38D, b"\x01\x02\x03\x04\x05\x06\x07\x08", 0), (0x700, b"\x00" * 6, 0), (0x340, b"\xff" * 8, 0), (0x38D, b"\x00" * 8, 2)]


class TestCardWiring(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.src = CARD.read_text(encoding="utf-8")

  def test_no_send_filter_between_apply_and_sendcan(self):
    """nothing may rewrite can_sends between CI.apply and the publish"""
    m = re.search(r"self\.CI\.apply\(CC, CC_SP, now_nanos\)\n(.*?)self\.pm\.send\('sendcan'", self.src, re.S)
    self.assertIsNotNone(m)
    self.assertNotIn("can_sends", m.group(1))
    # apply's result is the only value the name ever holds, and the publish is its only reader
    names = [n for n in ast.walk(ast.parse(self.src)) if isinstance(n, ast.Name) and n.id == "can_sends"]
    self.assertEqual(["Store", "Load"], [type(n.ctx).__name__ for n in sorted(names, key=lambda n: (n.lineno, n.col_offset))])


class TestPublishedFrames(unittest.TestCase):
  def test_the_frames_the_car_layer_built_are_the_frames_published(self):
    """the real Car.controls_update on a stand-in card: what reaches the capnp encoder, and what reaches the socket"""
    applied, encoded, sent = list(FRAMES), [], []

    def encode(msgs, msgtype="can", valid=True):
      encoded.append((list(msgs), msgtype, valid))
      return b"encoded"

    me = types.SimpleNamespace(
      initialized_prev=True, CI=types.SimpleNamespace(apply=lambda cc, cc_sp, now: ("actuators", applied)),
      sm=types.SimpleNamespace(all_alive=lambda services: True), pm=types.SimpleNamespace(send=lambda s, d: sent.append((s, d))))
    with mock.patch.object(card, "can_list_to_can_capnp", encode):
      card.Car.controls_update(me, types.SimpleNamespace(canValid=True), "CC", "CC_SP")
    self.assertEqual([(FRAMES, "sendcan", True)], encoded)   # same frames, same order, same bytes, once
    self.assertEqual([("sendcan", b"encoded")], sent)
    self.assertEqual("actuators", me.last_actuators_output)


if __name__ == "__main__":
  unittest.main()
