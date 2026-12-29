"""
Derived from zoompilot's jetlink_adapter tests (Copyright (c) 2026-, Zeph Leggett, MIT License).

The adapter against this fork: jetlink tests its side against a fake and installs no openpilot, so whatever jetlink
relies on of this fork is pinned here, where a sync that moves it fails. Pure Python: no native params library.
"""
import ast
import json
import os
import re
import shutil
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np
import jetlink.openpilot as jl
from jetlink.comma import port
from jetlink.openpilot.interface import OwnerConfig, load_adapter
from jetlink.openpilot.testing import check_adapter

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS

OPENPILOT = Path(__file__).resolve().parents[3]  # .../openpilot
Adapter = jetlink_adapter._adapter_class()
# what the resident owner must never import: swaglog pulls numpy, capnp and zmq in to publish a log line and costs
# 28 MB, and params imports swaglog. Measured on the comma: the owner is 10 MB, the daemon that imported the world
# was 47.5 MB
HEAVY = ('numpy', 'capnp', 'zmq', 'cereal', 'msgq', 'tinygrad', 'openpilot.cereal', 'openpilot.common.params',
         'openpilot.common.swaglog')


class TestTheInterface(unittest.TestCase):
  def test_it_is_jetlinks_adapter_module(self):
    # every side of the interface, a top level of the standard library, and an owner_config() that imports nothing
    # heavy: everything the owner imports runs for the whole drive
    self.assertEqual(check_adapter(jetlink_adapter, heavy=HEAVY), [])

  def test_the_api_and_the_setting_are_jetlinks(self):
    self.assertEqual(jetlink_adapter.API, jl.API)
    self.assertEqual(jetlink_adapter.MODES, jl.MODES)

  def test_it_is_an_adapter_module(self):
    self.assertIsInstance(load_adapter(jetlink_adapter.__name__), Adapter)
    config = jetlink_adapter.owner_config()
    self.assertIsInstance(config, OwnerConfig)
    self.assertEqual(config.adapter, jetlink_adapter.__name__)
    self.assertEqual(config.keys, Adapter().keys)


class TestParams(unittest.TestCase):
  def test_the_directory_follows_params_root_and_the_prefix(self):
    with tempfile.TemporaryDirectory() as root:
      for prefix in ('d', 'bench'):
        with mock.patch.dict('os.environ', {'PARAMS_ROOT': root, 'OPENPILOT_PREFIX': prefix}):
          self.assertEqual(jetlink_adapter._params_dir(), Path(root) / prefix)
          self.assertEqual(Adapter().params_dir(), Path(root) / prefix)

  def test_the_link_setting_is_off_unless_set(self):
    with tempfile.TemporaryDirectory() as root, mock.patch.dict('os.environ', {'PARAMS_ROOT': root, 'OPENPILOT_PREFIX': 'd'}):
      link = Path(root) / 'd' / KEYS.link
      self.assertFalse(jetlink_adapter.link_on())   # no file: the default
      link.parent.mkdir()
      for text, on in (('0', False), ('', False), ('junk', False), ('1', True), ('2', True), ('3', False)):
        link.write_text(text)
        self.assertEqual(jetlink_adapter.link_on(), on, text)

  def test_every_key_is_declared_in_params_keys_h_with_its_type_and_default_off(self):
    header = (OPENPILOT / 'common' / 'params_keys.h').read_text()
    declared = {m.group(1): (m.group(2), m.group(3)) for m in
                re.finditer(r'\{"(\w+)",\s*\{([^,}]+),\s*(\w+)', header)}
    want = {KEYS.link: ('PERSISTENT | BACKUP', 'INT'), KEYS.progress: ('CLEAR_ON_MANAGER_START', 'JSON'),
            KEYS.spec: ('PERSISTENT', 'JSON'), KEYS.charge_phone: ('PERSISTENT', 'BOOL'),
            'Offroad_JetlinkUnavailable': ('CLEAR_ON_MANAGER_START', 'JSON')}
    for key, (flags, kind) in want.items():
      self.assertIn(key, declared, key)
      self.assertEqual((declared[key][0].strip(), declared[key][1]), (flags, kind), key)
    # the setting defaults to 0 (off) and the phone does not charge by default
    self.assertIn('{"JetlinkLink", {PERSISTENT | BACKUP, INT, "0"}}', header)
    self.assertIn('{"JetlinkChargePhone", {PERSISTENT, BOOL, "0"}}', header)

  def test_the_offroad_alert_exists_and_takes_the_reason(self):
    alerts = json.loads((OPENPILOT / 'selfdrive' / 'selfdrived' / 'alerts_offroad.json').read_text())
    self.assertEqual(alerts['Offroad_JetlinkUnavailable']['text'], 'Jetlink unavailable: %1')


class TestTheDevice(unittest.TestCase):
  def test_in_control_is_enabled_or_mads_enabled(self):
    def sm(enabled, mads):
      return {'carControl': SimpleNamespace(enabled=enabled), 'carControlSP': SimpleNamespace(mads=SimpleNamespace(enabled=mads))}
    op = Adapter()
    self.assertEqual([op.engaged(sm(e, m)) for e, m in ((False, False), (True, False), (False, True), (True, True))],
                     [False, True, True, True])
    self.assertIn('carControlSP', Adapter.IN_CONTROL_SERVICES)

  def test_the_chestnut_ids_are_the_hardware_modules(self):
    from openpilot.common.hardware.usb import CHESTNUT_ROM_USB_IDS, CHESTNUT_USB_IDS
    self.assertEqual(Adapter.CHESTNUT_IDS, frozenset(CHESTNUT_USB_IDS + CHESTNUT_ROM_USB_IDS))

  def test_a_cable_is_a_chestnut_guess_only_while_jetlink_is_off(self):
    with mock.patch.object(jetlink_adapter, 'link_on', return_value=False):
      self.assertTrue(jetlink_adapter.chestnut_cable(True))
      self.assertFalse(jetlink_adapter.chestnut_cable(False))
    with mock.patch.object(jetlink_adapter, 'link_on', return_value=True):
      self.assertFalse(jetlink_adapter.chestnut_cable(True))   # a Jetson or an iPhone on the port, not a chestnut

  def test_blendful_rides_on_the_stock_action(self):
    stock_calls = []

    def stock(model_output, prev_action, lat_t, long_t, v_ego):
      stock_calls.append(v_ego)
      return SimpleNamespace(desiredCurvature=0.01)

    action = jetlink_adapter._with_blendful(stock, 0.3)
    self.assertAlmostEqual(action({}, None, 0., 0., 10.).desiredCurvature, 0.01)                       # no callback: stock
    self.assertAlmostEqual(action({}, None, 0., 0., 10., lambda c: 0.002).desiredCurvature, 0.012)    # corrected
    self.assertAlmostEqual(action({}, None, 0., 0., 0.1, lambda c: 0.002).desiredCurvature, 0.01)      # at a stop: not
    self.assertEqual(len(stock_calls), 3)


class TestAUsbEvent(unittest.TestCase):
  """Jetlink's chestnut test runs on selfdrived's 100 Hz loop, hardwared's publish thread and manager's loop. The kernel
  holds a hub's lock while it handles a plug, an unplug or a drop there, and a read of that hub's `product` waits for the
  lock: route 000001c5 seg 15 (2026-12-01), selfdrived stopped for 348 ms while engaged. Here a FIFO nobody writes stands
  in for the locked file, so a caller that reads it never comes back."""
  WAIT = 2.0  # s; a walk of ids takes well under 1 ms

  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.usb = Path(tmp.name) / 'usb'
    self.device('usb1', '1d6b', '0002', 'xHCI Host Controller')
    self.device('4-1', '0bda', '8156', 'USB 10/100/1G/2.5G LAN')   # the adapter that is always in the car's port
    self.device('usb4', '1d6b', '0003')                             # its hub, handling the event
    params = Path(tmp.name) / 'params'
    (params / 'd').mkdir(parents=True)
    (params / 'd' / KEYS.link).write_text('2')                      # the car's setting
    for p in (mock.patch.dict('os.environ', {'PARAMS_ROOT': str(params), 'OPENPILOT_PREFIX': 'd'}),
              mock.patch.object(port, 'USB_DEVICES', self.usb),
              # modeld's own test, so that a way back to it fails here
              mock.patch('openpilot.selfdrive.modeld.helpers.USB_DEVICES_PATH', self.usb)):
      p.start()
      self.addCleanup(p.stop)
    self.fresh_process()
    self.addCleanup(setattr, jetlink_adapter, '_hooks', None)

  def device(self, name, vendor, product_id, product=None):
    d = self.usb / name
    d.mkdir(parents=True)
    (d / 'idVendor').write_text(vendor + '\n')
    (d / 'idProduct').write_text(product_id + '\n')
    if product is None:
      os.mkfifo(d / 'product')
    else:
      (d / 'product').write_text(product + '\n')

  @staticmethod
  def fresh_process():
    jetlink_adapter._hooks = None   # and with it the 2 s cache of the last walk

  def comes_back(self, call):
    done = []
    caller = threading.Thread(target=lambda: done.append(call()), daemon=True)
    caller.start()
    caller.join(self.WAIT)
    stuck = caller.is_alive()
    if stuck:   # end the "event", so the thread can go
      with open(self.usb / 'usb4' / 'product', 'w') as f:
        f.write('xHCI Host Controller\n')
      caller.join(self.WAIT)
    return not stuck

  def test_no_loop_waits_for_it(self):
    asked = []
    walk = Adapter.chestnut_present

    def spy(op):
      asked.append(1)
      return walk(op)

    callers = {'selfdrived': lambda: jetlink_adapter.swap_events(0.01).update(True, False, True),
               'hardwared': jetlink_adapter.reason,
               'manager': lambda: jetlink_adapter.should_run(True, None, None)}
    with mock.patch.object(Adapter, 'chestnut_present', spy):
      for name, call in callers.items():
        with self.subTest(name):
          self.fresh_process()
          asked.clear()
          self.assertTrue(self.comes_back(call), f"{name} waits for the USB event")
          self.assertTrue(asked, "control: this call did look for a chestnut")

  def test_a_chestnut_is_known_by_its_ids_and_keeps_the_link_off(self):
    self.assertTrue(self.comes_back(Adapter().chestnut_present))
    self.assertFalse(Adapter().chestnut_present())            # the adapter and the hubs are no chestnut
    self.assertTrue(jetlink_adapter.should_run(True, None, None))
    for n, (vendor, product_id) in enumerate(sorted(Adapter.CHESTNUT_IDS)):   # running, and in its ROM
      with self.subTest(f'{vendor:04x}:{product_id:04x}'):
        self.device(f'2-{n}', f'{vendor:04x}', f'{product_id:04x}')           # its `product` is locked too: never read
        self.assertTrue(Adapter().chestnut_present())
        self.fresh_process()
        self.assertFalse(jetlink_adapter.should_run(True, None, None))
        shutil.rmtree(self.usb / f'2-{n}')
        self.assertFalse(Adapter().chestnut_present())        # gone again


class TestTheActionRule(unittest.TestCase):
  """A swap to the Jetlink model must not be a step in what is commanded: in modeld_v2 the joining model's action is
  held to modeld_v2's own ModelState.get_action_from_model, read from its source (importing it costs tinygrad)."""

  @staticmethod
  def v2_method():
    from collections.abc import Callable
    from openpilot.cereal import log
    from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value
    from openpilot.sunnypilot.modeld_v2.constants import Plan
    from openpilot.sunnypilot.modeld_v2.fill_model_msg import get_curvature_from_output
    tree = ast.parse((OPENPILOT / 'sunnypilot' / 'modeld_v2' / 'modeld.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ModelState')
    fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'get_action_from_model')
    ns = {'np': np, 'log': log, 'Callable': Callable, 'Plan': Plan, 'get_accel_from_plan': get_accel_from_plan,
          'smooth_value': smooth_value, 'get_curvature_from_output': get_curvature_from_output}
    exec(compile(ast.Module([fn], []), 'modeld_v2.ModelState.get_action_from_model', 'exec'), ns)
    return ns['get_action_from_model']

  def outputs(self):
    rng = np.random.default_rng(7)
    yield {'action': np.array([[0.12, -0.6]])}
    yield {'action': np.array([[-0.3, 0.4]])}
    yield {'plan': rng.normal(size=(1, 33, 15)).astype(np.float32)}

  def test_it_is_modeld_v2s_action_at_every_speed(self):
    from openpilot.cereal import log
    from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
    method = self.v2_method()
    with mock.patch.object(jetlink_adapter, '_smoothing', return_value=(0.0, 0.3, 0.3)):
      ours = jetlink_adapter._fork_action_function()
    # modeld_v2's ModelState as the loop holds the joining model to: the stock smoothing a joining model reports
    shim = SimpleNamespace(constants=ModelConstants, PLANPLUS_CONTROL=1.0, mlsim=False, generation=12,
                           LAT_SMOOTH_SECONDS=0.0, LONG_SMOOTH_SECONDS=0.3, MIN_LAT_CONTROL_SPEED=0.3)
    prev = log.ModelDataV2.Action(desiredCurvature=0.02, desiredAcceleration=0.1)
    compared = 0
    for out in self.outputs():
      for v_ego in (0.0, 0.2, 0.3, 0.5, 1.0, 1.5, 2.5, 4.0, 10.0, 30.0):
        for blendful in (None, lambda c: 0.002 * np.sign(c)):
          want = method(shim, out, prev, 0.3, 0.4, v_ego, blendful)
          got = ours(out, prev, 0.3, 0.4, v_ego, blendful)
          self.assertAlmostEqual(got.desiredCurvature, want.desiredCurvature, 9, (v_ego, out.keys()))
          self.assertAlmostEqual(got.desiredAcceleration, want.desiredAcceleration, 9, (v_ego, out.keys()))
          self.assertEqual(got.shouldStop, want.shouldStop, (v_ego, out.keys()))
          compared += 1
    self.assertEqual(compared, 60)

  def test_stock_modelds_big_model_is_left_stock(self):
    # in stock modeld there is no modeld_v2 rule to match: manager's launcher runs it, so __main__ is manager
    with mock.patch.dict(sys.modules, {'__main__': SimpleNamespace(__file__='/data/openpilot/openpilot/system/manager/manager.py')}):
      self.assertFalse(jetlink_adapter._in_modeld_v2())
    with mock.patch.dict(sys.modules, {'__main__': SimpleNamespace(__file__='/data/openpilot/openpilot/sunnypilot/modeld_v2/modeld.py')}):
      self.assertTrue(jetlink_adapter._in_modeld_v2())


if __name__ == '__main__':
  unittest.main()
