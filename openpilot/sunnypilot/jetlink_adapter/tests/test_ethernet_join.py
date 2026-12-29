"""Ethernet R3 (FORK.md row 188): modeld joins a phone's cable on a USB Ethernet adapter.

Found on the car 2026-12-11 (dev 015fdab, JetlinkLink 2, no gadget): eth0 on r8152 (0bda:8156) on the USB-C port at
2500 Mb/s, the iPhone on its lease 192.168.60.5 dialed in to 192.168.60.1:5599 and held by jetlinkd, whose status record
said medium 'eth', present, no error, net "ok 192.168.60.1 eth0". modeld still logged "jetlink: no usable gadget (not
set up), staying on the small model" and never built the joining model, so the phone's large model could not run, not
even in shadow: the vendored jetlink's prepare() asked the gadget alone (its FunctionFS ep0), which a cable on an
adapter does not have. The vendored jetlink now asks gadget.link_usable(): the gadget, or the owner's live record saying
its cable is on an adapter whose cable network is up.

Here, this fork's hook lines as modeld and hardwared call them (jetlink_adapter.prepare, attach, state, handed_over,
reason, status, should_run), over this fork's adapter and the vendored jetlink, on the car's files under a temporary
directory and JetlinkLink 2 in a temporary params store:
- prepare(False) is yes; attach() builds the joining model over modeld's small model; the phone's large model runs in
  SHADOW: every frame modeld publishes is the small model's, the state is 'joining' throughout, handed_over() is true once
  (the shadow's swap), and the snapshot the Big Model page reads says it may not drive;
- each of the car's Ethernet facts taken away is a no, with today's line word for word where the owner says nothing of
  Ethernet and the adapter's reason where it does; hardwared's alert says the adapter's reason;
- with the gadget's ep0 there the gadget answers as before and nothing of Ethernet is read;
- with the link off (JetlinkLink 0) the car's files change nothing: no hook asks the link anything.
The link's IO is the one thing faked (link.present_early and link.open_link: the phone's dial; the large model state; the
warp's load and the GPU's init), and jetlink's own guard (jetlink.openpilot.testing) fails a test that reaches the
machine's /data, /dev/shm, /dev/ffs, /sys or ~/.comma.
"""
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from jetlink.comma import ethernet, gadget, lending, port
from jetlink.openpilot import joining, link, linkdiag, warp
from jetlink.openpilot.testing import RecordingLog, install_guard
from jetlink.transport import base

from openpilot.sunnypilot import jetlink_adapter

Adapter = jetlink_adapter._adapter_class()
# jetlink's guard, as its own conftest installs it: recorded between start() and stop(), passive otherwise
GUARD = install_guard()

# the owner's status record as the car had it (jetlinkd pid 4425), its heartbeat put back to now by the_car()
CAR_ETH = {'dev': 'eth0', 'driver': 'r8152', 'usb': '0bda:8156', 'speed': 2500, 'carrier': True, 'carrier_flaps': 0,
           'pd_role': 'source/dfp', 'role_changes': 0, 'reasm_fails': 0, 'reasm_timeouts': 0, 'softnet_drops': 0,
           'rx_missed': 0, 'rx_dropped': 0, 'usb_speed': 5000, 'usb_power': 'on', 'waiting': None, 'reenumerations': 0}
CAR_RECORD = {'pid': 4425, 'mode': 'ios', 'link': 'cable', 'medium': 'eth', 'eth': CAR_ETH, 'peer': '192.168.60.5',
              'error': None, 'net': 'ok 192.168.60.1 eth0', 'dormant': False, 'udc': None, 'speed': '2500',
              'present': True, 'server': None, 'worker': False, 'unfinished': True, 'stopping': False}
CAR_NET = 'ok 192.168.60.1 eth0'
# modeld's one line on the car; today's answer wherever the owner says nothing of Ethernet
NOT_SET_UP = 'jetlink: no usable gadget (not set up), staying on the small model'
# the phone's hello over the adapter, and why the drive gate keeps its model in shadow
ETH_HELLO = {'kind': 'cable', 'medium': 'eth', 'eth_mbps': 2500, 'eth_driver': 'r8152'}
SHADOW_WHY = "the phone's cable is a USB Ethernet adapter (eth0 on r8152 on the USB-C port), and over one the phone cannot prove who it is yet"
# the in-control pattern of the sunnypilot sims (test_ethernet_drive.TestTheGateInTheJoiningModel)
IN_CONTROL = [False] * 5 + [True] * 50 + [False] * 50 + [True] * 20 + [False] * 20

# the comma's files jetlink reads or writes, each pointed under the test's directory (jetlink's own
# tests/openpilot/fakes.redirect, which the vendored tree does not carry)
GADGET_FILES = ('LINK', 'NET_STATUS', 'GADGET_STATUS', 'LENDER_STATUS', 'DORMANT', 'SHUTDOWN_REQUEST', 'STATUS',
                'STARTS', 'OWNER_LOCK', 'SERVER', 'CC_ORIENTATION', 'MODELD')
PORT_FILES = {'POWER_ROLE': 'current_pr', 'DATA_ROLE': 'current_dr', 'CONTRACT': 'contract', 'TYPEC_MODE': 'typec_mode',
              'CHARGER': 'real_type', 'UDC_MODE': 'udc-mode', 'USB_DEVICES': 'usb-devices', 'THERMAL': 'thermal'}


class FakeSock:
  def __init__(self, local, peer):
    self.local, self.peer = local, peer

  def getsockname(self):
    return self.local

  def getpeername(self):
    return self.peer


class TheCar(unittest.TestCase):
  """The car's files under a temporary directory, the link setting LINK in a temporary params store, this fork's hooks
  made fresh, cloudlog's face recorded, and jetlink's guard on for the whole test."""

  LINK = '2'

  def setUp(self):
    GUARD.start()
    self.addCleanup(self._nothing_of_the_machines_own)
    self.root = Path(tempfile.mkdtemp())
    (self.root / 'dev').mkdir()
    params = self.root / 'params' / 'd'
    params.mkdir(parents=True)
    (params / jetlink_adapter.KEYS.link).write_text(self.LINK)
    self.log, self.events, self.engaged = RecordingLog(), [], False
    patchers = [mock.patch.object(gadget, name, self.root / 'dev' / name.lower()) for name in GADGET_FILES]
    patchers += [mock.patch.object(gadget, 'GADGET_PATH', self.root / 'configfs' / 'jetlink'),
                 mock.patch.object(gadget, 'FFS_MOUNT', self.root / 'ffs-jetlink'),
                 mock.patch.object(gadget, 'UDC_PATH', self.root / 'udc'),
                 mock.patch.object(base, 'UDC_SYSFS', str(self.root / 'udc')),
                 mock.patch.object(lending, 'SOCKET', self.root / 'dev' / 'jetlink-lend.sock'),
                 mock.patch.object(ethernet, 'NET', self.root / 'class-net'),
                 mock.patch.object(ethernet, 'SNMP', self.root / 'snmp'),
                 mock.patch.object(ethernet, 'SOFTNET', self.root / 'softnet_stat'),
                 mock.patch.object(linkdiag, 'SYS_NET', self.root / 'sys-class-net'),
                 mock.patch.object(linkdiag, 'PROC', self.root / 'proc'),
                 mock.patch.object(linkdiag, 'GADGET_FUNCTIONS', self.root / 'configfs' / 'jetlink' / 'functions')]
    patchers += [mock.patch.object(port, name, self.root / f) for name, f in PORT_FILES.items()]
    # this fork's stores, never the machine's
    patchers += [mock.patch.dict('os.environ', {'PARAMS_ROOT': str(self.root / 'params'), 'OPENPILOT_PREFIX': 'd',
                                                'HOME': str(self.root / 'home'),
                                                'JETLINK_MARKS_FILE': str(self.root / 'marks.jsonl')}),
                 # cloudlog's face, kept; and what the car's state has no part in: a chestnut (read off the port's
                 # sysfs), openpilot's SubMaster for in_control (the test says what is in control)
                 mock.patch.object(Adapter, 'log', self.log),
                 mock.patch.object(Adapter, 'event', lambda op, name, **fields: self.events.append((name, fields))),
                 mock.patch.object(Adapter, 'chestnut_present', lambda op: False),
                 mock.patch.object(Adapter, 'in_control', lambda op: self.engaged)]
    for p in patchers:
      p.start()
      self.addCleanup(p.stop)
    # the GPU's init, which prepare() runs last before modeld goes realtime
    p = mock.patch.object(warp, 'init_device')
    self.init_device = p.start()
    self.addCleanup(p.stop)
    jetlink_adapter._hooks = None
    self.addCleanup(setattr, jetlink_adapter, '_hooks', None)
    self.the_car()

  def _nothing_of_the_machines_own(self):
    self.assertEqual(GUARD.stop(), [], "the test reached the machine's own files")

  def the_car(self, **changed):
    """The car's files, with `changed` in place of the car's: record (the owner's, None for none), alive, net
    (NET_STATUS, None for none), link (gadget.LINK), adapter (eth0 on r8152 on the port), ep0 (the gadget's FunctionFS
    ep0) and built (GADGET_STATUS, None for none)."""
    facts = {'record': CAR_RECORD, 'alive': True, 'net': CAR_NET, 'link': 'cable 192.168.60.5', 'adapter': True,
             'ep0': False, 'built': None, **changed}
    gadget.STATUS.unlink(missing_ok=True)
    if facts['record'] is not None:
      gadget.write_record(gadget.STATUS, {**facts['record'], 'at': time.monotonic() - (0 if facts['alive'] else 60)})
    for path, value in ((gadget.NET_STATUS, facts['net']), (gadget.LINK, facts['link']), (gadget.GADGET_STATUS, facts['built'])):
      path.unlink(missing_ok=True)
      if value is not None:
        path.write_text(value + '\n')
    dev = self.root / 'class-net' / 'eth0'
    if facts['adapter'] and not dev.exists():
      # an RTL8156 on the USB-C port's controller (ethernet.USB_ROOT), bound to r8152, as the car had it
      iface = self.root / 'devices' / 'a600000.ssusb' / 'usb1' / '1-1' / '1-1:1.0'
      iface.mkdir(parents=True)
      (self.root / 'drivers' / 'r8152').mkdir(parents=True)
      (iface / 'driver').symlink_to(self.root / 'drivers' / 'r8152')
      (iface.parent / 'idVendor').write_text('0bda\n')
      (iface.parent / 'idProduct').write_text('8156\n')
      dev.mkdir(parents=True)
      (dev / 'device').symlink_to(iface, target_is_directory=True)
      for name, value in (('carrier', '1'), ('operstate', 'up'), ('speed', '2500'), ('ifindex', '9')):
        (dev / name).write_text(value + '\n')
    ep0 = gadget.FFS_MOUNT / 'ep0'
    if facts['ep0']:
      ep0.parent.mkdir(parents=True, exist_ok=True)
      ep0.touch()
    else:
      ep0.unlink(missing_ok=True)


class TestModeldJoinsTheCarsCable(TheCar):
  def test_prepare_says_yes_through_this_forks_hook(self):
    # the hook modeld calls before it goes realtime: on the car it said no, "no usable gadget (not set up)"
    self.assertTrue(jetlink_adapter.prepare(False), self.log.lines())
    self.init_device.assert_called_once()
    self.assertFalse(self.log.has('staying on the small model'), self.log.lines())
    # the gadget's question (the owner's) stays no: nothing of the gadget is there; modeld's says yes
    self.assertFalse(gadget.link_configured())
    self.assertFalse((gadget.FFS_MOUNT / 'ep0').exists())
    self.assertEqual(gadget.link_usable(), (True, None))
    # a chestnut runs the big model itself and never asks
    self.assertFalse(jetlink_adapter.prepare(True))
    # hardwared's offroad alert and the panels have nothing to say against it
    self.assertIsNone(jetlink_adapter.reason())
    s = jetlink_adapter.status()
    self.assertEqual((s.reason, s.reason_code, s.present, s.transport), (None, None, True, 'iOS over Ethernet (192.168.60.5)'))
    self.assertTrue(s.shadow, 'the page must say it will not drive before there is a link to ask the gate of')

  def test_attach_builds_the_joining_model_and_the_phone_runs_in_shadow(self):
    phone = SimpleNamespace(link=dict(ETH_HELLO), t=SimpleNamespace(sock=FakeSock(('192.168.60.1', 5599), ('192.168.60.5', 50123))),
                            dead=False, close=lambda: None, ping=lambda **kwargs: None)
    # the joining model's build sizes the large model's input from the warp's geometry: 2x the spec's model_hw
    spec = SimpleNamespace(model_hw=(128, 256))
    bigs = []

    class Big:
      def __init__(self, client, spec, warp, **kwargs):
        self.client, self.calls, self.lat_delay, self.chestnut, self.behind, self.held = client, 0, 0.0, True, None, False
        bigs.append(self)

      def run(self, bufs, transforms, inputs, after_enqueue=None):
        self.calls += 1
        return {'from': 'big'}

    class Small:
      calls, lat_delay = 0, 0.0

      def run(self, bufs, transforms, inputs, after_enqueue=None):
        self.calls += 1
        return {'from': 'small'}

    for target, name, value in ((link, 'present_early', mock.Mock()), (link, 'open_link', mock.Mock(return_value=(phone, spec))),
                                (joining, 'JetlinkModelState', Big), (warp.Warps, 'load', mock.Mock(return_value={})),
                                (warp, 'Warp', mock.Mock()), (warp, 'prepare_reset', mock.Mock(return_value=lambda: None)),
                                (Adapter, 'model_face', lambda op: SimpleNamespace(frame_size=lambda w, h: 0)),
                                # what a shadow may cost is jetlink's own tests' (test_shadow_hardening): here a loaded
                                # test machine must not let it go
                                (joining, 'SHADOW_COST_BUDGET', 10.0), (joining, 'SHADOW_STEP_BUDGET', 10.0)):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)
    small, modelds = Small(), object()
    self.assertTrue(jetlink_adapter.prepare(False))
    model = jetlink_adapter.attach(modelds, small, 1928, 1208)
    self.assertIsInstance(model, joining.JoiningModelState, self.log.lines())
    self.addCleanup(lambda: (model.close(), model._thread.join(5)))
    self.assertIs(model._small, small)
    deadline = time.monotonic() + 5
    while model._joined is None and time.monotonic() < deadline:
      time.sleep(0.01)
    self.assertIsNotNone(model._joined, self.log.lines())
    states, handovers = set(), 0
    for in_control in IN_CONTROL:
      self.engaged = in_control
      self.assertEqual(model.run({}, {}, {})['from'], 'small', 'a large model frame was published')
      states.add(jetlink_adapter.state(model))
      handovers += jetlink_adapter.handed_over(model)
      self.assertFalse(model.chestnut, 'modelV2.big would read true')
      self.assertFalse(model.big_model_available, 'the driver would be offered a switch')
    self.assertEqual(states, {'joining'})
    # the shadow's swap is one handover (modeld restarts its drop filter once), and nothing hands it control
    self.assertEqual(handovers, 1)
    self.assertEqual(small.calls, len(IN_CONTROL))
    [big] = bigs
    self.assertIs(big.client, phone)
    self.assertEqual(big.calls, len(IN_CONTROL) - joining.SMALL_WARMUP_FRAMES, 'the shadow did not run every frame')
    self.assertEqual(model._shadowing, SHADOW_WHY)
    self.assertTrue(self.log.has('the large model runs in shadow and will not drive'), self.log.lines())
    model._record.set()
    deadline = time.monotonic() + 5
    while not (snapshot := jetlink_adapter.status()).running and time.monotonic() < deadline:
      time.sleep(0.01)
    self.assertEqual((snapshot.running, snapshot.active, snapshot.shadow), ('joining', False, True))
    # and by the model's own word: the gate takes a cable it cannot name for an adapter's, and the owner's record names none then
    self.the_car(record={**CAR_RECORD, 'medium': 'usb', 'eth': None})
    self.assertTrue(jetlink_adapter.status().shadow, 'the page would say the big model is about to take over')

  def test_each_fact_taken_away_is_no_and_says_why(self):
    down = gadget.ETHERNET_DOWN
    cases = (
      # (case, the car's facts changed, modeld's line, hardwared's alert)
      ('no owner record', {'record': None}, NOT_SET_UP, None),
      ('the owner says the gadget', {'record': {**CAR_RECORD, 'medium': 'usb', 'eth': None}}, NOT_SET_UP, None),
      ('a stale owner record', {'alive': False},
       "jetlink: the owner of the phone's Ethernet cable stopped (its status record is stale), staying on the small model",
       None),
      ('the network is off', {'net': 'eth: off'}, f'jetlink: {down} (eth0: eth: off), staying on the small model',
       f'{down} (eth0: eth: off)'),
      ('the adapter waited on', {'record': {**CAR_RECORD, 'eth': {**CAR_ETH, 'waiting': 'eth0: Realtek 0bda:8156 is bound to cdc_ncm'}}},
       f'jetlink: {down} (it waits on the adapter: eth0: Realtek 0bda:8156 is bound to cdc_ncm), staying on the small model',
       f'{down} (it waits on the adapter: eth0: Realtek 0bda:8156 is bound to cdc_ncm)'),
      ('a gadget build error', {'built': 'error: kernel has no USB gadget support'},
       'jetlink: no usable gadget (kernel has no USB gadget support), staying on the small model', None),
    )
    for case, changed, said, alert in cases:
      with self.subTest(case=case):
        self.the_car(**changed)
        self.log.records.clear()
        self.init_device.reset_mock()
        self.assertFalse(jetlink_adapter.prepare(False), case)
        self.assertEqual(self.log.lines('warning'), [said])
        self.init_device.assert_not_called()
        if alert is not None and alert.startswith(down):
          self.assertEqual(jetlink_adapter.reason(), alert)
          self.assertEqual(jetlink_adapter.status().reason_code, 'ethernet')
    # and the car's own facts again say yes: each case took exactly one away
    self.the_car()
    self.assertTrue(jetlink_adapter.prepare(False))

  def test_with_ep0_the_gadget_answers_as_before_and_nothing_of_ethernet_is_read(self):
    for changed in ({}, {'record': None, 'net': None, 'adapter': False}):
      with self.subTest(changed=changed):
        self.the_car(ep0=True, **changed)
        with mock.patch.object(gadget, 'ethernet_cable', side_effect=AssertionError('the Ethernet cable was asked')):
          self.assertTrue(jetlink_adapter.prepare(False))
        self.assertFalse(self.log.has('staying on the small model'), self.log.lines())


class TestTheLinkOffOnTheCarsFiles(TheCar):
  LINK = '0'

  def test_no_hook_asks_the_link_anything(self):
    model = object()
    with mock.patch.object(gadget, 'link_usable', side_effect=AssertionError('modeld asked the link')), \
         mock.patch.object(gadget, 'ethernet_cable', side_effect=AssertionError('the Ethernet cable was asked')):
      self.assertFalse(jetlink_adapter.should_run(True, None, None))
      self.assertFalse(jetlink_adapter.prepare(False))
      self.assertIs(jetlink_adapter.attach(model, object(), 1928, 1208), model)
      self.assertEqual(jetlink_adapter.state(model), 'none')
      self.assertFalse(jetlink_adapter.handed_over(model))
      self.assertIsNone(jetlink_adapter.reason())
    self.init_device.assert_not_called()
    self.assertEqual(self.log.lines(), [])


if __name__ == '__main__':
  unittest.main()
