"""
L5 A (2026-12-12): fork/fca11_latch_hook.py keeps the FCA11 braking-unavailable latch across a card restart inside the
ONROAD SESSION, so the car layer cannot come back clean while the panda's cut (cleared only by hyundai_init, once per
onroad session) is still latched.

Driven with the REAL opendbc Fca11LongBrake (the instance card's CarController owns) and a temp session file / boot id.
"""
import json
import os
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai import fca11_long as fl
from openpilot.sunnypilot.fork.fca11_latch_hook import Fca11LatchHook


class _Params:
  def __init__(self, route="000001d7--4233b5dd20"):
    self.route = route

  def get(self, key, *a, **kw):
    assert key == "CurrentRoute", key
    return self.route


def _brake(fca11=True):
  cp_sp = structs.CarParamsSP()
  cp_sp.fca11Brake = fca11
  cp_sp.enableGasInterceptor = True
  return fl.Fca11LongBrake(structs.CarParams(), cp_sp)


def _ci(fca11=True):
  return SimpleNamespace(CC=SimpleNamespace(fca11_brake=_brake(fca11)), CS=SimpleNamespace())


def _hook(tmp_path, route="000001d7--4233b5dd20", boot="boot-A", enabled=True):
  boot_file = tmp_path / ("boot_id_" + boot)
  boot_file.write_text(boot + "\n")
  return Fca11LatchHook(_Params(route), path=str(tmp_path / "latch.json"), boot_id_path=str(boot_file), enabled=enabled)


def _cs_sp(u, src=1):
  return SimpleNamespace(fca11Unavailable=u, fca11CutSource=src if u else 0)


def test_rising_edge_writes_the_session_record(tmp_path):
  h = _hook(tmp_path)
  for _ in range(5):
    h.step(_cs_sp(False))
  assert not os.path.exists(h.path)
  h.step(_cs_sp(True, 1))
  rec = json.loads(open(h.path).read())
  assert rec == {"boot_id": "boot-A", "route": "000001d7--4233b5dd20", "cut_source": 1}


def test_a_restarted_card_of_the_same_session_gets_the_latch_back(tmp_path):
  _hook(tmp_path).step(_cs_sp(True, 2))
  ci = _ci()
  h2 = _hook(tmp_path)                         # the new card process: same boot, same route
  assert h2.restore(ci)
  brake = ci.CC.fca11_brake
  assert brake.fca11_unavailable and brake.fca11_cut_source == 2
  assert ci.CS.fca11_unavailable is True, "the first CarStateSP already carries it"
  # and it holds through clean frames
  cc = structs.CarControl()
  cc.enabled = cc.longActive = True
  cc.actuators.accel = 1.0
  from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS, _cam
  for f in range(50):
    brake.update(cc, _CS(state=0, cam=_cam()), f)
    assert brake.fca11_unavailable
  # no second write on the restored instance's first latched frame (it is not a new edge)
  h2.step(_cs_sp(True, 2))
  assert json.loads(open(h2.path).read())["cut_source"] == 2


def test_the_falling_edge_removes_the_record(tmp_path):
  """The car layer cleared the latch on proof (an accepted actuating echo / the re-arm ACK): a card restarted after that
  must not bring the cleared latch back."""
  h = _hook(tmp_path)
  h.step(_cs_sp(True, 1))
  assert os.path.exists(h.path)
  h.step(_cs_sp(True, 1))
  assert os.path.exists(h.path), "held while latched"
  h.step(_cs_sp(False))
  assert not os.path.exists(h.path)
  ci = _ci()
  assert not _hook(tmp_path).restore(ci)
  assert not ci.CC.fca11_brake.fca11_unavailable
  h.step(_cs_sp(False))                        # no record, no edge: no raise


def test_a_new_session_restores_nothing(tmp_path):
  _hook(tmp_path, route="000001d7--4233b5dd20").step(_cs_sp(True))
  for kw in ({"route": "000001d8--a3c705dd25"}, {"boot": "boot-B"}, {"route": ""}):
    ci = _ci()
    assert not _hook(tmp_path, **kw).restore(ci), kw
    assert not ci.CC.fca11_brake.fca11_unavailable, kw


def test_an_empty_route_never_matches(tmp_path):
  """A record written while CurrentRoute was empty (logging off, or before loggerd wrote it) never restores, not even in
  a card that also reads an empty route: an empty key cannot tell this session from the next."""
  _hook(tmp_path, route="").step(_cs_sp(True))
  ci = _ci()
  assert not _hook(tmp_path, route="").restore(ci)
  assert not ci.CC.fca11_brake.fca11_unavailable


def test_no_record_or_a_broken_one_restores_nothing_and_never_raises(tmp_path):
  h = _hook(tmp_path)
  assert not h.restore(_ci())                  # no file: the normal case
  with open(h.path, "w") as fh:
    fh.write("{not json")
  assert not h.restore(_ci())
  assert not h.restore(SimpleNamespace())      # a CarInterface without an FCA11 controller (every other car)
  h.step(object())                             # a CS_SP without the fields: no raise


def test_restore_only_adds_feature_off_ignores_it(tmp_path):
  _hook(tmp_path).step(_cs_sp(True))
  ci = _ci(fca11=False)
  assert not _hook(tmp_path).restore(ci)
  assert not ci.CC.fca11_brake.fca11_unavailable


def test_disabled_hook_writes_and_restores_nothing(tmp_path):
  """card passes enabled=not REPLAY: under process replay route names repeat across runs."""
  h = _hook(tmp_path, enabled=False)
  h.step(_cs_sp(True))
  assert not os.path.exists(h.path)
  _hook(tmp_path).step(_cs_sp(True))
  assert not _hook(tmp_path, enabled=False).restore(_ci())


def _brake_rearm(rearm=True):
  cp_sp = structs.CarParamsSP()
  cp_sp.fca11Brake = True
  cp_sp.enableGasInterceptor = True
  cp_sp.fca11PedalGuard = 4 if rearm else 0
  return fl.Fca11LongBrake(structs.CarParams(), cp_sp)


def test_feed_rearm_ack_hands_the_panda_ack_to_the_car_layer():
  """L5 B: pandaStates.fca11RearmAck reaches the controller only when it runs the re-arm (flag bit 2)."""
  ci = SimpleNamespace(CC=SimpleNamespace(fca11_brake=_brake_rearm(True)))
  Fca11LatchHook.feed_rearm_ack({'pandaStates': [SimpleNamespace(fca11RearmAck=4242)]}, ci)
  assert ci.CC.fca11_brake.rearm_ack == 4242
  off = SimpleNamespace(CC=SimpleNamespace(fca11_brake=_brake_rearm(False)))
  Fca11LatchHook.feed_rearm_ack({'pandaStates': [SimpleNamespace(fca11RearmAck=4242)]}, off)
  assert off.CC.fca11_brake.rearm_ack == 0, "flag off: untouched"
  Fca11LatchHook.feed_rearm_ack({'pandaStates': []}, ci)                    # no panda yet: keeps the last value
  assert ci.CC.fca11_brake.rearm_ack == 4242
  Fca11LatchHook.feed_rearm_ack({}, ci)                                      # a broken sm: no raise
  Fca11LatchHook.feed_rearm_ack({'pandaStates': [SimpleNamespace()]}, ci)    # an old pandaStates without the field: 0
  assert ci.CC.fca11_brake.rearm_ack == 0
  Fca11LatchHook.feed_rearm_ack({'pandaStates': [SimpleNamespace(fca11RearmAck=1)]}, SimpleNamespace())  # other cars


def test_card_wires_the_hook():
  """card.py builds the hook with enabled=not REPLAY, restores BEFORE the first frame, and steps it every frame."""
  src = open(os.path.join(os.path.dirname(__file__), "..", "..", "..", "selfdrive", "car", "card.py")).read()
  assert "self.fca11_latch_hook = Fca11LatchHook(self.params, enabled=not REPLAY)" in src
  assert src.index("self.fca11_latch_hook.restore(self.CI)") < src.index("def state_update")
  assert "self.fca11_latch_hook.step(CS_SP)" in src
  assert src.index("self.fca11_latch_hook.feed_rearm_ack(self.sm, self.CI)") > src.index("self.sm.update(0)")
