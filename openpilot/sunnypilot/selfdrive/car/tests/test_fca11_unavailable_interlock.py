"""
L5 A (2026-12-12): "FCA11 Braking Unavailable" is an ENGAGEMENT INTERLOCK, proven on the real objects.

Route d7 (000001d7, 2026-12-11) sat 54.3 min behind the banner with selfdriveState.engageable True for 90.7 s and nothing
that would have stopped a RES press from engaging pedal longitudinal with throttle and no brakes; route 1a0 did engage
(3.7 s, 187/187 brake frames refused). The interlock reuses the hold-expiry idiom (car_specific.py): while latched,
`pcmDisable` drops an engaged LONGITUDINAL on that frame and `buttonEnable` / `pcmEnable` are removed so a new engage
cannot happen; MADS strips `pcmDisable` (mads.py update_events) so lateral stays engaged, and the LKAS button still
engages lateral. The interlock follows the car layer's flag frame for frame.

The rig is test_fca11_hold_countdown.Rig (the REAL CarSpecificEventsSP, the REAL selfdrived StateMachine and the REAL
mads.update(CS) path, only Params doubled), fed CarStateSP.fca11Unavailable instead of holdNag.
"""
import pytest

from openpilot.selfdrive.selfdrived.events import ET, EventName
from openpilot.sunnypilot.selfdrive.car.tests.test_fca11_hold_countdown import CONFIGS, FakeParams, Rig, _engage_both
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventNameSP
from openpilot.sunnypilot.mads import mads as mads_module


class L5Rig(Rig):
  """Rig whose CarStateSP carries fca11Unavailable (set per step through self.unavailable)."""
  unavailable = False

  def _cs_sp(self, hold_nag, brake_now=False, stop_complete=False):
    m = Rig._cs_sp(hold_nag, brake_now, stop_complete)
    m.fca11Unavailable = self.unavailable
    return m

  def step_u(self, unavailable, **kw):
    self.unavailable = unavailable
    return self.step(0, **kw)


@pytest.fixture
def rig(monkeypatch):
  def make(overrides=None):
    p = FakeParams(overrides)
    monkeypatch.setattr(mads_module, "Params", lambda: p)
    return L5Rig(overrides)
  return make


@pytest.mark.parametrize("name,overrides,uem", CONFIGS, ids=[c[0] for c in CONFIGS])
def test_the_latch_drops_long_and_keeps_lateral(rig, name, overrides, uem):
  r = rig(overrides)
  _engage_both(r)
  out = r.step_u(True)
  assert out["main"] == 'disabled', f"[{name}] longitudinal must drop on the latch frame: {out}"
  assert out["pcm_disable"], "the interlock writes pcmDisable on the standard events"
  want_mads = 'enabled' if r.params.get_bool("Mads") else 'disabled'
  assert out["mads"] == want_mads, f"[{name}] lateral must survive the interlock: {out}"
  if r.params.get_bool("Mads"):
    assert out["mads_active"], "and keep steering"
    assert out["pcm_disable_stripped"], "MADS removed pcmDisable before its own machine ran"
  assert r.events_sp.has(EventNameSP.fca11Unavailable), "the banner is up"


@pytest.mark.parametrize("name,overrides,uem", CONFIGS, ids=[c[0] for c in CONFIGS])
def test_a_res_press_cannot_engage_long_while_latched(rig, name, overrides, uem):
  r = rig(overrides)
  r.step_u(True)                               # latched while parked / disengaged (route d7)
  for _ in range(5):
    out = r.step_u(True, engage=True)          # RES: car_events raises buttonEnable on this car
    assert out["main"] == 'disabled', f"[{name}] RES must not engage long while braking is unavailable: {out}"
    assert not r.events.has(EventName.buttonEnable) and not r.events.has(EventName.pcmEnable)
  assert not r.enabled


def _step_carrier(r, unavailable, carrier):
  """One frame whose engage request is carried by `carrier` (Rig.step clears the events first, so the request is added
  right after that clear - where car_events would raise it - and before the car layer runs)."""
  r.unavailable = unavailable
  events, clear = r.events, r.events.clear

  def clear_then_request():
    clear()
    events.add(carrier)
  events.clear = clear_then_request
  try:
    return r.step(0)
  finally:
    events.clear = clear


@pytest.mark.parametrize("carrier", [EventName.buttonEnable, EventName.pcmEnable])
def test_both_engage_carriers_are_stripped_while_latched(rig, carrier):
  """RES is buttonEnable on this car; pcmEnable is the pcm-cruise carrier. Both are removed while latched."""
  r = rig()
  r.step_u(True)
  out = _step_carrier(r, True, carrier)
  assert out["main"] == 'disabled', f"{carrier} must not engage long while braking is unavailable: {out}"
  assert not r.events.has(carrier)
  assert r.events_sp.has(EventNameSP.fca11EngageRefused), "and the refusal is announced"
  out = _step_carrier(rig(), False, carrier)
  assert out["main"] == 'enabled', f"control: unlatched, the same {carrier} engages: {out}"


def test_lkas_still_engages_lateral_while_latched(rig):
  r = rig({"MadsUnifiedEngagementMode": False})
  r.step_u(True)
  out = r.step_u(True, lkas=True)
  assert out["mads"] == 'enabled', f"lateral stays available through its own button: {out}"
  assert out["main"] == 'disabled'


def test_the_interlock_follows_the_car_layer(rig):
  """The car layer owns the latch (it clears only on proof: an accepted actuating echo or the L5 re-arm ACK), so the
  interlock holds for exactly as long as CarStateSP.fca11Unavailable does - and a cleared flag engages again."""
  r = rig()
  for _ in range(20):
    out = r.step_u(True, engage=True)
    assert out["main"] == 'disabled' and r.events_sp.has(EventNameSP.fca11Unavailable), out
  out = r.step_u(False, engage=True)
  assert out["main"] == 'enabled', f"proof the panda takes our frames again (the car layer cleared it): {out}"
  assert not r.events_sp.has(EventNameSP.fca11Unavailable)


def test_control_unlatched_engages(rig):
  r = rig()
  out = r.step_u(False, engage=True)
  assert out["main"] == 'enabled', "control: without the latch the same press engages"


def test_not_armed_is_inert(rig):
  """fca11Brake off: CarStateSP.fca11Unavailable is never raised by the car layer, and even if it were the
  superproject must not act on it (the deployed path of every other configuration)."""
  r = rig()
  r.car.CP_SP.fca11Brake = False
  out = r.step_u(True, engage=True)
  assert out["main"] == 'enabled'
  assert not r.events_sp.has(EventNameSP.fca11Unavailable)


class MovingL5Rig(L5Rig):
  """The car at speed: 20 m/s and NOT at a standstill (every other rig CarState is a parked one)."""

  def _cs(self, *, engage=False, brake=False, lkas=False, gas=False, standstill=False):
    c = Rig._cs(engage=engage, brake=brake, lkas=lkas, gas=gas, standstill=False)
    c.vEgo = 20.0
    return c


@pytest.fixture
def moving_rig(monkeypatch):
  def make(overrides=None):
    p = FakeParams(overrides)
    monkeypatch.setattr(mads_module, "Params", lambda: p)
    return MovingL5Rig(overrides)
  return make


@pytest.mark.parametrize("name,overrides,uem", CONFIGS, ids=[c[0] for c in CONFIGS])
def test_a_latch_while_moving_drops_long_keeps_lateral_and_refuses_res(moving_rig, name, overrides, uem):
  """A latch at 20 m/s: the drop and the engage refusal must not depend on the car being stopped (the independent
  review's mutants R2 / R2b / R2c - the interlock only at a standstill - survived because every rig CarState was parked)."""
  r = moving_rig(overrides)
  _engage_both(r)
  assert r._cs_prev.vEgo == 20.0 and not r._cs_prev.standstill, "control: the car is moving"
  out = r.step_u(True)
  assert out["main"] == 'disabled', f"[{name}] longitudinal must drop on the latch frame at speed: {out}"
  assert out["pcm_disable"], "the interlock writes pcmDisable at speed too"
  want_mads = 'enabled' if r.params.get_bool("Mads") else 'disabled'
  assert out["mads"] == want_mads, f"[{name}] lateral must survive the interlock at speed: {out}"
  assert r.events_sp.has(EventNameSP.fca11Unavailable)
  for _ in range(3):
    out = _step_carrier(r, True, EventName.buttonEnable)
    assert out["main"] == 'disabled', f"[{name}] RES must not re-engage long at speed while latched: {out}"
    assert r.events_sp.has(EventNameSP.fca11EngageRefused)
  out = moving_rig(overrides).step_u(False, engage=True)
  assert out["main"] == 'enabled', f"[{name}] control: unlatched, the same press engages at speed: {out}"


def test_the_sp_event_carries_no_state_machine_type():
  """MADS reads events_sp for NO_ENTRY / USER_DISABLE / IMMEDIATE_DISABLE: the banner event must carry none of them, or
  lateral would be blocked too. The interlock acts only through the STANDARD events MADS strips."""
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
  types = set(EVENTS_SP[EventNameSP.fca11Unavailable])
  assert types == {ET.PERMANENT}, types
