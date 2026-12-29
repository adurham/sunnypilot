"""
L5 X4 (post-review item 3, independent review defect 1): the long-drop takeover alert keys on selfdrived's OWN
`self.enabled`, not on `carControl.longActive`.

`carControl.longActive` is False during a gas override (controlsd: an `overrideLongitudinal` event is up while the driver
is on the gas), and MADS strips `pcmDisable` - and with it the disengage chime - before `update_alerts`. So with the old
argument a latch rising during a gas override dropped longitudinal with no sound at all (the reviewer measured it on the
real objects). These tests drive the REAL `SelfdriveD.step()` - its real `update_events` (selfdrived.py), the real
`CarEvents`, the real `CarSpecificEventsSP`, the real main `StateMachine`, the real MADS (`mads.update`) and the real
`update_alerts` / `AlertManager` - on a bare instance (`object.__new__`, the scaffolding of test_stall_hardening.py);
only `data_sample` (the CarState socket), `publish_selfdriveState` (the PubMaster) and `Params` are doubled. Each of the
adviser's four checks is a test:
  (a) ORDERING: `step()` runs `update_events` BEFORE `state_machine.update`, so the car layer sees the PRE-drop state:
      the alert is raised on the very frame the main machine drops long, and never again afterwards;
  (b) MEANING: `self.enabled` is the MAIN (longitudinal) machine - `state.ENABLED_STATES` (preEnabled / enabled /
      softDisabling / overriding) - and stays False in lateral-only MADS driving, so a latch with long never engaged
      sounds no takeover;
  (c) a fixed 4 s warningImmediate takeover on the drop edge, which the MADS chime strip does not mute;
  (d) the argument feeds ONLY the alert: the engage refusal and the drop are identical with it True or False, and the
      pedal gate lives in the car layer (card), which never receives it.
"""
import ast
import inspect

import pytest

from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_mod
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EventName, Events
from openpilot.selfdrive.selfdrived.state import ENABLED_STATES, State, StateMachine
from openpilot.selfdrive.selfdrived.tests.test_stall_hardening import _event_names, _make_selfdrived
from openpilot.sunnypilot.mads import mads as mads_module
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.car import car_specific as car_specific_mod
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.car.tests.test_fca11_hold_countdown import CONFIGS, FakeParams
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventNameSP = custom.OnroadEventSP.EventName
GearShifter = car.CarState.GearShifter
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
# sync 7875c7bb3a: upstream split the log enum's warningImmediate; the fork's urgent brake alerts keep the sound they had
BRAKE_FAILED_SOUND = log.SelfdriveState.AudibleAlert.warningImmediateUser   # dm_critical.wav
ALT_MADS = 1 << 10   # ALTERNATIVE_EXPERIENCE.ENABLE_MADS (sunnypilot)
TAKEOVER = {True: "TAKE CONTROL OF SPEED", False: "TAKE CONTROL IMMEDIATELY"}
BANNER = "FCA11 Braking Unavailable"


class _Tracker:
  def update(self, CS):
    pass

  def publish(self, ss_sp):
    pass


class Sd:
  """A real SelfdriveD, stepped through its real `step()`."""

  def __init__(self, monkeypatch, overrides=None):
    self.params = FakeParams(overrides)
    monkeypatch.setattr(mads_module, "Params", lambda: self.params)
    monkeypatch.setattr(selfdrived_mod, "REPLAY", False)
    d = _make_selfdrived(self.params, cached=False)
    d.rk.lagging, d.rk.remaining = False, 0.005   # a healthy 100 Hz loop (the stall tests' stub defaults to lagging)
    CP = car.CarParams.new_message()
    CP.brand = "hyundai"
    CP.carFingerprint = "HYUNDAI_ELANTRA_2021"
    CP.pcmCruise = False                       # this car: buttons, RES is carried as buttonEnable
    CP.openpilotLongitudinalControl = True
    CP.minEnableSpeed = -1.0
    CP.passive = False
    CP.notCar = False
    CP.alternativeExperience = ALT_MADS if self.params.get_bool("Mads") else 0
    CP_SP = custom.CarParamsSP.new_message()
    CP_SP.fca11Brake = True
    CP_SP.enableGasInterceptor = True
    d.CP, d.CP_SP = CP, CP_SP
    d.events, d.events_sp = Events(), EventsSP()
    d.car_events = CarEvents(CP)
    d.car_events_sp = CarSpecificEventsSP(CP, CP_SP)
    d.state_machine = StateMachine()
    d.mads = ModularAssistiveDrivingSystem(d)
    d.AM = AlertManager()
    d.button_state_tracker = _Tracker()
    d.publish_selfdriveState = lambda CS: None
    self.d = d
    self.calls = []                            # (long_active handed to the car layer, main state at that moment)
    real_update = d.car_events_sp.update

    def spy(CS, CS_SP, events, long_active):
      self.calls.append((long_active, d.state_machine.state))
      return real_update(CS, CS_SP, events, long_active)
    d.car_events_sp.update = spy
    self.frame = 0

  def step(self, *, latched=False, res=False, gas=False, lkas=False, v=10.0, gear=GearShifter.drive, nag=0):
    d = self.d
    CS = car.CarState.new_message()
    CS.canValid = True
    CS.vEgo = v
    CS.standstill = v < 0.1
    CS.gearShifter = gear
    CS.cruiseState.available = True
    CS.gasPressed = gas
    CS.buttonEnable = res
    if lkas:
      CS.buttonEvents = [car.CarState.ButtonEvent(type=car.CarState.ButtonEvent.Type.lkas, pressed=True)]
    cs_sp = custom.CarStateSP.new_message()
    cs_sp.fca11Unavailable = latched
    cs_sp.holdNag = nag
    d.sm.m["carStateSP"] = cs_sp
    cc = car.CarControl.new_message()
    # what controlsd publishes: long active while the MAIN machine is engaged and the driver is NOT on the gas
    cc.enabled = bool(d.enabled)
    cc.longActive = bool(d.enabled) and not gas
    d.sm.m["carControl"] = cc
    d.sm.frame = self.frame
    d.data_sample = lambda: CS
    prev = d.state_machine.state
    d.step()
    self.frame += 1
    a = d.AM.current_alert
    return {"prev": prev, "main": d.state_machine.state, "enabled": d.enabled, "mads": d.mads.enabled,
            "ev": _event_names(d), "dropped": d.events_sp.has(EventNameSP.fca11LongDropped),
            "banner": d.events_sp.has(EventNameSP.fca11Unavailable), "pcm_disable_left": d.events.has(EventName.pcmDisable),
            "refused": d.events_sp.has(EventNameSP.fca11EngageRefused),
            "text1": a.alert_text_1, "text2": a.alert_text_2, "sound": a.audible_alert}


def _engage_long(s):
  out = s.step(res=True)
  for _ in range(5):
    out = s.step()
  assert out["main"] == State.enabled, f"control: RES engages long: {out}"
  return out


def _gas_override(s, frames=5):
  out = None
  for _ in range(frames):
    out = s.step(gas=True)
  assert out["main"] == State.overriding, f"control: the gas override is up: {out}"
  assert not s.d.sm["carControl"].longActive, "control: controlsd's longActive is False during the override"
  return out


@pytest.mark.parametrize("name,overrides,uem", CONFIGS, ids=[c[0] for c in CONFIGS])
def test_a_latch_during_a_gas_override_sounds_the_takeover(monkeypatch, name, overrides, uem):
  """REVIEW defect 1, on the real objects: engaged -> gas override -> the latch. The takeover is raised on the drop frame
  and sounds warningImmediate - with MADS stripping the disengage chime and controlsd's longActive False."""
  s = Sd(monkeypatch, overrides)
  _engage_long(s)
  lateral_before = _gas_override(s)["mads"]
  out = s.step(latched=True, gas=True)
  assert out["prev"] == State.overriding and out["main"] == State.disabled, f"[{name}] long drops on the latch frame: {out}"
  assert out["dropped"], f"[{name}] the takeover must be raised on the drop frame: {out}"
  mads_on = bool(overrides is None or overrides.get("Mads", True))
  assert out["text1"] == TAKEOVER[mads_on], f"[{name}] the takeover is on screen: {out}"
  assert out["sound"] == BRAKE_FAILED_SOUND, f"[{name}] and it is audible: {out}"
  if mads_on:
    assert not out["pcm_disable_left"], "MADS stripped pcmDisable (no disengage chime) - the takeover is the sound"
  assert out["mads"] == lateral_before, f"[{name}] lateral is untouched by the drop: {out}"


def test_a_ordering_the_car_layer_sees_the_pre_drop_state(monkeypatch):
  """(a) `step()` hands the car layer `self.enabled` BEFORE `state_machine.update` consumes the drop: on the latch frame
  the argument is the pre-drop True (main still overriding), the main machine is disabled after the same step, and the
  alert is an EDGE - the next latched frame sees the post-drop False and raises nothing."""
  s = Sd(monkeypatch)
  _engage_long(s)
  _gas_override(s)
  s.calls.clear()
  out = s.step(latched=True, gas=True)
  assert s.calls == [(True, State.overriding)], f"the car layer saw {s.calls}"
  assert out["main"] == State.disabled and out["dropped"]
  s.calls.clear()
  out = s.step(latched=True, gas=True)
  assert s.calls == [(False, State.disabled)] and not out["dropped"], f"one edge only: {s.calls} {out}"
  assert out["banner"], "the banner stays"


def test_b_self_enabled_is_the_longitudinal_machine():
  """(b) the states `self.enabled` is True in are the MAIN machine's engaged states - each one means longitudinal is
  engaged or requested on this openpilot-longitudinal car; MADS lateral has its own machine (mads.enabled)."""
  assert set(ENABLED_STATES) == {State.preEnabled, State.enabled, State.softDisabling, State.overriding}


@pytest.mark.parametrize("uem", [True, False])
def test_b_lateral_only_driving_never_sounds_the_takeover(monkeypatch, uem):
  """(b) MADS lateral engaged with the LKAS button, long never engaged: `self.enabled` stays False, so a latch shows the
  banner but raises no takeover and no warningImmediate."""
  s = Sd(monkeypatch, {"MadsUnifiedEngagementMode": uem})
  out = s.step(lkas=True)
  for _ in range(5):
    out = s.step()
  assert out["mads"] and not out["enabled"], f"control: lateral only: {out}"
  for _ in range(450):
    out = s.step(latched=True)
    assert not out["dropped"] and out["sound"] != BRAKE_FAILED_SOUND, out
    assert not out["enabled"] and out["mads"], out
  assert out["banner"] and out["text1"] == BANNER
  assert all(la is False for la, _ in s.calls), "the car layer was told long is not engaged on every frame"


@pytest.mark.parametrize("gas", [False, True])
def test_c_the_takeover_lasts_4s_and_is_audible_under_mads(monkeypatch, gas):
  """(c) the drop edge -> warningImmediate on screen for the full 4 s (MADS on, which strips pcmDisable and its chime),
  then the banner; with and without the gas override."""
  s = Sd(monkeypatch)
  _engage_long(s)
  if gas:
    _gas_override(s)
  shown = [s.step(latched=True, gas=gas)]
  for _ in range(460):
    shown.append(s.step(latched=True))
  take = [i for i, o in enumerate(shown) if o["text1"] == TAKEOVER[True]]
  assert take[0] == 0 and take == list(range(take[-1] + 1)) and take[-1] >= 399, f"{take[:3]}..{take[-3:]}"
  assert {shown[i]["sound"] for i in take} == {BRAKE_FAILED_SOUND}
  assert not any(o["pcm_disable_left"] for o in shown), "MADS strips pcmDisable on every latched frame"
  assert shown[-1]["text1"] == BANNER and shown[-1]["mads"]


def _events_after(long_active, latched, res, left_park):
  car_sp = CarSpecificEventsSP(_cp(), _cp_sp())
  CS = car.CarState.new_message()
  CS.gearShifter = car.CarState.GearShifter.park
  car_sp.update(CS, custom.CarStateSP.new_message(), Events(), False)     # the previous frame (Park)
  if not left_park:
    car_sp.fca11_prev_park = False
  CS = car.CarState.new_message()
  CS.gearShifter = car.CarState.GearShifter.drive
  cs_sp = custom.CarStateSP.new_message()
  cs_sp.fca11Unavailable = latched
  ev = Events()
  if res:
    ev.add(EventName.buttonEnable)
  ev_sp = car_sp.update(CS, cs_sp, ev, long_active)
  return sorted(ev.names), sorted(ev_sp.names)


def _cp():
  CP = car.CarParams.new_message()
  CP.brand = "hyundai"
  return CP


def _cp_sp():
  CP_SP = custom.CarParamsSP.new_message()
  CP_SP.fca11Brake = True
  CP_SP.enableGasInterceptor = True
  return CP_SP


@pytest.mark.parametrize("latched", [False, True])
@pytest.mark.parametrize("res", [False, True])
@pytest.mark.parametrize("left_park", [False, True])
def test_d_the_argument_feeds_only_the_takeover(latched, res, left_park):
  """(d) the engage refusal (buttonEnable/pcmEnable stripped), the drop (pcmDisable) and every other alert are the same
  with the argument True or False; the only difference is fca11LongDropped, and only while latched."""
  std_t, sp_t = _events_after(True, latched, res, left_park)
  std_f, sp_f = _events_after(False, latched, res, left_park)
  assert std_t == std_f, "the standard events (drop + engage refusal) do not depend on it"
  diff = set(sp_t) ^ set(sp_f)
  assert diff == ({EventNameSP.fca11LongDropped} if latched else set()), diff


def test_d_the_argument_is_read_once_and_selfdrived_passes_self_enabled():
  """(d) structurally: CarSpecificEventsSP.update reads `long_active` in exactly one place - the `if` that raises
  fca11LongDropped - and selfdrived passes its own `self.enabled` there (and nowhere else). The pedal gate is in the car
  layer (opendbc gas_interceptor, in card), which imports nothing from selfdrived."""
  src = inspect.getsource(car_specific_mod.CarSpecificEventsSP.update)
  tree = ast.parse("class _X:\n" + "\n".join("  " + ln for ln in src.splitlines()))
  reads = [n for n in ast.walk(tree) if isinstance(n, ast.Name) and n.id == "long_active" and isinstance(n.ctx, ast.Load)]
  assert len(reads) == 1, f"long_active is read {len(reads)} times"
  ifs = [n for n in ast.walk(tree) if isinstance(n, ast.If) and isinstance(n.test, ast.Name) and n.test.id == "long_active"]
  assert len(ifs) == 1 and "fca11LongDropped" in ast.unparse(ifs[0].body[0])
  sd_src = inspect.getsource(selfdrived_mod.SelfdriveD.update_events)
  sd_tree = ast.parse("class _X:\n" + "\n".join("  " + ln for ln in sd_src.splitlines()))
  calls = [n for n in ast.walk(sd_tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
           and n.func.attr == "update" and "car_events_sp" in ast.unparse(n.func)]
  assert len(calls) == 1 and ast.unparse(calls[0].args[3]) == "self.enabled", [ast.unparse(c) for c in calls]
  import opendbc.sunnypilot.car.hyundai.gas_interceptor as gi
  mods = [n.module or "" for n in ast.walk(ast.parse(inspect.getsource(gi))) if isinstance(n, ast.ImportFrom)] + \
         [a.name for n in ast.walk(ast.parse(inspect.getsource(gi))) if isinstance(n, ast.Import) for a in n.names]
  assert mods and not [m for m in mods if "selfdrive" in m or "openpilot" in m], f"the pedal gate imports {mods}"


def test_with_lateral_not_engaged_the_takeover_promises_no_steering(monkeypatch):
  """L5 Y2 (delta review defect 3, his probe c2): UEM off, long engaged by RES alone, lateral NOT engaged - the real
  takeover on screen must not say that steering stays on (the Mads toggle is on, live lateral is off)."""
  s = Sd(monkeypatch, {"MadsUnifiedEngagementMode": False})
  out = _engage_long(s)
  assert out["mads"] is False, f"control: lateral is not engaged: {out}"
  out = s.step(latched=True)
  assert out["dropped"] and out["sound"] == BRAKE_FAILED_SOUND, out
  a = s.d.AM.current_alert
  assert (a.alert_text_1, a.alert_text_2) == ("TAKE CONTROL OF SPEED", "FCA11 braking failed: speed control is off")


def test_unlatched_control_engages_and_the_override_is_silent_of_alerts(monkeypatch):
  """Control: without a latch the same gas override raises no FCA11 alert at all."""
  s = Sd(monkeypatch)
  _engage_long(s)
  out = _gas_override(s, frames=50)
  assert not out["dropped"] and not out["banner"] and out["sound"] != BRAKE_FAILED_SOUND


# ---------------------------------------------------------------------------------------------------------------------
# 2026-12-29 (review H1): the LEVER. FCA11 brakes only in D, and one frame out of D cuts the brakes until the next engage (car
# layer and panda). selfdrived stayed engaged: S / M are drivable gears for Hyundai, and a short trip through N went
# softDisabling -> enabled. So openpilot drove on with throttle, no brakes and no alert.
# ---------------------------------------------------------------------------------------------------------------------
UPSTREAM_ACCEPTS = (GearShifter.sport, GearShifter.manumatic)
UPSTREAM_REFUSES = (GearShifter.neutral, GearShifter.unknown, GearShifter.park, GearShifter.reverse)
LEVER_TEXT2 = {True: "Lever left D: speed control is off", False: "Lever left D: openpilot is off"}


@pytest.mark.parametrize("name,overrides,uem", CONFIGS, ids=[c[0] for c in CONFIGS])
@pytest.mark.parametrize("gear", UPSTREAM_ACCEPTS + (GearShifter.neutral, GearShifter.unknown))
@pytest.mark.parametrize("frames", [1, 100])
def test_lever_out_of_d_drops_long_loudly_and_for_good(monkeypatch, name, overrides, uem, gear, frames):
  """Long drops on the first frame out of D, with the takeover sound, and stays off back in D (the brakes are still cut
  there) until the driver presses RES. Lateral is what it was without long: S / M do not touch it, N is upstream's."""
  s = Sd(monkeypatch, overrides)
  lateral = _engage_long(s)["mads"]
  out = s.step(gear=gear)
  assert out["prev"] == State.enabled and out["main"] == State.disabled, out
  assert out["dropped"] and not out["banner"], f"the lever is not the until-restart latch: {out}"
  mads_on = s.params.get_bool("Mads")
  assert (out["text1"], out["text2"], out["sound"]) == (TAKEOVER[mads_on], LEVER_TEXT2[mads_on], BRAKE_FAILED_SOUND), out
  if gear in UPSTREAM_ACCEPTS:
    assert out["mads"] == lateral, out
  for _ in range(frames - 1):
    out = s.step(gear=gear)
    assert not out["dropped"] and not out["enabled"], out
  for _ in range(500):
    out = s.step()
    assert not out["dropped"] and not out["enabled"], f"no way back without the driver: {out}"
  if frames == 1 or gear in UPSTREAM_ACCEPTS:
    assert out["mads"] == lateral, f"[{name}] lateral drives on: {out}"
  out = s.step(res=True)
  assert out["main"] == State.enabled, f"one RES press in D: {out}"


@pytest.mark.parametrize("gear", UPSTREAM_ACCEPTS)
def test_lever_out_of_d_under_the_drivers_gas(monkeypatch, gear):
  """The panda cuts the brakes here too, but the car layer does not see it (longActive is False under the gas): the brakes
  used to be gone at the next stop, and then until the next ignition. Dropping long makes the next RES re-arm both."""
  s = Sd(monkeypatch)
  _engage_long(s)
  _gas_override(s)
  out = s.step(gas=True, gear=gear)
  assert out["prev"] == State.overriding and out["main"] == State.disabled and out["dropped"], out
  assert out["sound"] == BRAKE_FAILED_SOUND and out["mads"], out


@pytest.mark.parametrize("gear", UPSTREAM_ACCEPTS)
def test_res_with_the_lever_in_s_or_m_is_refused_and_says_why(monkeypatch, gear):
  s = Sd(monkeypatch, {"MadsMainCruiseAllowed": False})
  for _ in range(5):
    s.step(gear=gear)
  out = s.step(gear=gear, res=True)
  assert out["main"] == State.disabled and out["refused"] and not out["dropped"], out
  assert (out["text1"], out["text2"]) == ("openpilot Unavailable", "Shift to D first: openpilot only brakes in D"), out
  assert out["sound"] == log.SelfdriveState.AudibleAlert.refuse, out
  assert not out["mads"], "as with the latch: a refused RES engages nothing"
  assert not s.step(gear=gear)["refused"], "once per press"
  out = s.step(gear=gear, lkas=True)
  assert out["mads"] and not out["enabled"], f"lateral keeps its own button: {out}"
  s.step()
  assert s.step(res=True)["main"] == State.enabled, "in D the same press engages"


@pytest.mark.parametrize("gear", UPSTREAM_REFUSES)
@pytest.mark.parametrize("overrides", [{}, {"MadsUnifiedEngagementMode": False}, {"Mads": False}])
def test_res_in_p_r_n_is_still_upstreams_refusal(monkeypatch, gear, overrides):
  """wrongGear refuses it, and MADS arms its paused lateral from the same press ("MADS paused in Park"): frame for frame what
  a car without FCA11 braking does."""
  def run(armed):
    s = Sd(monkeypatch, overrides)
    s.d.CP_SP.fca11Brake = armed
    rec = []
    for i in range(300):
      out = s.step(gear=gear if i < 200 else GearShifter.drive, res=i == 50, v=0.)
      rec.append((out["main"], out["mads"], s.d.mads.state_machine.state, out["text1"], out["text2"], out["sound"], out["refused"]))
    return rec
  armed, stock = run(True), run(False)
  assert armed == stock
  assert armed[50][0] == State.disabled and "openpilot Unavailable" in armed[50][3:5], f"control: it was refused: {armed[50]}"


@pytest.mark.parametrize("gear", UPSTREAM_ACCEPTS + UPSTREAM_REFUSES)
def test_lever_out_of_d_with_long_off_is_silent(monkeypatch, gear):
  """Parking, reversing, driving in S by hand or with lateral only: nothing new."""
  s = Sd(monkeypatch)
  for _ in range(50):
    out = s.step(gear=gear)
    assert not out["dropped"] and not out["refused"] and not out["banner"] and out["sound"] != BRAKE_FAILED_SOUND, out
    assert not out["pcm_disable_left"], out


def test_an_expired_hold_and_the_lever_do_not_take_lateral_out(monkeypatch):
  """Both write pcmDisable. MADS strips exactly one, and Events is a list: a second one would disengage lateral."""
  s = Sd(monkeypatch)
  _engage_long(s)
  out = s.step(nag=4, v=0.)
  assert out["main"] == State.disabled and out["mads"], f"control: the 2:00 expiry drops long only: {out}"
  for _ in range(20):
    out = s.step(nag=4, v=0., gear=GearShifter.sport)
    assert out["mads"] and not out["pcm_disable_left"], out
  out = s.step(nag=4, v=0., latched=True)
  assert out["mads"] and not out["pcm_disable_left"], f"and the same for the latch: {out}"


def test_the_latch_and_the_lever_together_word_the_latch(monkeypatch):
  """the remedy that is still needed once the lever is back in D"""
  s = Sd(monkeypatch)
  _engage_long(s)
  out = s.step(latched=True, gear=GearShifter.sport)
  assert out["dropped"] and out["banner"] and out["text2"] == "FCA11 braking failed: speed control is off", out
  out = s.step(latched=True, gear=GearShifter.sport, res=True)
  assert out["refused"] and out["main"] == State.disabled, out


def test_lever_without_fca11_braking_is_upstreams(monkeypatch):
  """pedal-only longitudinal has no brakes to lose: S / M stay drivable gears"""
  s = Sd(monkeypatch)
  s.d.CP_SP.fca11Brake = False
  _engage_long(s)
  for _ in range(20):
    out = s.step(gear=GearShifter.sport)
    assert out["main"] == State.enabled and not out["dropped"], out
