"""
carcontroller.py -> CarState: the lead the FCA11 law brakes for. CarController.update() copies CarControlSP.leadOne onto
CS.fca11_lead_* every controller frame; the closing-lead demand, the lead-loss hold (0051) and the driver-throttle gate (0074) read
those fields, and every other test of the law sets them by hand. Taken from test_fca11_shadow.py when 0077 retired the Shadow mode,
driven through the real CarInterface with FCA11 braking on.
"""
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import BASE_FINGERPRINT, STD as PEDAL
from opendbc.sunnypilot.car.interfaces import setup_interfaces

LEAD = dict(status=True, dRel=40.0, vRel=-2.0, vLead=13.0, aLeadK=-0.5, modelProb=0.9, radar=True)


@pytest.fixture
def ci(monkeypatch):
  monkeypatch.setenv("FCA11_CAL_DIR", "0")
  monkeypatch.setenv("FCA11_LOG_DIR", "0")
  car = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
  fp = {i: {} for i in range(8)}
  fp[0] = {**BASE_FINGERPRINT, **PEDAL}
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, fp, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, car, fp, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": True},
                                             {"HyundaiFca11AffineGain": True}, {"HyundaiFca11DynamicBrakes": True}])
  c = CarInterface(CP, CP_SP)
  assert c.CC.fca11_brake.enabled
  return c


def _step(ci, k, lead):
  ci.update([])
  ci.CS.out.gearShifter = structs.CarState.GearShifter.drive
  ci.CS.out.vEgo = 15.0
  cc = structs.CarControl()
  cc.enabled = cc.latActive = cc.longActive = True
  cc_sp = structs.CarControlSP()
  for name, v in (lead or {}).items():
    setattr(cc_sp.leadOne, name, v)
  ci.apply(cc.as_reader(), cc_sp, k * 10_000_000)


def _no_lead(cs):
  return cs.fca11_lead_drel_m is None and cs.fca11_lead_vrel_mps is None and cs.fca11_lead_one is None and cs.fca11_lead_closing is False


def test_a_lead_is_forwarded_on_every_frame(ci):
  for k in range(5):
    _step(ci, k, {**LEAD, "dRel": 40.0 - 0.5 * k, "vRel": -2.0 - 0.1 * k})
    assert ci.CS.fca11_lead_drel_m == pytest.approx(40.0 - 0.5 * k)          # this frame's lead, not the last one's
    assert ci.CS.fca11_lead_vrel_mps == pytest.approx(-2.0 - 0.1 * k) and ci.CS.fca11_lead_closing is True
    assert ci.CS.fca11_lead_one is not None and ci.CS.fca11_lead_one.modelProb == pytest.approx(0.9)


def test_closing_needs_more_than_half_a_metre_per_second(ci):
  _step(ci, 0, {**LEAD, "vRel": -0.4})
  assert ci.CS.fca11_lead_vrel_mps == pytest.approx(-0.4) and ci.CS.fca11_lead_closing is False


def test_no_lead_forwards_none(ci):
  for k in range(3):
    _step(ci, k, None)
    assert _no_lead(ci.CS)


@pytest.mark.parametrize("gone", [None, {**LEAD, "status": False}])
def test_a_lost_lead_is_cleared_on_that_frame(ci, gone):
  _step(ci, 0, LEAD)
  assert ci.CS.fca11_lead_drel_m == pytest.approx(40.0)
  _step(ci, 1, gone)                                                         # a stale distance must not go on braking the car
  assert _no_lead(ci.CS)
