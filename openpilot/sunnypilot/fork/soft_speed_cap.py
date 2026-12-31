"""
Fork: soft speed cap (adurham/sunnypilot), param ``SpeedLimitSoftCap``, default ON.

Owner, 2026-12-30: the set speed stays the most the car ever drives; under it, normally no more than the posted limit plus an
offset (his: 10 mph). For the whole drive: every source of a speed, every mode, no way around it.

    the drive's speed = min(set speed, posted limit + Speed Limit Offset)

Limit and offset are sunnypilot's own, from ``SpeedLimitResolver``: ``SpeedLimitPolicy`` picks whose limit counts,
``SpeedLimitOffsetType`` and ``SpeedLimitValueOffset`` what is added (here 10 mph or 10 km/h by default; upstream's default is
nothing). How it reaches everything that drives the car:

* What asks for a speed: the capped speed takes the set speed's place in ``LongitudinalPlannerSP.update_targets``. Curves (vision and
  map) and the merge gate are weighed against it, and it is itself in the min() with the curves and Speed Limit Assist, so the
  published ``vTarget`` is never above it. ICBM presses the buttons of a car's own cruise control for that vTarget.
* What asks for an acceleration (lead MPC, driving model, launch, closing a gap): ``LongitudinalPlanner.update`` takes the min() of
  those and the cruise law at the capped speed, and that law once more behind the last stage, so none of them can lift the ask.
* ``SpeedLimitSoftCap`` is the only switch. The Speed Limit setting (Off to Assist), the personality and the drive mode do not count.

It only ever lowers: a curve, a lead, the model or a forced stop that wants less still wins. With no limit posted right now there is
nothing to add the offset to, and the set speed alone counts. The resolver also remembers the last limit it knew (Speed Limit
Assist works on that); it may be the previous road's, so it does not hold the car back here.

So the car drives like with a set speed of that value. A limit that drops takes the throttle away at the cruise law's jerk limit and
then brakes with at most ``A_CRUISE_MIN`` (0.5 m/s^2); one that rises is eased up to (``fork/setspeed_ease.py``).
"""
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

PARAM = "SpeedLimitSoftCap"


class SoftSpeedCap:
  """Owned by LongitudinalPlannerSP. ``update`` returns the drive's speed, never above the set speed it is given."""

  def __init__(self, params=None):
    self._params = Params() if params is None else params
    self._frame = 0
    self.enabled = False

  def update(self, v_cruise: float, speed_limit_final: float, speed_limit_valid: bool) -> float:
    if self._frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      try:
        self.enabled = self._params.get_bool(PARAM)
      except Exception:  # UnknownKeyName on a libparams that predates the key: it stays as it was, off
        pass
    self._frame += 1

    # an offset can take the sum to zero or below: that is no speed to drive
    if not (self.enabled and speed_limit_valid and speed_limit_final > 0.):
      return v_cruise
    return min(v_cruise, speed_limit_final)
