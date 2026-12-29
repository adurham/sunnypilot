"""
Jetlink on this fork: the adapter jetlink runs over, and the hooks manager, modeld, hardwared and selfdrived call.

Derived from zoompilot's openpilot/sunnypilot/jetlink_adapter (Copyright (c) 2026-, Zeph Leggett, MIT License),
trimmed to the pieces this fork wires in phase 1 (manager, modeld, modeld_v2, selfdrived, hardwared; no UI, no
model-manager integration).

jetlink (the jetlink_repo submodule) runs the large driving model on an attached iPhone, Mac or Jetson over USB.
Its stock adapter (jetlink.openpilot.stock) knows stock openpilot's paths; Adapter below is that with this fork's
MADS. The hooks (jetlink.openpilot.hooks) never raise and answer as if the link were off when jetlink is not
checked out, or speaks another API.

DEFAULT OFF: with the JetlinkLink param at 0 (its default) every hook below answers as if jetlink did not exist.

manager imports this module to build the process list, and runs it as jetlinkd, the resident gadget owner, which
stays at about 10 MB for the whole drive. So the top level is the standard library only; everything else is
imported where it is used. tests/test_adapter.py holds the line.
"""
from __future__ import annotations

import functools
import os
import sys
import threading
from collections import namedtuple
from pathlib import Path

# the version of jetlink.openpilot's API this adapter is written to; any other is treated as jetlink being absent,
# with the reason as the offroad alert
API = 4

# the gadget owner, as manager names the process and selfdrived lists it
OWNER = 'jetlinkd'

# the Jetlink setting, stored as an index: jetlink.openpilot.MODES, written out so this module needs no jetlink
MODES = ('off', 'usb', 'ios')

# the params jetlink reads and writes, all declared in params_keys.h. No model-manager slot, catalog or select key:
# phase 1 runs the model picked in the Jetlink app, else jetlink's default big model
_Keys = namedtuple('_Keys', 'link offroad progress spec charge_phone')
KEYS = _Keys(link='JetlinkLink', offroad='IsOffroad', progress='JetlinkProgress', spec='JetlinkSpec',
             charge_phone='JetlinkChargePhone')

_AGNOS = os.path.isfile('/AGNOS')
# The bumpless hand-back's switch (jetlink joining.BUMPLESS_*; FORK.md row 166): a file and not a Params key, so the
# car turns it on or off with no rebuild (a new key is a libparams_c rebuild). Present: on. Absent, unreadable or
# anything else: off. Read by bumpless_handback() once per modeld start, when jetlink builds its joining model (the
# link on only), never on the frame thread: `touch` or `rm` it while parked, and the next drive has it
BUMPLESS_FLAG = Path('/data/jetlink_bumpless_on')
# The Ethernet drive switch (jetlink joining's drive gate, interface.ModelSide.ethernet_drive; FORK.md row 188): a file
# and not a Params key, for the same reason. Present: the phone's large model may DRIVE when its cable is a USB
# Ethernet adapter on the comma's port. Absent, unreadable or anything else: it runs there in shadow only (its frames
# sent and its answers read, never published, never in control, the small model driving every frame, its cost on that
# frame bounded and the shadow off for the rest of the modeld run after 3 let-gos). Read by ethernet_drive() on
# jetlink's join thread once per link that is ready, and only for a phone's cable the comma cannot say is the gadget's
# (an adapter on the port, or no live gadget owner saying the gadget's: jetlink fails closed); never for the gadget's
# cable and never on the frame thread. Its answer holds for that link's life: `touch` or `rm` it while parked, and the
# next link has it. Removed while a link is up, it does not stop a large model already driving over Ethernet; that
# goes when its link ends or it hands back
ETHERNET_DRIVE_FLAG = Path('/data/jetlink_ethernet_drive_on')
# The shadow-while-engaged switch (jetlink joining's shadow_while_engaged, interface.ModelSide.shadow_while_engaged;
# FORK.md row 204): a file and not a Params key, for the same reason. Present: a phone's large model that runs in SHADOW
# (the Ethernet drive switch above off, so its link may not drive) is also swapped in, and back in after a let-go or a
# link loss, while openpilot or MADS is in control, at most once every 5 s in control (joining.SHADOW_ENGAGED_RETRY);
# still never published, never in control, never offered, the small model driving every frame, its cost on that frame
# bounded as before (joining.SHADOW_*: let go past its budget, rests, 12 let-gos a modeld run). Absent, unreadable or
# anything else: a shadow waits for a frame with nothing in control, as before. Read by shadow_while_engaged() on
# jetlink's join thread once per link that runs in shadow, never for a link that may drive and never on the frame
# thread. Its answer holds for that link's life: `touch` or `rm` it while parked, and the next link has it; removed while
# a shadow runs, that shadow goes on until it is let go or its link ends
SHADOW_ENGAGED_FLAG = Path('/data/jetlink_shadow_engaged_on')


def _params_dir() -> Path:
  """The params store's directory, by params.cc and hw.h's rule: PARAMS_ROOT, else /data/params on a device and
  $HOME/.comma<OPENPILOT_PREFIX>/params elsewhere, then /<OPENPILOT_PREFIX, or d>. Per call, so it follows a
  prefix as Params does; the environment only, so it never raises."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT')
  if root is None:
    root = '/data/params' if _AGNOS else os.environ.get('HOME', '') + '/.comma' + prefix + '/params'
  return Path(root) / os.environ.get('OPENPILOT_PREFIX', 'd')


def link_on() -> bool:
  """Is the Jetlink setting on? As jetlink reads it, a file, so that a jetlink this build cannot use tells only
  someone who turned the link on."""
  try:
    return 0 < int((_params_dir() / KEYS.link).read_bytes()) < len(MODES)
  except (OSError, ValueError):
    return False


def chestnut_cable(connected: bool | None = None) -> bool:
  """A cable on the port, for modeld's chestnut guess: `connected`, or the port read now. A Jetson or an iPhone on
  the port is a cable too, so it counts only while Jetlink is off (jetlink docs/porting.md)."""
  from openpilot.common.hardware.usb import cable_connected
  if connected is None:
    connected = cable_connected()
  return connected and not link_on()


def _with_blendful(get_action_from_model, min_lat_control_speed: float):
  """Stock modeld's action function taking Blendful's callback as modeld_v2 calls it. Stock leaves the curvature
  unsmoothed (LAT_SMOOTH_SECONDS 0), so the correction added to its answer is the one modeld_v2 adds before
  smoothing (zoompilot's model_settings.with_blendful)."""
  def action(model_output, prev_action, lat_action_t, long_action_t, v_ego, blendful=None):
    result = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego)
    if blendful is not None:
      correction = blendful(result.desiredCurvature)
      if v_ego > min_lat_control_speed:
        result.desiredCurvature += correction
    return result
  return action


def _smoothing() -> tuple[float, float, float]:
  """(LAT_SMOOTH_SECONDS, LONG_SMOOTH_SECONDS, MIN_LAT_CONTROL_SPEED) as the joining model reports them: stock
  modeld's, which jetlink's model face (Stock.model_face) hands it."""
  from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS, LONG_SMOOTH_SECONDS, MIN_LAT_CONTROL_SPEED
  return LAT_SMOOTH_SECONDS, LONG_SMOOTH_SECONDS, MIN_LAT_CONTROL_SPEED


def _fork_action_function():
  """modeld_v2's ModelState.get_action_from_model, for a big model that outputs `action` or a plan: the action this
  fork's own big (chestnut) model gets, so a swap to the Jetlink model is not a step in what is commanded. Differs
  from stock modeld's in the curvature's speed floor (max(2.5, v_ego), stock max(1.0, v_ego), a 6x difference at
  1 m/s) and in how a plan's curvature is read. tests/test_adapter.py holds it to modeld_v2's source."""
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value
  from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, Plan
  from openpilot.sunnypilot.modeld_v2.fill_model_msg import get_curvature_from_output
  lat_smooth, long_smooth, min_lat_control_speed = _smoothing()

  def action(model_output, prev_action, lat_action_t, long_action_t, v_ego, blendful=None):
    if 'action' not in model_output:
      plan = model_output['plan'][0]
      desired_accel = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0], ModelConstants.T_IDXS,
                                          action_t=long_action_t)
      desired_curvature = get_curvature_from_output(model_output, plan, v_ego, lat_action_t, False)
    else:
      desired_accel = model_output['action'][0, 1]
      desired_curvature = model_output['action'][0, 0] / (max(2.5, v_ego)) ** 2
    if blendful is not None:
      desired_curvature += blendful(desired_curvature)

    stop = v_ego < 0.3 and desired_accel < 0.1
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, long_smooth)
    if v_ego > min_lat_control_speed:   # smooth curvature, as for a post-FOF bundle
      desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, lat_smooth)
    else:
      desired_curvature = prev_action.desiredCurvature
    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature), desiredAcceleration=float(desired_accel),
                                  shouldStop=bool(stop))
  return action


def _in_modeld_v2() -> bool:
  """Is this process sunnypilot's modeld_v2 (modeld_tinygrad, run as a script by manager) rather than stock modeld
  (run by manager's launcher, so __main__ is manager)? Each runs its own big model's action rule."""
  main_file = str(getattr(sys.modules.get('__main__'), '__file__', None) or '')
  return 'modeld_v2' in main_file.replace('\\', '/').split('/') or 'openpilot.sunnypilot.modeld_v2.modeld' in sys.modules


@functools.cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  class Adapter(Stock):
    """jetlink.openpilot.interface.Openpilot over this fork: stock openpilot but for what follows."""
    KEYS = Keys(**KEYS._asdict())
    # MADS's state rides on carControlSP
    IN_CONTROL_SERVICES = ('carState', 'carControl', 'carControlSP')
    # chestnut_present() is Stock's on purpose (2026-12-29): do not override it with modeld's own test. That one reads
    # `product` of every USB device, a read that waits for the device's lock, and the kernel holds a hub's lock while it
    # handles a plug, an unplug or an adapter drop. Jetlink asks from selfdrived's 100 Hz loop (swap_events), hardwared's
    # publish thread (reason) and manager's loop (should_run), so one USB event stopped all three: route 000001c5 seg 15,
    # selfdrived 348 ms, engaged, "TAKE CONTROL IMMEDIATELY". Stock's reads idVendor and idProduct only, which take no
    # lock. The one difference: a chestnut whose firmware does not name itself keeps the link off too, as in jetlinkd

    def model_constants(self):
      # modeld_tinygrad reads modeld_v2's off the model
      from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
      return ModelConstants

    def action_function(self):
      # the action rule of the modeld this runs in, so the joining model drives as this fork's own big model does.
      # modeld_v2 passes Blendful's correction as a callback on the raw curvature; stock modeld has no Blendful
      if _in_modeld_v2():
        return _fork_action_function()
      from openpilot.selfdrive.modeld.modeld import MIN_LAT_CONTROL_SPEED, get_action_from_model
      return _with_blendful(get_action_from_model, MIN_LAT_CONTROL_SPEED)

    def engaged(self, sm) -> bool:
      # selfdrived's enabled or mads.enabled, as controlsd republishes them. MADS counts with its lateral paused
      # (a stop, a blinker, the brake): it steers again on its own
      return bool(sm['carControl'].enabled or sm['carControlSP'].mads.enabled)

    def warm_handback(self) -> bool:
      # jetlink.openpilot.interface.ModelSide.warm_handback (optional): keep the small model warm for a hand-back.
      # From the frame after the large model's first held frame (its answer missed the 46 ms deadline, so the last
      # one went out again), the small model is reset once and runs every frame unpublished in the large model's
      # wait; when the large model hands back, the small model takes over warm instead of reset. Reset at the
      # hand-back, its first 4 frames plan from an empty history: on the 2026-11-21 drive that put a 0.40 to
      # 0.65 m/s^2 jump into the steering command, steering active (MADS too), at hand-backs from 7 to 18 m/s.
      # jetlink caps it at 60 warm frames in any 10 s (joining.WARM_MAX, 30 % of the frames). Only the joining
      # model asks, once, on modeld's main thread, and it exists only while JetlinkLink is on: with the link off
      # (the default) nothing asks and nothing changes. jetlink takes a raise or any answer but True as off.
      # Delete this method to go back to a cold hand-back
      return True

    def bumpless_handback(self) -> bool:
      # jetlink.openpilot.interface.ModelSide.bumpless_handback (optional): hold and fade the published action at a
      # hand-back. On a lost link inside the small model's reset block the last published action goes out again for
      # at most 5 frames while the small model runs on; then, as after every hand-back and swap, the action fades
      # from the last published one to the driving model's over 15 frames (curvature both ways; a lower
      # acceleration, any brake, goes at once); a driver on the wheel, brake or gas ends it (Stock.driver_override,
      # off carState); the warm-up runs 40 frames past the last held one, not 20. Why: route c9 2:33.41, a silent
      # phone abandoned 4 frames after its first held frame published the small model's 4th frame from a reset, a
      # 0.0038 -> -0.0003 1/m swing in 0.13 s. Off unless BUMPLESS_FLAG exists; jetlink takes a raise or any answer
      # but True as off, and asks only while JetlinkLink is on
      try:
        return BUMPLESS_FLAG.is_file()
      except Exception:
        return False

    def ethernet_drive(self) -> bool:
      # jetlink.openpilot.interface.ModelSide.ethernet_drive (optional): may the phone's large model DRIVE over a USB
      # Ethernet adapter on the comma's port (jetlink comma.ethernet; Ethernet R0)? Without a yes jetlink runs it in
      # shadow there: swapped in only with nothing in control, every frame sent and its answer read and logged
      # (jetlinkTelemetry mode 'shadow', jetlinkLink once a second), never published, never in control, never
      # offered (the joining model reads 'joining', not 'ready'); the small model drives every frame. With the member
      # jetlink reads no JetlinkEthernetDrive param, so no key is added to params_keys.h and libparams_c is not rebuilt.
      # Off unless ETHERNET_DRIVE_FLAG exists; jetlink takes a raise or any answer but True as off (shadow), asks only
      # for a phone's cable it cannot say is the gadget's (an adapter on the port, or no live owner saying the
      # gadget's), once per ready link (the answer holds for that link: a removal takes effect at the next one), on
      # its join thread, and only while JetlinkLink is on. The gadget's cable (a live owner on the gadget, nothing on
      # the port) is never asked and drives as before
      try:
        return ETHERNET_DRIVE_FLAG.is_file()
      except Exception:
        return False

    def shadow_while_engaged(self) -> bool:
      # jetlink.openpilot.interface.ModelSide.shadow_while_engaged (optional): may a phone's large model that runs in
      # shadow (its link may not drive: ethernet_drive above says no) be swapped in, and back in after a let-go, while
      # openpilot or MADS is in control? Without a yes a shadow is swapped in only on a frame with nothing in control
      # (in_control False): on a MADS drive that is never, so one let-go or link loss ended the shadow for the drive
      # (F-JETLINK-LARGE-MODEL-2026-12-21: 21 of 21 swaps fell in a second with enabled 0 and MADS 0). A shadow never
      # publishes; the small model drives every frame either way. Off unless SHADOW_ENGAGED_FLAG exists; jetlink takes
      # a raise or any answer but True as off, asks once per link that runs in shadow (never for one that may drive)
      # on its join thread, and only while JetlinkLink is on
      try:
        return SHADOW_ENGAGED_FLAG.is_file()
      except Exception:
        return False

    def control_said(self) -> str:
      # jetlink.openpilot.interface.ModelSide.control_said (optional): what is in control, for jetlink's once-a-minute
      # 'link ready N s, waiting for nothing in control (openpilot X, MADS Y)' line while a ready link waits for its
      # window (joining.GATED_LOG_PERIOD). Read on jetlink's join thread off the messages in_control() last read on
      # modeld's frame thread; a log line only, decides nothing. Never raises
      try:
        sm = self._sm
        if sm is None:
          return 'openpilot ?, MADS ?: nothing read yet'
        said = f"openpilot {int(bool(sm['carControl'].enabled))}, MADS {int(bool(sm['carControlSP'].mads.enabled))}"
        services = self.IN_CONTROL_SERVICES
        if not (sm.all_alive(services) and sm.all_valid(services)):
          said += '; a service is late or invalid, which counts as in control'
        return said
      except Exception as e:
        return f'openpilot ?, MADS ?: {type(e).__name__}'

  return Adapter


def adapter():
  """The adapter, for jetlink's entry points that run as their own process: the provisioning run."""
  return _adapter_class()()


def owner_config():
  """What jetlinkd needs: data only, so the owner imports nothing heavy."""
  return _adapter_class().owner_config()


def main() -> None:
  """jetlinkd: hold the USB gadget until manager stops this process."""
  _adapter_class().main()


# -- the hooks ----------------------------------------------------------------

# this process's hooks, made on first use and kept, the link off included: Python does not cache a failed import.
# One per process, so that prepare() and attach() reach the same jetlink
_hooks = None
_making = threading.Lock()


def hooks():
  """jetlink.openpilot.hooks.Hooks over this adapter, or the link off."""
  global _hooks
  with _making:
    if _hooks is None:
      _hooks = _guard()
    return _hooks


def _guard():
  # inside a function, so a jetlink that fails to import lands here too
  try:
    import jetlink
    if getattr(jetlink, '__file__', None) is None:
      return _Off()   # an empty jetlink_repo, which Python takes for a namespace package
    from jetlink.openpilot.hooks import Hooks
  except ModuleNotFoundError as e:
    if e.name == 'jetlink':
      return _Off()   # no checkout: the link does not exist on this device
    if (e.name or '').startswith('jetlink.'):
      return _unusable("jetlink package too old for this build", e)
    return _unusable(f"jetlink failed to load: {e}", e)
  except Exception as e:
    return _unusable(f"jetlink failed to load: {type(e).__name__}: {e}", e)
  try:
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    return _unusable(str(e), e)   # another API, which it names


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def _unusable(why: str, error: Exception) -> _Off:
  try:
    _cloudlog().error("jetlink: %s", why, exc_info=error)
  except Exception:
    pass
  return _Off(why)


class _Off:
  """Every hook with the link off; reason() says why, to someone who turned the link on. The fork's own: jetlink's
  Off cannot answer for a jetlink that is missing or too old to have it, and one answer for every case keeps them
  alike."""
  # by hook; a callable is handed the hook's arguments. A wanted power-off goes ahead: no jetlink must keep a comma
  # on to drain the car's battery
  ANSWERS = {'should_run': False, 'status': None, 'prepare': False, 'attach': lambda model, *_: model,
             'handed_over': False, 'state': 'none', 'shutdown_step': lambda wanted, reason='': wanted,
             'model_state': None, 'lists_big_models': False, 'big_catalog': None, 'listed_ref': None,
             'swap_events': None}

  def __init__(self, why: str = ''):
    self.why = why

  def reason(self) -> str | None:
    return self.why if self.why and link_on() else None

  def __getattr__(self, name: str):
    if name not in self.ANSWERS:
      raise AttributeError(name)
    answer = self.ANSWERS[name]
    return answer if callable(answer) else lambda *args: answer


def _hook(name: str):
  def call(*args):
    return getattr(hooks(), name)(*args)
  call.__name__ = call.__qualname__ = name
  return call


# the hooks by the names the hook lines call, each this process's hooks() at the call: jetlink.openpilot.hooks says
# what each does and answers
HOOK_NAMES = (*_Off.ANSWERS, 'reason')
(should_run, status, prepare, attach, handed_over, state, shutdown_step, model_state, lists_big_models,
 big_catalog, listed_ref, swap_events, reason) = map(_hook, HOOK_NAMES)
