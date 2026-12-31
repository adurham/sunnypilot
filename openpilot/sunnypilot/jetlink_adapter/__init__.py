"""
Jetlink on this fork: the adapter jetlink runs over, and the hooks manager, modeld, hardwared and selfdrived call.

Derived from zoompilot's openpilot/sunnypilot/jetlink_adapter (Copyright (c) 2026-, Zeph Leggett, MIT License),
trimmed to the pieces this fork wires (manager, modeld, modeld_v2, selfdrived, hardwared). Its setting is one entry in
upstream's Models > Big Model, "On the phone" (pick.py): JetlinkLink follows that pick, which names the model as well, and
this device's model store is the one the phone is supplied from (Adapter.owns_models).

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
import json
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

# the params jetlink reads and writes, all declared in params_keys.h. The last three are the model manager's: the Big Model
# pick, its list of big models, and where it takes a pick by its ref, which is how one made on the phone is asked for
_Keys = namedtuple('_Keys', 'link offroad progress spec charge_phone big_model catalog select')
KEYS = _Keys(link='JetlinkLink', offroad='IsOffroad', progress='JetlinkProgress', spec='JetlinkSpec',
             charge_phone='JetlinkChargePhone', big_model='ModelManager_ActiveBundleChestnut',
             catalog='ModelManager_ModelsCache_Chestnut', select='ModelManager_DownloadRef')

# Where a Big Model pick runs, kept apart from which model it names (target()): on a device on the link, or on a chestnut,
# where the pick says so itself. Under these names in the pick's overrides, the one free-form field a ModelBundle has
PHONE, COMPUTER, CHESTNUT = 'jetlink-phone', 'jetlink-computer', 'chestnut'
TARGET, SHA256, NBYTES = 'target', 'sha256', 'nbytes'
# the JetlinkLink of each target on the link
LINKS = {COMPUTER: MODES.index('usb'), PHONE: MODES.index('ios')}

_AGNOS = os.path.isfile('/AGNOS')
USB_CLASS_HUB = 0x09

# Turns the fallback gate off while it is there (Adapter.fallback_gate, FORK.md row 231). The gate is on by default. A file
# and not a Params key: a new key needs libparams_c.so rebuilt
FALLBACK_GATE_OFF = '/data/jetlink_fallback_gate_off'


def _params_dir() -> Path:
  """The params store's directory, by params.cc and hw.h's rule: PARAMS_ROOT, else /data/params on a device and
  $HOME/.comma<OPENPILOT_PREFIX>/params elsewhere, then /<OPENPILOT_PREFIX, or d>. Per call, so it follows a
  prefix as Params does; the environment only, so it never raises."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT')
  if root is None:
    root = '/data/params' if _AGNOS else os.environ.get('HOME', '') + '/.comma' + prefix + '/params'
  return Path(root) / os.environ.get('OPENPILOT_PREFIX', 'd')


def _link() -> int:
  """The Jetlink setting, 0 for off and for one that does not read. As jetlink reads it, a file, so that a jetlink this
  build cannot use tells only someone who turned the link on."""
  try:
    link = int((_params_dir() / KEYS.link).read_bytes())
  except (OSError, ValueError):
    return 0
  return link if 0 < link < len(MODES) else 0


def link_on() -> bool:
  """Is the Jetlink setting on?"""
  return _link() != 0


# -- the Big Model pick, as it is stored ----------------------------------------

def _big_pick() -> dict | None:
  """The Big Model pick as the param holds it, None for none and for one that does not read. The file, as _link() reads
  its own: modeld asks at its start, before it has Params."""
  try:
    bundle = json.loads((_params_dir() / KEYS.big_model).read_bytes())
  except (OSError, ValueError):
    return None
  return bundle if isinstance(bundle, dict) else None


def _overrides(bundle: dict) -> dict:
  said = bundle.get('overrides')
  return {o['key']: o.get('value') for o in said if isinstance(o, dict) and isinstance(o.get('key'), str)} if isinstance(said, list) else {}


def target(bundle: dict | None) -> str | None:
  """Where a Big Model pick (a ModelBundle as the param holds it) says its model runs: PHONE or COMPUTER for one that runs
  over the link, whichever model it names, CHESTNUT for one picked to run on a chestnut, None for one that does not say.

  The runner says it is the link's; which end is its override's, or for a pick from before 2026-12-31, which named no
  model, its ref's. A link's pick that says neither goes by the setting, and is never off the link for it."""
  if not isinstance(bundle, dict):
    return None
  said, ref = _overrides(bundle).get(TARGET), bundle.get('ref')
  if isinstance(ref, str) and ref in LINKS:
    return ref
  if bundle.get('runner') == 'jetlink':
    return said if isinstance(said, str) and said in LINKS else COMPUTER if _link() == LINKS[COMPUTER] else PHONE
  return CHESTNUT if said == CHESTNUT else None


def link_model(bundle: dict | None) -> dict | None:
  """The model a pick for the link names, as jetlink reads a slot (Keys.big_model): {ref, displayName, sha256, nbytes}, the
  hash and size of its ONNX as they were when it was picked. None for a pick that is not the link's, and for one that
  names no model yet (pick.name_model)."""
  if bundle is None or target(bundle) not in LINKS or not isinstance(ref := bundle.get('ref'), str) or not ref or ref in LINKS:
    return None
  said = _overrides(bundle)
  nbytes = str(said.get(NBYTES) or '')
  return {'ref': ref, 'displayName': bundle.get('displayName') or '', 'sha256': said.get(SHA256),
          'nbytes': int(nbytes) if nbytes.isdecimal() else None}


# -- what is on the USB-C port ---------------------------------------------------

def chestnut_fitted(present: bool, connected: bool) -> bool:
  """Is there a chestnut for the big model to run on, for modeld's start and the UI's? `present`: one has enumerated.
  `connected`: a cable is on the USB-C port with no USB host on it, which upstream takes for a chestnut still on its way.

  It has to be one, or to have been picked. modeld loads the big model on whatever this says yes to as soon as that model's
  file is on disk, and it is: this car still has the one it had picked before the phone, and at every boot upstream fills an
  empty big slot with the small model. So a phone's cable, or the USB Ethernet adapter in this car's port before it has
  enumerated, was 10 s of waiting, an onroad cycle, 10 s more and "Big Model Failed" (review J5). In this order:
  - with the big model picked to run on the link nothing on the port is a chestnut, one that is there included: this device
    runs the small model then, and would load that on it. By the pick as well as the setting, which follows it a tick later;
  - one that has enumerated is one, running or still in its ROM;
  - a cable with nothing enumerated yet is one on its way only for a model that was picked to run on a chestnut."""
  picked = target(_big_pick())
  if picked in LINKS or link_on():
    return False
  return present or _chestnut_on_port() or (connected and picked == CHESTNUT and not _port_taken())


def _on_port() -> list[bool]:
  """For each device that has enumerated on the USB-C port, its hubs left out: is it a chestnut, running or in its ROM? The
  ids and the class only, reads that take no device's lock (see chestnut_present below)."""
  from openpilot.common.hardware.usb import PRIMARY_USB_CONTROLLER, controller, is_chestnut_usb_id, read_int, usb_devices
  return [is_chestnut_usb_id(read_int(device / 'idVendor', 16), read_int(device / 'idProduct', 16), include_bootloader=True)
          for device in usb_devices() if (root := controller(device)) is not None and root.name == PRIMARY_USB_CONTROLLER
          and read_int(device / 'bDeviceClass', 16) != USB_CLASS_HUB]


def _port_taken() -> bool:
  """Has a device that is neither a chestnut nor a hub enumerated on the USB-C port?"""
  return not all(_on_port())


def _chestnut_on_port() -> bool:
  """Has a chestnut enumerated on it, one modeld does not know yet by its firmware's name included?"""
  return any(_on_port())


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

    def get(self, key: str):
      # the Big Model slot is upstream's, and holds a chestnut's model as well: jetlink is told of a pick for the link only
      value = super().get(key)
      return link_model(value) if key == self.KEYS.big_model else value

    def owns_models(self) -> bool:
      # jetlink.openpilot.interface.StatusSide.owns_models (optional): one model store, this device's. The Big Model pick
      # says which model the phone runs, and one made in the phone's app is asked of the model manager, which picks it here
      # (pick.take). The model's ONNX is fetched to model_root()/jetlink whether or not the phone is there or has a copy,
      # and goes to a phone that lacks it over the cable. Parked, the phone downloads one itself only when this device could
      # not and its app says it does (`fetches` in its hello); an app that leaves models to this device, which it can tell by
      # `store` in the hello's pick, says no and never does. Delete this method and the phone's app picks and downloads for
      # itself again, and the pick here is a second opinion that the newer one beats
      return True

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
      # jetlink.openpilot.interface.ModelSide.warm_handback (optional): both models run on every frame while the phone is
      # there, so the drive moves between them during the drive, engaged or not, with nothing asked of the driver (FORK.md
      # row 228). The phone's model runs beside the small one, unpublished, until it has kept up for 5 s and the two have
      # agreed for one (after a hand-back: on 95 % of 25 s, row 231); the small one runs beside the phone's all along, so it
      # takes over with its whole history on the frame the phone falls behind or is lost. What is left between them fades out
      # over half a second. The conditions are jetlink's (joining.BESIDE, PROOF_*, AGREE_*, FADE_*). Only the joining model
      # asks, once, on modeld's main thread, and it exists only while JetlinkLink is on: with the link off (the default)
      # nothing asks and nothing changes.
      # Delete this method and a swap waits for openpilot and MADS both off, and a hand-back starts the small model cold
      return True

    def fallback_gate(self) -> bool:
      # jetlink.openpilot.interface.ModelSide.fallback_gate (optional): how the phone's model gets the drive back once it has
      # handed back (FORK.md row 231). On, the default: 95 % of its last 25 s in time, tried again within 10 s of late
      # answers, and its lateness not counted as this device being slow. `touch /data/jetlink_fallback_gate_off` turns it off
      # from the next drive, `rm` on again: then who drives, and when, is what it was before 2026-12-31. Asked once, as
      # modeld starts, so a file that comes or goes during a drive waits for the next. A file that cannot be asked for is
      # not there. The drive's log says which: 'jetlink: the fallback gate is on' (or off)
      return not os.path.exists(FALLBACK_GATE_OFF)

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
             'onnx_model': None, 'server_model': None, 'swap_events': None}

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
 big_catalog, listed_ref, onnx_model, server_model, swap_events, reason) = map(_hook, HOOK_NAMES)
