"""
"On the phone" in Models > Big Model: the big model picked to run off this device (FORK.md row 148, review G40).

Upstream keeps the Big Model pick in ModelManager_ActiveBundleChestnut. The phone is one more pick there, a ModelBundle
whose runner is `jetlink` and which has no files; a computer on the same link is another. That one pick also says what is
on the USB-C cable: JetlinkLink follows it (0 off, 1 a computer, 2 the phone) and nothing else sets it. JetlinkLink stays
a param of its own because everything on the link reads it as a file, before Python or without Params:
launch_chffrplus.sh, jetlink-root.sh, jetlinkd, jetlink_adapter.link_on().

Not for jetlinkd or manager's process list, which import only the package: this imports Params' users.
"""
from openpilot.cereal import custom
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS, MODES
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, REQUIRED_JSON_VERSION, get_selected_bundle

PHONE, COMPUTER = 'jetlink-phone', 'jetlink-computer'
# the pick's name, wherever upstream shows a model's
NAMES = {PHONE: 'On the phone', COMPUTER: 'On a computer'}
LINKS = {COMPUTER: MODES.index('usb'), PHONE: MODES.index('ios')}
SLOT = ACTIVE_BUNDLE_KEYS['chestnut']


def picked(params) -> str | None:
  """PHONE or COMPUTER while that is the Big Model pick, else None."""
  bundle = get_selected_bundle(params, 'chestnut')
  return bundle.ref if bundle is not None and bundle.ref in NAMES else None


def pick(params, ref: str) -> None:
  """Make the phone (or a computer) the Big Model pick, and the link with it."""
  bundle = custom.ModelManagerSP.ModelBundle(ref=ref, internalName=NAMES[ref], displayName=NAMES[ref], runner='jetlink',
                                             status='downloaded', minimumSelectorVersion=REQUIRED_JSON_VERSION)
  params.put(SLOT, bundle.to_dict(), block=True)
  follow(params)


def follow(params) -> None:
  """JetlinkLink says what the pick says. The model manager's, every tick, for a pick made anywhere (here, the download of
  a chestnut's model, a param written from elsewhere), and the page's own the moment it changes the pick."""
  link = LINKS.get(picked(params), 0)
  if (was := params.get(KEYS.link, return_default=True)) != link:
    params.put(KEYS.link, link, block=True)
    cloudlog.warning(f"jetlink: {KEYS.link} {was} -> {link}, as the Big Model pick says")


def adopt(params) -> None:
  """At manager's start: a link that is on with no such pick was set by hand, which was the only way before there was a
  pick (and is what an older build leaves, which drops a pick whose runner it does not know). It becomes the pick, so an
  update does not turn the owner's phone off."""
  ref = next((ref for ref, link in LINKS.items() if link == params.get(KEYS.link, return_default=True)), None)
  if ref is not None and picked(params) is None:
    replaced = get_selected_bundle(params, 'chestnut')
    pick(params, ref)
    cloudlog.warning(f"jetlink: {KEYS.link} was on by hand: Big Model is now {NAMES[ref]!r}" +
                     (f", instead of {replaced.displayName!r}" if replaced is not None else ""))


# what state() answers. The first two are upstream's own words for a big model on a chestnut (model_info.big_model_state)
STATES = ('failed', 'loading', 'absent', 'ready', 'waiting', 'driving', 'shadow')


def state(status, started: bool, model_seen: bool) -> str:
  """How the big model on the link is doing, one of STATES, for the page: `status` is jetlink's snapshot
  (jetlink_adapter.status(), None without one), `model_seen` a modelV2 since the drive started.

  Onroad, modeld decides it: it joins the link once, before its first frame, so a modeld that drives with no live join in
  it (its load failed, or it was refused) has the small model until it starts again. Until 2026-12-29 that was one log
  line. A live join comes and goes by itself, whatever the link's own files say of it."""
  if status is None:
    # jetlink cannot be used on this build (the offroad alert says why), or the pick came from elsewhere and the link is not on yet
    return 'failed' if jetlink_adapter.link_on() else 'loading'
  if started:
    if status.active:
      return 'driving'
    if status.running in (None, 'none', 'unavailable'):
      return 'failed' if model_seen else 'loading'
    if status.shadow:
      return 'shadow'
    return 'waiting' if status.running == 'ready' else 'loading'
  # not enabled with the link on: a chestnut is on the port, which is not what was picked
  if status.reason is not None or not status.enabled or (status.progress or {}).get('stage') == 'failed':
    return 'failed'
  if status.shadow:
    return 'shadow'
  if not status.present:
    return 'absent'
  return 'ready' if status.runnable else 'loading'
