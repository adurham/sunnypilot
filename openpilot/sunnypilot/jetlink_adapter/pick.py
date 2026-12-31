"""
"On the phone" in Models > Big Model: the big model picked to run off this device (FORK.md rows 148, 226 and 232).

Upstream keeps the Big Model pick in ModelManager_ActiveBundleChestnut. One that runs on the phone is one more pick there, a
ModelBundle whose runner is `jetlink` and which has no files; one on a computer on the same link is another. It says two things
that do not depend on each other: where the model runs (jetlink_adapter.target) and which model that is, by the ref upstream's
own list has for it, with the hash and size of its ONNX. Until 2026-12-31 it said the first only, and the phone's app which.

What is on the USB-C cable goes by the first: JetlinkLink follows it (0 off, 1 a computer, 2 the phone) and nothing else sets it.
JetlinkLink stays a param of its own because everything on the link reads it as a file, before Python or without Params:
launch_chffrplus.sh, jetlink-root.sh, jetlinkd, jetlink_adapter.link_on().

The phone runs ONNX, and upstream's big models are compiled for a chestnut. Which of them were published as ONNX too, the model
index says (jetlink_adapter.onnx_model); a model that was not cannot be picked for the phone, and is not listed for it. One that
was is not downloaded in upstream's format for it either: jetlink's provisioning run fetches the ONNX (Adapter.owns_models).

Not for jetlinkd or manager's process list, which import only the package: this imports Params' users.
"""
from openpilot.cereal import custom
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import CHESTNUT, COMPUTER, KEYS, LINKS, NBYTES, PHONE, SHA256, TARGET, link_model, target
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, REQUIRED_JSON_VERSION, get_selected_bundle

# where a pick runs, as the pages say it
NAMES = {PHONE: 'On the phone', COMPUTER: 'On a computer'}
SLOT = ACTIVE_BUNDLE_KEYS['chestnut']


def _slot(params) -> dict | None:
  """The Big Model pick as the param holds it, None for none and for one no reader of the slot can use. The pages ask every frame."""
  return params.get(SLOT) if get_selected_bundle(params, 'chestnut') is not None else None


def picked(params) -> str | None:
  """PHONE or COMPUTER while the Big Model is picked to run there, whichever model it is, else None."""
  return where if (where := target(_slot(params))) in LINKS else None


def pick(params, where: str, model: dict | None = None) -> None:
  """Have the Big Model run on the phone (or on a computer), and the link with it. `model` is which, as
  jetlink_adapter.onnx_model() has it. Without one the pick goes on naming the model it names; if that is none, the phone runs
  the one its app has until name_model() knows which that is. A pick that changes nothing is not written again: the param's date
  is the pick's, and the phone settles by it whose pick is newer."""
  slot = _slot(params)
  if model is None and slot is not None and (named := link_model(slot)) is not None:
    model = {'ref': named['ref'], 'name': named['displayName'], 'short_name': slot['internalName'], 'oid': named['sha256'], 'size': named['nbytes']}
  said = {TARGET: where}
  if model is not None and model['oid'] and model['size']:
    said |= {SHA256: model['oid'], NBYTES: str(model['size'])}
  bundle = custom.ModelManagerSP.ModelBundle(
    ref=model['ref'] if model is not None else where, internalName=model['short_name'] if model is not None else NAMES[where],
    displayName=model['name'] if model is not None else NAMES[where], runner='jetlink', status='downloaded',
    minimumSelectorVersion=REQUIRED_JSON_VERSION, overrides=[{'key': k, 'value': v} for k, v in said.items()]).to_dict()
  if bundle != slot:
    params.put(SLOT, bundle, block=True)
    cloudlog.warning(f"jetlink: Big Model is {bundle['displayName']!r}, {NAMES[where].lower()}")
  follow(params)


def follow(params) -> None:
  """JetlinkLink says where the pick runs. The model manager's, every tick, for a pick made anywhere (here, the download of
  a chestnut's model, a param written from elsewhere), and the page's own the moment it changes the pick."""
  link = LINKS.get(picked(params), 0)
  if (was := params.get(KEYS.link, return_default=True)) != link:
    params.put(KEYS.link, link, block=True)
    cloudlog.warning(f"jetlink: {KEYS.link} {was} -> {link}, as the Big Model pick says")


def adopt(params) -> None:
  """At manager's start: a link that is on with no such pick was set by hand, which was the only way before there was a
  pick (and is what an older build leaves, which drops a pick whose runner it does not know). It becomes the pick, so an
  update does not turn the owner's phone off."""
  where = next((where for where, link in LINKS.items() if link == params.get(KEYS.link, return_default=True)), None)
  if where is not None and picked(params) is None:
    replaced = get_selected_bundle(params, 'chestnut')
    pick(params, where)
    cloudlog.warning(f"jetlink: {KEYS.link} was on by hand: Big Model is now {NAMES[where]!r}" +
                     (f", instead of {replaced.displayName!r}" if replaced is not None else ""))


def name_model(params) -> None:
  """The model manager's, every tick: a pick for the link that names no model gets the one the phone runs, which its last hello
  said: the one picked in its app, else the default. That is a pick from before 2026-12-31, a link set by hand, or "On the phone"
  picked with the phone away. Not before the phone has been heard since boot: nobody here knows until then, it runs what it has,
  and a guess would go to it as a newer pick than its own. From here on the model is picked on this device."""
  where = picked(params)
  if where is not None and link_model(_slot(params)) is None and (model := jetlink_adapter.server_model()) is not None:
    pick(params, where, model)


def take(params, ref: str, found) -> bool:
  """The model manager's, for a model asked for by its ref (ModelManager_DownloadRef: this device's page, sunnylink, or a pick
  made in the phone's app, Models.adopt) while the Big Model runs on the link: True when that was a big one, and dealt with.
  `found` is resolve_bundle_by_ref's answer, (bundle, source) or None.

  It is the phone's from here on. Nothing is downloaded: the file upstream's list has for it runs on a chestnut only. One that
  was never published as ONNX is refused, and the pick stays as it is. To have a big model for a chestnut again, pick Default
  first. False for a small model, and for a ref neither upstream's lists nor the index know, which are upstream's to handle."""
  where = picked(params)
  bundle, source = found or (None, 'chestnut')
  if where is None or source != 'chestnut':
    return False
  model = jetlink_adapter.onnx_model(ref)
  if model is None:
    if bundle is not None:
      cloudlog.error(f"jetlink: this device's model index has no ONNX of {bundle.displayName!r} ({ref[:10]}), so it cannot run {NAMES[where].lower()}")
    return bundle is not None
  if bundle is not None:   # by upstream's name for it, where the index has two refs' models as one
    model = {**model, 'name': bundle.displayName, 'short_name': bundle.internalName}
  pick(params, where, model)
  return True


def for_chestnut(bundle: dict) -> dict:
  """A big model the model manager has downloaded, as the pick it now is: one that says it runs on a chestnut. That is what lets
  a cable with nothing enumerated on it yet count as one (jetlink_adapter.chestnut_fitted); the small model upstream copies into
  an empty big slot at boot does not say it."""
  return {**bundle, 'overrides': [o for o in bundle.get('overrides', []) if o['key'] != TARGET] + [{'key': TARGET, 'value': CHESTNUT}]}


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
