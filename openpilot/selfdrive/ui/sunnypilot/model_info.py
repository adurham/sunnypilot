"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import contextlib
import os
import time

from openpilot.common.hardware.hw import Paths
from openpilot.selfdrive.ui.ui_state import ui_state, ChestnutState
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import pick as jetlink_pick
from openpilot.sunnypilot.models.fetcher import get_cached_bundles
from openpilot.sunnypilot.models.helpers import get_active_source, get_selected_bundle, resolve_bundle_by_ref
from openpilot.sunnypilot.models.model_name import DEFAULT_BIG_MODEL, DEFAULT_MODEL
from openpilot.system.ui.lib.multilang import tr


def model_cache_size_mb() -> float:
  """Bytes on disk under the model cache directory, in MB."""
  model_root = Paths.model_root()
  total = 0
  if os.path.isdir(model_root):
    for name in os.listdir(model_root):
      with contextlib.suppress(OSError):
        total += os.path.getsize(os.path.join(model_root, name))
  return total / (1024 ** 2)


def active_source() -> str:
  return get_active_source(chestnut=ui_state.chestnut_present,
                           chestnut_active=ui_state.chestnut_active, chestnut_loading=ui_state.chestnut_loading,
                           offroad=ui_state.is_offroad())


def bundles_for_source(source: str):
  if source == active_source():
    return ui_state.sm["modelManagerSP"].availableBundles
  return get_cached_bundles(ui_state.params, source)


def listed_bundles(source: str):
  """bundles_for_source as a page offers them. fork: for the big model on the phone, only the ones it can run. Upstream's big models
  are compiled for a chestnut, and a few were never published as the ONNX a phone needs."""
  bundles = bundles_for_source(source)
  if source != "chestnut" or jetlink_pick.picked(ui_state.params) is None:
    return bundles
  return [bundle for bundle in bundles if jetlink_adapter.onnx_model(bundle.ref) is not None]


def default_model(source: str) -> str:
  return DEFAULT_BIG_MODEL if source == 'chestnut' else DEFAULT_MODEL


def default_model_name(source: str) -> str:
  return f"{default_model(source)} (Default)"


def picked_names(source: str) -> tuple[str, str]:
  """(internal name, display name) of a slot's pick, or of its default. fork: the display name of one that runs on the phone says so,
  since its pick names the model and not the place (the other is for a row with no room for it); until it names one the place is all
  there is to say."""
  bundle = get_selected_bundle(ui_state.params, source)
  if bundle is None:
    name = default_model_name(source)
    return name, name
  where = jetlink_pick.picked(ui_state.params) if source == "chestnut" else None
  if where is None or bundle.ref in jetlink_pick.NAMES:
    return bundle.internalName, bundle.displayName
  return bundle.internalName, f"{bundle.displayName}, {tr(jetlink_pick.NAMES[where]).lower()}"


def link_state() -> str | None:
  """fork (G40): how the big model does on the phone, one of jetlink_pick.STATES; None unless it is picked to run there."""
  if jetlink_pick.picked(ui_state.params) is None:
    return None
  return jetlink_pick.state(ui_state.jetlink, ui_state.started, ui_state.received_since_started("modelV2"))


def link_progress() -> str:
  """fork: how much of the big model has arrived, parked: here from the internet, on the phone from here, or on the phone from the internet
  when this device could not get it. "" with nothing moving."""
  progress = getattr(ui_state.jetlink, "progress", None) or {}
  args = progress.get("args") or {}
  said = {"downloading": tr("Downloading the big model: {} of {} MB."),
          "upload": tr("Sending the big model to the phone: {} of {} MB."),
          "download": tr("The phone is downloading the big model: {} of {} MB.")}.get(progress.get("code"), "")
  return said.format(args["got_mb"], args["total_mb"]) if said and not ui_state.started and {"got_mb", "total_mb"} <= args.keys() else ""


def big_model_state() -> str | None:
  """'failed' | 'loading' | None, from the same state the icons render, or from the link's for a model on the phone."""
  if (link := link_state()) is not None:
    return link if link in ('failed', 'loading') else None
  return {ChestnutState.UNCOMPILED: 'failed',
          ChestnutState.FAILED: 'failed',
          ChestnutState.LOADING: 'loading'}.get(ui_state.chestnut_state)


def carrying_model() -> tuple[str | None, str | None, str | None]:
  """(source, internal name, display name) of what actually drives. Runner-matched:
  when a Default big cannot carry, stock modeld runs the Default small, never the
  small slot's pick; a custom big has no automatic fallback yet -> (None, None, None).
  A big model on the phone (fork, G40) joins and leaves mid-drive, and the small slot's pick drives whenever it does not."""
  link = link_state()
  source = "chestnut" if link == 'driving' else active_source()
  if source == "chestnut":
    return "chestnut", *picked_names("chestnut")
  if ui_state.chestnut_present and link is None:
    if get_selected_bundle(ui_state.params, "chestnut") is None:
      name = default_model_name("qcom")
      return "qcom", name, name
    return None, None, None
  return "qcom", *picked_names("qcom")


def pick_link(ref: str) -> None:
  """fork (G40): the big model on the phone, picked on either page. A chestnut's model still downloading would take the
  pick's place when it finishes, so it is called off."""
  if resolve_bundle_by_ref(ui_state.params.get("ModelManager_DownloadRef"), {"chestnut": bundles_for_source("chestnut")}):
    ui_state.params.remove("ModelManager_DownloadRef")
  jetlink_pick.pick(ui_state.params, ref)
  ui_state.jetlink = jetlink_adapter.status()  # now, not at the params thread's next look: without one the page says it failed


def queued_name(current_ref) -> str | None:
  ref = ui_state.params.get("ModelManager_DownloadRef")
  if ref and ref != current_ref:
    source_bundles = {source: bundles_for_source(source) for source in ("qcom", "chestnut")}
    if resolved := resolve_bundle_by_ref(ref, source_bundles):
      return resolved[0].internalName
  return None


def model_info() -> tuple[str, str, str]:
  """returns (active source, active model name, other model name)

  Names come from the params slots, never modelManagerSP.activeBundle — the
  manager republishes a tick after a chestnut change, so the stale bundle
  would flash the wrong model."""
  source = "chestnut" if link_state() == 'driving' else active_source()
  other = "qcom" if source == "chestnut" else "chestnut"
  return source, picked_names(source)[1], picked_names(other)[1]


# mirrors the manager's ModelCache keys; the manager restamps them on a successful fetch
MODEL_SYNC_KEYS = ("ModelManager_LastSyncTime", "ModelManager_LastSyncTime_Chestnut")
MODEL_SYNC_TIMEOUT = 20.0


def refresh_model_list() -> None:
  # zeroing the sync keys makes the manager refetch each manifest on its next tick
  for key in MODEL_SYNC_KEYS:
    ui_state.params.put(key, 0)


def refresh_in_progress(started_at: float | None) -> bool:
  """Whether a user refresh is still outstanding. A failed fetch never restamps the
  sync keys, so the spinner is bounded by MODEL_SYNC_TIMEOUT rather than sticking."""
  if started_at is None or time.monotonic() - started_at > MODEL_SYNC_TIMEOUT:
    return False
  return not all(ui_state.params.get(key) for key in MODEL_SYNC_KEYS)
