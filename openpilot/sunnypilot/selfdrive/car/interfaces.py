"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import Any

from opendbc.car import structs
from opendbc.car.interfaces import CarInterfaceBase
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.fork.cruise_prefs import remove_unless_preserved
from openpilot.sunnypilot.fork.hyundai_settings import (LEGACY_BRAKE_KEY, LEGACY_PEDAL_KEY, LEGACY_SHAPING_KEY,
                                                       car_layer_overrides, migrate_hyundai_settings, resolve_state)
from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.helpers import get_nn_model_path
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import set_speed_limit_assist_availability

from openpilot.sunnypilot.sunnylink.statsd import STATSLOGSP


def _enforce_torque_lateral_control(CP: structs.CarParams, params: Params | None = None, enabled: bool = False) -> bool:
  if params is None:
    params = Params()

  if CP.steerControlType != structs.CarParams.SteerControlType.angle:
    enabled = params.get_bool("EnforceTorqueControl")

  return enabled


def _initialize_neural_network_lateral_control(CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                                               params: Params | None = None, enabled: bool = False) -> bool:
  if params is None:
    params = Params()

  nnlc_model_path, nnlc_model_name, exact_match = get_nn_model_path(CP)

  if nnlc_model_name == "MOCK":
    cloudlog.error({"nnlc event": "car doesn't match any Neural Network model"})

  if nnlc_model_name != "MOCK" and CP.steerControlType != structs.CarParams.SteerControlType.angle:
    enabled = params.get_bool("NeuralNetworkLateralControl")

  CP_SP.neuralNetworkLateralControl.model.path = nnlc_model_path
  CP_SP.neuralNetworkLateralControl.model.name = nnlc_model_name
  CP_SP.neuralNetworkLateralControl.fuzzyFingerprint = not exact_match

  return enabled


def _initialize_intelligent_cruise_button_management(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  icbm_enabled = params.get_bool("IntelligentCruiseButtonManagement")
  if icbm_enabled and CP_SP.intelligentCruiseButtonManagementAvailable and not CP.openpilotLongitudinalControl:
    CP_SP.pcmCruiseSpeed = False


def _initialize_torque_lateral_control(CI: CarInterfaceBase, CP: structs.CarParams, enforce_torque: bool, nnlc_enabled: bool) -> None:
  if nnlc_enabled or enforce_torque:
    CI.configure_torque_tune(CP.carFingerprint, CP.lateralTuning)


def _cleanup_unsupported_params(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  if params.get_bool("LateralJerkTorqueController") and params.get_bool("NeuralNetworkLateralControl"):
    cloudlog.warning("LateralJerkTorqueController and NeuralNetworkLateralControl both enabled, disabling both")
    params.put_bool("LateralJerkTorqueController", False, block=True)
    params.put_bool("NeuralNetworkLateralControl", False, block=True)

  if CP.steerControlType == structs.CarParams.SteerControlType.angle:
    cloudlog.warning("SteerControlType is angle, cleaning up params")
    params.remove("NeuralNetworkLateralControl")
    params.remove("EnforceTorqueControl")
    params.remove("LateralJerkTorqueController")

  if not CP_SP.intelligentCruiseButtonManagementAvailable or CP.openpilotLongitudinalControl:
    cloudlog.warning("ICBM not available or openpilot Longitudinal Control enabled, cleaning up params")
    params.remove("IntelligentCruiseButtonManagement")

  if not CP.openpilotLongitudinalControl and CP_SP.pcmCruiseSpeed:
    # fork #30: these are the owner's stored cruise preferences. Keep them when longitudinal is
    # only transiently unavailable (pedal interceptor disarmed for an ignition); the consumers
    # are already gated on longitudinal being active, so nothing reads them while unavailable.
    cloudlog.warning("openpilot Longitudinal Control and ICBM not available, cleaning up params")
    for key in ("CustomAccIncrementsEnabled", "SmartCruiseControlVision", "SmartCruiseControlMap"):
      remove_unless_preserved(params, key)

  set_speed_limit_assist_availability(CP, CP_SP, params)


def setup_interfaces(CI: CarInterfaceBase, params: Params | None = None) -> None:
  enforce_torque = _enforce_torque_lateral_control(CI.CP, params)
  nnlc_enabled = _initialize_neural_network_lateral_control(CI.CP, CI.CP_SP, params)
  _initialize_intelligent_cruise_button_management(CI.CP, CI.CP_SP, params)
  _initialize_torque_lateral_control(CI, CI.CP, enforce_torque, nnlc_enabled)
  _cleanup_unsupported_params(CI.CP, CI.CP_SP)

  try:
    STATSLOGSP.raw('sunnypilot.car_params', CI.CP.to_dict())
  except RuntimeError:
    pass  # to_dict fails on macOS due to library issues.
  # STATSLOGSP.raw('sunnypilot_params.car_params_sp', CP_SP.to_dict()) # https://github.com/sunnypilot/opendbc/pull/361


def initialize_params(params) -> list[dict[str, Any]]:
  # fork (0046): one-time migration of the legacy pair / misnamed shaping key into the new keys.
  # It writes only when the new key is absent; a fresh device (neither legacy key present) keeps the
  # defaults.  Failure is never fatal: the resolver below falls back to the legacy values either way.
  migrate_hyundai_settings(params)
  hyundai = car_layer_overrides(resolve_state(params))

  keys: list = []

  # hyundai
  keys.extend([
    "HyundaiLongitudinalTuning",
  ])

  # subaru
  keys.extend([
    "SubaruStopAndGo",
    "SubaruStopAndGoManualParkingBrake",
  ])

  # tesla
  keys.extend([
    "TeslaCoopSteering",
    "TeslaMadsScreenButton",
  ])

  # toyota
  keys.extend([
    "ToyotaEnforceStockLongitudinal",
    "ToyotaStopAndGoHack",
    "ToyotaTSS2Smooth",
  ])

  params_list = [{k: params.get(k, return_default=True)} for k in keys]

  # fork (0046): the pedal master is owned by HyundaiLongitudinalMode (Stock / Comma pedal /
  # Pedal + FCA11).  initialize_params() is still the ONLY feed into opendbc setup_interfaces, so
  # the resolved boolean is handed over under the legacy key name the car layer reads.  The resolver
  # is defensive: a stale libparams (new key unknown) derives the same value from the legacy pair.
  params_list.append({"HyundaiGasInterceptor": hyundai[LEGACY_PEDAL_KEY]})

  # fork: optional pedal CAN ID dialect override (auto/standard/remapped). Same stale-libparams hazard; missing -> "auto"
  # (opendbc treats an absent key as auto, i.e. whichever pedal dialect the fingerprint saw, standard preferred).
  try:
    params_list.append({"HyundaiGasInterceptorIDSet": params.get("HyundaiGasInterceptorIDSet", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiGasInterceptorIDSet param unknown to libparams (not rebuilt?); using auto pedal ID detection")

  # fork (0046): FCA11 braking is mode 2 (Pedal + FCA11) of HyundaiLongitudinalMode.  Same single
  # feed, same defensive resolver: the car layer receives the legacy key name it already reads.
  params_list.append({"HyundaiFca11Brake": hyundai[LEGACY_BRAKE_KEY]})

  # fork (0044/0046): FCA11 brake-SHAPING law.  The user-facing key is now HyundaiFca11Shaping; the
  # historical HyundaiFca11AffineGain is the fallback until the one-time shim writes the new key.
  # The car layer still receives the value under the old name because its dataclass field and capnp
  # ordinal @7 are a wire contract.  Same defensive resolver as the sibling keys: a missing value is
  # OFF, never a raise.  Takes effect at the next ignition.
  params_list.append({"HyundaiFca11AffineGain": hyundai[LEGACY_SHAPING_KEY]})

  # fork (0045): FCA11 SHADOW mode. Same stale-libparams guard: a missing key leaves Shadow off. When ON, opendbc
  # setup_interfaces keeps the wire OLD-LAW (HyundaiFca11Brake as today, shaping forced off) and the FCA11 module computes +
  # logs V3 alongside (never sent). Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiFca11Shadow": params.get("HyundaiFca11Shadow", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiFca11Shadow param unknown to libparams (not rebuilt?); FCA11 shadow mode stays disabled")

  # fork (18x): dynamic-release build of the FCA11 law. Same stale-libparams guard: a missing key leaves the build OFF
  # (the deployed law + the three unconditional 18x rules). Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiFca11DynamicBrakes": params.get("HyundaiFca11DynamicBrakes", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiFca11DynamicBrakes param unknown to libparams (not rebuilt?); the dynamic release stays OFF")

  # PROPOSAL (0045, OWNER DECISION): the pedal-fault guard mode (HyundaiFca11PedalGuard, INT, default "0" = the deployed
  # fail-closed rule). Same stale-libparams guard as the siblings: a missing/junk value leaves the guard OFF, i.e. the
  # deployed behaviour, never raises. It only ever WEAKENS a fail-closed latch for a bounded window / frame count, so it
  # must stay 0 until the owner signs off; opendbc mirrors the value into the panda's safetyParam bits 4096/8192.
  try:
    params_list.append({"HyundaiFca11PedalGuard": params.get("HyundaiFca11PedalGuard", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiFca11PedalGuard param unknown to libparams (not rebuilt?); the pedal-fault guard stays OFF (deployed rule)")
  # fork (0056, TEST SETTING): the FCA11 standstill clamp. Same stale-libparams guard as the siblings: a missing key leaves
  # the clamp OFF (today's law). opendbc setup_interfaces writes CP_SP.fca11StandstillClamp only with HyundaiFca11Brake
  # ON and Shadow OFF; the car layer additionally requires the continuous law. Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiFca11StandstillClamp": params.get("HyundaiFca11StandstillClamp", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiFca11StandstillClamp param unknown to libparams (not rebuilt?); the standstill clamp stays OFF")
  # fork (0057, TEST SETTING): "Stronger Hold At Stops" (INT 0 Off / 1 On / 2 Parked test). Same stale-libparams guard as
  # the siblings: a missing key leaves it OFF (today's law). opendbc setup_interfaces writes CP_SP.fca11StrongHold only
  # with HyundaiFca11Brake ON and Shadow OFF and only for 1 or 2; the car layer additionally requires the continuous law.
  # Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiFca11StrongHold": params.get("HyundaiFca11StrongHold", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiFca11StrongHold param unknown to libparams (not rebuilt?); the stronger hold stays OFF")
  # fork (17c delivery): measured-inverse pedal law for negative asks + a pedal-path ask filter. Same stale-libparams
  # guard: a missing key leaves the law OFF (the deployed linear law). Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiPedalDeliveryLaw": params.get("HyundaiPedalDeliveryLaw", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiPedalDeliveryLaw param unknown to libparams (not rebuilt?); the deployed pedal law stays active")
  # fork (0042 rise-lag): rise-only first-order lag on the accel ask. Same stale-libparams guard: a missing key leaves
  # the lag OFF (the deployed pedal path). Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiGasRiseLag": params.get("HyundaiGasRiseLag", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiGasRiseLag param unknown to libparams (not rebuilt?); the ask lag stays OFF")
  # fork (0047 hold-fit): the pedal law's hold feedforward re-measured from the car's logs. Same stale-libparams guard:
  # a missing key leaves the fitted table OFF (the deployed hold, byte for byte). Takes effect at the next ignition.
  try:
    params_list.append({"HyundaiPedalHoldFit": params.get("HyundaiPedalHoldFit", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("HyundaiPedalHoldFit param unknown to libparams (not rebuilt?); the deployed hold table stays active")
  # fork (0063 cruise delivery): the refitted cruise pedal map + GasTrim forced off + the planner's 0.35-cap ceiling. Same
  # stale-libparams guard: a missing key leaves the lane OFF (today's law and trim). Takes effect at the next ignition.
  try:
    params_list.append({"CruiseDeliveryMap": params.get("CruiseDeliveryMap", return_default=True)})
  except UnknownKeyName:
    cloudlog.warning("CruiseDeliveryMap param unknown to libparams (not rebuilt?); the deployed pedal law and GasTrim stay active")

  return params_list
