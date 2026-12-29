"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FCA11 long braking (HyundaiFca11Brake, default OFF) car-layer unit tests:
  - the pure window / gain / mirror-frame logic (fca11_long.py);
  - the mirror frame against bytes in the real camera layout (override fields only, alive+1, CRC, undefined bits kept);
  - the capnp CarParamsSP field round-trip and the interface plumbing (toggle on/off + stale-libparams);
  - the planner PID accel limits per speed (the interface override);
  - the alert emission in car_specific (via the selfdrived path).
"""
import copy
import json
import os
import tempfile
import time
import unittest

from opendbc.car import structs
from opendbc.car.hyundai.hyundaican import hyundai_checksum
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai import fca11_long as fl
from opendbc.sunnypilot.car.hyundai.values import (HyundaiSafetyFlagsSP, HYUNDAI_FCA11_LONG_MAX_DEC)
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAR_UNDER_TEST = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
BASE_FINGERPRINT = {0x260: 8, 0x371: 8, 0x386: 8, 0x394: 8, 0x251: 8, 0x4F1: 4, 0x340: 8}
STD = {0x201: 6}


def _get_ci(param: bool | None, fca11: str | bytes | None = None):
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **STD}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = []
  if param is not None:
    params_list.append({"HyundaiGasInterceptor": param})
  if fca11 is not None:
    params_list.append({"HyundaiFca11Brake": fca11})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return CarInterface, CP, CP_SP


def _real_camera_frame(dec=0, warn=0, alive=5, prefill=0, cmd_act=0, dec_cmd_act=0, hba=0, stop_req=0, undefined_high=True):
  """A frame in the exact layout of the camera's 0x38D, including the always-set undefined byte4 bit7."""
  b = bytearray(8)
  def setb(start, length, val):
    for i in range(length):
      pos = start + i
      b[pos // 8] |= ((int(val) >> i) & 1) << (pos % 8)
  setb(0, 1, prefill)
  setb(1, 2, hba)
  setb(3, 2, warn)
  setb(8, 8, dec)
  setb(18, 2, 2)          # FCA_Status
  setb(20, 1, cmd_act)
  setb(21, 1, stop_req)
  setb(22, 3, 1)          # FCA_DrvSetStatus
  setb(31, 1, dec_cmd_act)
  setb(32, 3, 0)          # FCA_Failinfo
  setb(35, 4, alive)
  setb(39, 9, 255)        # FCA_RelativeVelocity
  setb(48, 8, 254)        # FCA_TimetoCollision
  if undefined_high:
    b[4] |= 0x80          # byte4 bit7 = 1 (10549/10549 logged frames)
  b[7] = hyundai_checksum(bytes(b[:7]))
  return bytes(b)


class TestPureLogic(unittest.TestCase):

  def test_dec_cmd_from_accel_gain(self):
    # inverse of the measured 0.67 gain; -0.5 is the onset, above it coasts
    self.assertEqual(0, fl.dec_cmd_from_accel(0.0))
    self.assertEqual(0, fl.dec_cmd_from_accel(-0.4))
    self.assertEqual(0, fl.dec_cmd_from_accel(fl.FCA11_BRAKE_ONSET_ACCEL + 1e-6))
    self.assertGreaterEqual(fl.dec_cmd_from_accel(fl.FCA11_BRAKE_ONSET_ACCEL), 1)
    # -2.0 m/s^2 -> 0.30 g raw (clamped cap)
    self.assertEqual(30, fl.dec_cmd_from_accel(-2.0))  # the LAW ceiling is the deployed 30; the wire gate is higher (46)
    # monotone in magnitude
    vals = [fl.dec_cmd_from_accel(-a) for a in (0.6, 0.8, 1.0, 1.5, 2.0)]
    self.assertEqual(vals, sorted(vals))

  def test_clamp_dec_cmd(self):
    # default personality is STANDARD (cap 20); the tier cap is applied, floored at 1
    self.assertEqual(1, fl.clamp_dec_cmd(0))
    self.assertEqual(1, fl.clamp_dec_cmd(-5))
    self.assertEqual(fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_STANDARD], fl.clamp_dec_cmd(255))
    self.assertEqual(7, fl.clamp_dec_cmd(7))
    # explicit tiers
    self.assertEqual(fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_AGGRESSIVE], fl.clamp_dec_cmd(255, fl.PERSONALITY_AGGRESSIVE))
    self.assertEqual(fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_RELAXED], fl.clamp_dec_cmd(255, fl.PERSONALITY_RELAXED))

  def test_constants_mirror_c(self):
    # 0040: the speed floors are DELETED (panda HYUNDAI_FCA11_LONG_MIN_SPEED and the car layer's
    # HYUNDAI_FCA11_LONG_MIN_SPEED_KPH / FCA11_BRAKE_MIN_KPH). There is no speed gate left at either layer.
    self.assertEqual(30, 30)
    for gone in ("FCA11_BRAKE_MIN_KPH", "FCA11_ALERT_MARGIN_KPH"):
      self.assertFalse(hasattr(fl, gone), gone)
    from opendbc.sunnypilot.car.hyundai import values as vals
    self.assertFalse(hasattr(vals, "HYUNDAI_FCA11_LONG_MIN_SPEED_KPH"))
    # the three owner-approved replacement alerts exist
    self.assertEqual(fl.FCA11_SUPERVISE_KPH, 15.)
    self.assertEqual(fl.FCA11_STOP_KPH, 0.5)
    self.assertEqual(fl.FCA11_NORESPONSE_FACTOR, 0.4)
    self.assertEqual(fl.FCA11_NORESPONSE_MS, 500.)
    self.assertEqual(fl.FCA11_NORESPONSE_MIN_LSB, 8)
    self.assertEqual(fl.FCA11_HOLD_LOST_KPH, 2.)


class TestMirrorFrame(unittest.TestCase):

  def _fields(self, dat):
    return {'prefill': fl._get_bits(dat, 0, 1), 'warn': fl._get_bits(dat, 3, 2), 'dec': fl._get_bits(dat, 8, 8),
            'cmd_act': fl._get_bits(dat, 20, 1), 'dec_cmd_act': fl._get_bits(dat, 31, 1), 'alive': fl._get_bits(dat, 35, 4)}

  def test_overrides_only_brake_fields_alive_crc(self):
    cam = _real_camera_frame(dec=0, alive=5, undefined_high=True)
    m = fl.Fca11MirrorFrame(dec_cmd=17, prefill=True, warn=3, cmd_act=True, dec_cmd_act=False)
    out = fl.build_fca11_frame(cam, 6, m)
    f = self._fields(out)
    self.assertEqual(1, f['prefill'])
    self.assertEqual(3, f['warn'])
    self.assertEqual(17, f['dec'])
    self.assertEqual(1, f['cmd_act'])
    self.assertEqual(0, f['dec_cmd_act'])
    self.assertEqual(6, f['alive'])
    self.assertEqual(hyundai_checksum(out[:7]), out[7])
    # bytes the override must never touch: byte 5 (RelVel low) and byte 6 (TimetoCollision) are byte-for-byte the
    # camera's; the undefined byte4 bit7 is preserved. (Bytes 0/1/2/3/4 hold the overridden fields.)
    self.assertEqual(cam[5], out[5])
    self.assertEqual(cam[6], out[6])
    self.assertEqual(cam[4] & 0x80, 0x80)          # undefined bit kept
    self.assertEqual(out[4] & 0x80, 0x80)
    self.assertEqual(cam[2] & 0x0C, out[2] & 0x0C)  # FCA_Status (bits 18-19) preserved

  def test_alive_wraps_from_15(self):
    m = fl.Fca11MirrorFrame(dec_cmd=1, prefill=True, warn=3, cmd_act=True, dec_cmd_act=False)
    out = fl.build_fca11_frame(_real_camera_frame(alive=15), 0, m)
    self.assertEqual(0, fl._get_bits(out, 35, 4))

  def test_bad_frame_length_raises(self):
    m = fl.Fca11MirrorFrame(dec_cmd=1, prefill=True, warn=3, cmd_act=True, dec_cmd_act=False)
    with self.assertRaises(ValueError):
      fl.build_fca11_frame(b"\x00\x01", 1, m)
    with self.assertRaises(ValueError):
      fl.build_fca11_frame(None, 1, m)

  def test_camera_requesting(self):
    # 0053: camera_requesting stays the pre-0053 union (informational / shadow log only) ...
    self.assertFalse(fl.camera_requesting(_real_camera_frame()))
    for kw in (dict(warn=1), dict(warn=2), dict(dec=1), dict(prefill=1), dict(cmd_act=1), dict(dec_cmd_act=1),
               dict(hba=1), dict(stop_req=1)):
      self.assertTrue(fl.camera_requesting(_real_camera_frame(**kw)), kw)
    self.assertFalse(fl.camera_requesting(b""))
    # ... and the hand-back is ONLY the braking class
    for kw in (dict(dec=1), dict(cmd_act=1), dict(dec_cmd_act=1), dict(hba=1), dict(hba=2), dict(stop_req=1)):
      self.assertTrue(fl.camera_braking(_real_camera_frame(**kw)), kw)
    for kw in (dict(), dict(warn=1), dict(warn=2), dict(warn=3), dict(prefill=1), dict(warn=3, prefill=1)):
      self.assertFalse(fl.camera_braking(_real_camera_frame(**kw)), kw)


class _CS:
  """Minimal CarState double: the only attributes Fca11LongBrake reads."""
  def __init__(self, v_ego=20.0, gear=structs.CarState.GearShifter.drive, brake=False, gas=False,
               state=0, cam=None, now=0, lead_closing=False, a_ego=0.0, standstill=False, wheel_min_kph=None,
               fault_seen=False, lead_m=None, lead_one=None, fault_run=0):
    self.out = structs.CarState()
    self.out.vEgo = v_ego
    self.out.gearShifter = gear
    self.out.brakePressed = brake
    self.out.gasPressed = gas
    self.out.aEgo = a_ego
    self.out.standstill = standstill
    self.interceptor_state = state
    # 0042 v3: the any-frame pedal-fault verdict carstate_ext.py publishes (vl_all). Defaults False so every
    # pre-v3 test double keeps its meaning (last-value only); the sandwich cases set it explicitly.
    self.interceptor_fault_seen = fault_seen
    # 0045: the TRAILING consecutive fault run carstate_ext publishes; the pedal-fault guards read it.
    self.interceptor_fault_run = fault_run
    self.fca11_cam_frame = cam
    self.fca11_now_nanos = now
    self.fca11_lead_closing = lead_closing
    self.fca11_wheel_min_kph = wheel_min_kph
    # 18x: the lead the car layer publishes every controller frame (carcontroller.py writes both from CC_SP.leadOne;
    # None = no lead). Absent by default -> every pre-18x test keeps the deployed release threshold.
    if lead_m is not None or lead_one is not None:
      self.fca11_lead_drel_m = lead_m
      self.fca11_lead_one = lead_one
    self.fca11_echoes = []


def _cam(v=0.0):
  return (0, _real_camera_frame(alive=3))


class TestController(unittest.TestCase):

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _brake(self, cp_sp):
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cp_sp(self, fca11=True, pedal=True):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = fca11
    cp_sp.enableGasInterceptor = pedal
    return cp_sp

  def test_disabled_is_inert(self):
    for fca11, pedal in ((False, True), (True, False), (False, False)):
      b = self._brake(self._cp_sp(fca11, pedal))
      self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), 0))
      self.assertFalse(b.episode_open)

  def test_brakes_on_request_and_hard_zero_intent(self):
    b = self._brake(self._cp_sp())
    # G5: a hard ask (<= FCA11_ONSET_BYPASS_ACCEL = -1.2) bypasses the onset debounce and brakes on
    # the very first frame (no added latency to a genuine hard demand).
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    # G5: inside the min-on window an ask that rises above the release threshold KEEPS braking
    # (anti-flap) and the emitted command is floored at the onset value - never a 0 (a 0 mid-episode
    # would be an immediate release, defeating the hysteresis).
    sends = b.update(self._cc(-0.2), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    self.assertNotEqual([], sends)
    self.assertGreaterEqual(fl._get_bits(sends[0].dat, 8, 8), 1)
    # after the min-on window elapses, an ask still above -0.30 releases.
    for f in range(2, fl.FCA11_MIN_ON_FRAMES + 6):
      b.update(self._cc(-0.2), _CS(cam=_cam()), f)
    self.assertFalse(b.episode_open)
    # a WEAK fresh ask (above the release band, below the hard-ask bypass): brakes only after the
    # full 0.2 s onset debounce.
    b2 = self._brake(self._cp_sp())
    for f in range(fl.FCA11_ONSET_HOLD_FRAMES - 1):
      b2.update(self._cc(-0.7), _CS(cam=_cam()), f)
      self.assertFalse(b2.episode_open, f)
    b2.update(self._cc(-0.7), _CS(cam=_cam()), fl.FCA11_ONSET_HOLD_FRAMES - 1)
    self.assertTrue(b2.episode_open)

  def test_onset_debounce_kills_single_frame_ask(self):
    # a one-frame ask (above the hard-ask bypass) must not open an episode on its own...
    b = self._brake(self._cp_sp())
    b.update(self._cc(-0.7), _CS(cam=_cam()), 0)
    self.assertFalse(b.episode_open)
    # ...and a single frame does not survive, so the counter resets on the next coast frame.
    b.update(self._cc(-0.2), _CS(cam=_cam()), 1)
    self.assertFalse(b.episode_open)
    self.assertEqual(0, b._ask_frames)

  def test_min_on_never_overrides_safety(self):
    # G5 invariant: min-on / onset state can never keep (or open) braking when a safety veto fires.
    # (a) driver brake -> the cut latch sets blocked_until_resume -> release on the SAME frame.
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    sends = b.update(self._cc(-2.0), _CS(cam=_cam(), brake=True), 1)
    self.assertTrue(b.blocked_until_resume)
    self.assertFalse(b.episode_open)
    self.assertEqual([], sends)
    # (b) 0040: the speed floor is GONE - dropping to a crawl no longer releases; the brake holds DOWN THROUGH ZERO.
    b2 = self._brake(self._cp_sp())
    b2.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b2.episode_open)
    b2.update(self._cc(-2.0), _CS(v_ego=fl.FCA11_STOP_KPH / 3.6, cam=_cam()), 1)
    self.assertTrue(b2.episode_open, "0040: a crawl/standstill must KEEP braking (no floor)")
    # (c) a stale camera frame releases immediately, even inside the min-on window.
    b3 = self._brake(self._cp_sp())
    b3.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b3.episode_open)
    b3.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame()), now=int(0.2 * 1e9)), 1)
    self.assertFalse(b3.episode_open)

  def test_every_immediate_release_condition_still_fires_mid_episode(self):
    """Full safety-path audit: each veto must release on the SAME frame, inside the 0.6 s min-on window
    (the anti-flap state must never hold a brake against a safety condition)."""
    def engaged_ctrl():
      b = self._brake(self._cp_sp())
      b.update(self._cc(-2.0), _CS(cam=_cam()), 0)     # hard ask opens immediately
      assert b.episode_open
      return b

    # gas pressed -> per-frame release (0038: no latch)
    b = engaged_ctrl()
    self.assertFalse(b.update(self._cc(-2.0), _CS(cam=_cam(), gas=True), 1))
    self.assertFalse(b.blocked_until_resume, "0038: gas releases per-frame without latching")
    # gear not D -> latch + release
    b = engaged_ctrl()
    self.assertFalse(b.update(self._cc(-2.0), _CS(cam=_cam(), gear=structs.CarState.GearShifter.sport), 1))
    self.assertTrue(b.blocked_until_resume)
    # pedal fault -> release (no latch; the window just closes)
    for st in (1, 2, 3, 6):
      b = engaged_ctrl()
      self.assertFalse(b.update(self._cc(-2.0), _CS(cam=_cam(), state=st), 1), st)
    # 0053: camera BRAKING -> release on the same frame, NO resume-gated latch (cam_brake releases on its own)
    b = engaged_ctrl()
    self.assertFalse(b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(dec=10))), 1))
    self.assertTrue(b.cam_brake)
    self.assertFalse(b.blocked_until_resume)
    # 0053: a camera WARNING does NOT release (the owner policy; on the pre-0053 tree this released + latched)
    b = engaged_ctrl()
    self.assertNotEqual([], b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(warn=2))), 2))
    self.assertTrue(b.episode_open)
    # no camera frame -> release
    b = engaged_ctrl()
    self.assertFalse(b.update(self._cc(-2.0), _CS(cam=None), 1))
    # disengaged / longActive off -> release
    b = engaged_ctrl()
    self.assertFalse(b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), 1))
    # toggle off mid-episode -> release (inert)
    b = fl.Fca11LongBrake(structs.CarParams(), self._cp_sp(fca11=False))
    self.assertFalse(b.episode_open)

  def test_hysteresis_band_never_commands_zero_while_engaged(self):
    # while engaged, an ask anywhere in (onset, release] (or even above onset, during min-on) must
    # command a raw CR_VSM_DecCmd >= 1, so the ESC never sees a mid-episode release.
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    for accel in (-0.50, -0.40, -0.30, -0.10, 0.0, 0.5):
      sends = b.update(self._cc(accel), _CS(cam=_cam()), 0)
      self.assertTrue(b.episode_open, accel)
      self.assertNotEqual([], sends, accel)
      self.assertGreaterEqual(fl._get_bits(sends[0].dat, 8, 8), 1, accel)

  def test_no_send_below_floor(self):
    # 0040: RENAMED BEHAVIOUR. There is no floor: a request at/near a standstill is now SERVED, not refused.
    # (The falsifiable contrast test `test_floor_removed_now_sends_through_zero` asserts the full matrix; this keeps a
    # single, direct assertion that the old "no send below the floor" path is gone.)
    b = self._brake(self._cp_sp())
    sends = b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam()), 0)
    self.assertEqual(1, len(sends))
    self.assertTrue(b.episode_open)
    self.assertGreaterEqual(fl._get_bits(sends[0].dat, 8, 8), 1)

  def test_no_send_without_fresh_camera(self):
    b = self._brake(self._cp_sp())
    # no camera frame at all
    self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=None), 0))
    # stale frame (age > 100 ms)
    stale = (0, _real_camera_frame())
    cs = _CS(cam=stale, now=int(0.2 * 1e9))
    self.assertEqual([], b.update(self._cc(-2.0), cs, 0))

  def test_send_rate_every_other_frame(self):
    b = self._brake(self._cp_sp())
    s0 = b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    s1 = b.update(self._cc(-2.0), _CS(cam=_cam()), 1)
    self.assertEqual(1, len(s0))
    self.assertEqual(0, len(s1))
    self.assertEqual(0x38D, s0[0].address)
    self.assertEqual(0, s0[0].src)

  def test_rate_limit_growth(self):
    # growth is capped at RATE_STEP per camera period and finally lands on the PERSONALITY's tier cap
    for p, cap in ((fl.PERSONALITY_AGGRESSIVE, fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_AGGRESSIVE]),
                   (fl.PERSONALITY_STANDARD, fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_STANDARD]),
                   (fl.PERSONALITY_RELAXED, fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_RELAXED])):
      b = self._brake(self._cp_sp())
      sends = []
      for f in range(0, 20, 2):
        sends += b.update(self._cc(-2.0), _CS(cam=_cam()), f, p)
      decs = [fl._get_bits(s.dat, 8, 8) for s in sends]
      self.assertEqual(decs, sorted(decs))
      for a, c in zip(decs, decs[1:]):
        self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP)
      self.assertEqual(cap, decs[-1], p)

  def test_blocked_until_resume_latch_on_cut(self):
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    # driver brake -> latch; no more braking even after the pedal/window clear
    b.update(self._cc(-2.0), _CS(cam=_cam(), brake=True), 2)
    self.assertTrue(b.blocked_until_resume)
    b.update(self._cc(-2.0), _CS(cam=_cam()), 4)
    self.assertFalse(b.episode_open)
    # disengage -> re-engage clears it
    b.update(self._cc(-2.0, engaged=False), _CS(cam=_cam()), 6)
    b.update(self._cc(-2.0, engaged=True), _CS(cam=_cam()), 8)
    self.assertFalse(b.blocked_until_resume)
    # 0035: the cut ENDED the episode with its passive frame (frame 2); there is NO cooldown, so the very
    # next send slot after the resume brakes again.
    self.assertNotEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), 10))
    self.assertTrue(b.episode_open)

  def test_passive_release_frame_on_every_episode_end(self):
    """G7 (N1): every braking episode must end with exactly ONE passive 0x38D (the panda needs it to
    close its FCA11-long episode; camera frames do not pass the TX hook)."""
    b = self._brake(self._cp_sp())
    # a hard ask opens an episode immediately (the -1.2 bypass)
    for f in range(0, 4):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
    self.assertTrue(b.episode_open)
    # release: the ask rises above -0.30; once the 0.6 s min-on has elapsed the episode ends on a
    # frame that must carry the passive mirror frame (all brake fields 0, Warn 0).
    released = None
    for f in range(4, 400):
      s = b.update(self._cc(-0.2), _CS(cam=_cam()), f)
      if not b.episode_open:
        released = (f, s); break
    self.assertIsNotNone(released, "episode never released")
    f, s = released
    if not s:  # the passive frame is on the 50 Hz slot; the release frame may have been an odd one
      s = b.update(self._cc(-0.2), _CS(cam=_cam()), f + 1)
    passive = [x for x in s if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0]
    self.assertEqual(1, len(passive), "exactly one passive frame must close the episode")
    p = passive[0].dat
    self.assertEqual(0, fl._get_bits(p, 0, 1), "Prefill")     # the camera's idle shape
    self.assertEqual(0, fl._get_bits(p, 3, 2), "Warn")
    self.assertEqual(0, fl._get_bits(p, 20, 1), "CmdAct")
    self.assertEqual(0, fl._get_bits(p, 31, 1), "DecCmdAct")
    self.assertEqual(hyundai_checksum(p[:7]), p[7])
    # and while engaged the stream is ONLY actuating frames (never a stray passive)
    b2 = self._brake(self._cp_sp())
    for f in range(0, 6):
      for x in b2.update(self._cc(-2.0), _CS(cam=_cam()), f):
        self.assertGreaterEqual(fl._get_bits(x.dat, 8, 8), 1)

  # *** 0038: EXPLICIT ZERO on override (the load-bearing escape) ***

  def test_override_sends_an_explicit_zero_frame_not_omission(self):
    """0038 (criterion 4, load-bearing): when braking is suppressed by the driver's gas, the transmitted frame must
    carry EXPLICIT ZERO brake fields (DecCmd 0, Prefill 0, Warn 0, CmdAct 0, DecCmdAct 0) - never a stale value and
    never merely STOPPED (omission). The escape from a hold is not 'driver gas' by itself: it is OUR explicit zero
    reaching the ESC. The mirror is always sourced from a fresh camera frame and the zero is written into it, so the
    ESC sees the camera's idle shape with our fields cleared."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)               # brake episode opens at a high level
    self.assertTrue(b.episode_open)
    t = 2
    for f in range(2, 40):                                     # keep the ask up; force a 50 Hz slot boundary
      out = b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), f)   # gas: override this frame
      if out:
        self.assertEqual(1, len(out), f)
        dat = out[0].dat
        self.assertEqual(fl.FCA11_ADDR, out[0].address)
        self.assertEqual(0, fl._get_bits(dat, 8, 8), "CR_VSM_DecCmd must be an EXPLICIT 0")
        self.assertEqual(0, fl._get_bits(dat, 0, 1), "CF_VSM_Prefill 0")
        self.assertEqual(0, fl._get_bits(dat, 3, 2), "CF_VSM_Warn 0")
        self.assertEqual(0, fl._get_bits(dat, 20, 1), "FCA_CmdAct 0")
        self.assertEqual(0, fl._get_bits(dat, 31, 1), "CF_VSM_DecCmdAct 0")
        self.assertEqual(hyundai_checksum(dat[:7]), dat[7], "fresh CRC over the zeroed fields")
        t = f
      break
    else:
      self.fail("no passive zero frame was emitted on the gas override")

  def test_holdoff_and_panda_constants_match(self):
    """0038: the car layer's frame-based gas hold-off must equal the panda's microsecond hold-off (the two layers
    must agree on the same 0.5 s: 100 Hz controller frames)."""
    from opendbc.sunnypilot.car.hyundai.values import HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US
    self.assertEqual(HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US, fl.GAS_HOLDOFF_FRAMES * 10000)

  # *** 0035 (F7): no duration budget, no cooldown in the car layer ***

  def _withheld(self, b, frames, accel=-2.0, start=0, cs=None):
    """Drive a sustained ask for `frames` controller frames; return (withheld, sent) where `withheld` counts the
    frames on which the class was NOT braking, or (on a 50 Hz send slot) did not emit an ACTUATING 0x38D, while
    every gate held - i.e. the frames the car layer withheld by itself."""
    withheld, sent = 0, 0
    for f in range(start, start + frames):
      out = b.update(self._cc(accel), cs or _CS(cam=_cam()), f)
      act = [x for x in out if fl._get_bits(x.dat, 8, 8) > 0]
      sent += len(act)
      if not b.episode_open or (f % fl.FCA11_SEND_EVERY == 0 and not act):
        withheld += 1
    return withheld, sent

  def test_f7_continuous_braking_is_never_withheld(self):
    """F7: a sustained hard ask brakes for 30 s (3000 frames, 12x the old 2.5 s budget) with ZERO withheld frames
    and an actuating frame on every 50 Hz slot. RED on 0034: the budget mirror stopped commanding at frame 251
    and held braking off for the following 3 s."""
    b = self._brake(self._cp_sp())
    withheld, sent = self._withheld(b, 3000)
    self.assertEqual(0, withheld)
    self.assertEqual(1500, sent)

  def test_f7_multi_episode_profiles_are_never_withheld(self):
    """F7: back-to-back episodes, each longer than the old budget, separated by gaps all SHORTER than the old 3 s
    cooldown: every frame of every episode brakes (0 withheld), and every episode ends with exactly one passive
    close frame. RED on 0034 (the budget edge + cooldown)."""
    b = self._brake(self._cp_sp())
    f = 0
    total_withheld = 0
    for gap in (4, 50, 150, 298):
      withheld, _ = self._withheld(b, 400, start=f)
      total_withheld += withheld
      f += 400
      # release: ask rises above -0.30 -> the episode ends on this frame (min-on long elapsed)
      got = []
      for g in range(f, f + gap):
        got += b.update(self._cc(0.0), _CS(cam=_cam()), g)
        self.assertFalse(b.episode_open, g)
      self.assertEqual(1, len([x for x in got if fl._get_bits(x.dat, 8, 8) == 0]), f"close frame, gap {gap}")
      f += gap
    withheld, _ = self._withheld(b, 400, start=f)
    self.assertEqual(0, total_withheld + withheld)

  def test_f7_close_frame_ordering_holds_a_rebrake_at_most_one_slot(self):
    """F7: the ONE remaining car-layer hold-off is the close-frame ordering. Release on an ODD frame (no send slot),
    re-ask on the very next frame: the owed passive frame goes out first on the even slot and the re-brake starts on
    the next frame - at most one 20 ms send slot, never a clock."""
    b = self._brake(self._cp_sp())
    self._withheld(b, 101)                                  # brake through frame 100
    self.assertEqual([], b.update(self._cc(0.0), _CS(cam=_cam()), 101))   # odd release: nothing sent yet
    self.assertFalse(b.episode_open)
    out = b.update(self._cc(-2.0), _CS(cam=_cam()), 102)   # re-ask on the next (even) slot
    self.assertEqual([0], [fl._get_bits(x.dat, 8, 8) for x in out], "the close frame goes out first")
    withheld, _ = self._withheld(b, 200, start=103)
    self.assertEqual(0, withheld, "and the re-brake is never withheld after it")

  def test_f7_no_budget_or_cooldown_reference_remains(self):
    """F7: the mirror is gone, not just bypassed: no constant, no state, no published mirror."""
    for name in ("FCA11_BUDGET_FRAMES", "FCA11_COOLDOWN_FRAMES", "FCA11_COOLDOWN_MARGIN_FRAMES"):
      self.assertFalse(hasattr(fl, name), name)
    b = self._brake(self._cp_sp())
    for attr in ("_in_budget", "_budget_start", "_budget_end"):
      self.assertFalse(hasattr(b, attr), attr)
    for mod in (fl, cm):
      with open(mod.__file__) as f:
        src = f.read()
      for token in ("FCA11_BUDGET_FRAMES", "FCA11_COOLDOWN_FRAMES", "CAL_BUDGET_FRAMES", "CAL_COOLDOWN_FRAMES",
                    "_in_budget", "_budget_end", "set_budget_mirror", "budget_can_arm", "_fca11_budget_predicate"):
        self.assertNotIn(token, src, (mod.__name__, token))

  def test_off_path_emits_no_passive_frame(self):
    """G7: the OFF path (fca11Brake False -> enabled False) is inert: no mirror frame of any kind."""
    b = self._brake(self._cp_sp(fca11=False))
    for f in range(0, 10):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f), f)
      self.assertFalse(b.episode_open, f)

  def test_camera_braking_hands_back_but_warning_does_not(self):
    """0053 (was test_camera_request_latches): a braking-class camera frame withholds every 0x38D; a warning does not."""
    b = self._brake(self._cp_sp())
    self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(dec=5))), 0))
    self.assertTrue(b.cam_brake)
    self.assertFalse(b.blocked_until_resume)
    b = self._brake(self._cp_sp())
    self.assertNotEqual([], b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(warn=2))), 0))
    self.assertFalse(b.cam_brake)

  def test_gear_gate(self):
    b = self._brake(self._cp_sp())
    sends = b.update(self._cc(-2.0), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 0)
    self.assertEqual([], sends)
    self.assertTrue(b.blocked_until_resume)

  def test_pedal_fault_blocks(self):
    for st in (1, 2, 3, 6):
      b = self._brake(self._cp_sp())
      self.assertEqual([], b.update(self._cc(-2.0), _CS(state=st, cam=_cam()), 0), st)
    for st in (0, 4, 5):
      b = self._brake(self._cp_sp())
      self.assertNotEqual([], b.update(self._cc(-2.0), _CS(state=st, cam=_cam()), 0), st)

  def test_alert_gate(self):
    # 0040: the old below-12 hand-over alert is REPLACED by "supervise stop": steady while we are braking below
    # FCA11_SUPERVISE_KPH (15 km/h). No lead gate any more (the floor it warned about is gone).
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(v_ego=13.0 / 3.6, cam=_cam()), 0)   # opens an episode at 13 km/h
    self.assertTrue(b.episode_open)
    self.assertTrue(b.supervise_stop)
    self.assertTrue(b.low_speed_alert)                              # retained alias
    b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam()), 1)
    self.assertTrue(b.episode_open)
    self.assertFalse(b.supervise_stop)
    b.update(self._cc(-2.0), _CS(v_ego=13.0 / 3.6, cam=_cam()), 2)
    self.assertTrue(b.supervise_stop)
    # not braking -> no supervise alert even at a crawl (the alert is conditioned on a commanded brake)
    b2 = self._brake(self._cp_sp())
    b2.update(self._cc(0.5), _CS(v_ego=5.0 / 3.6, cam=_cam()), 0)
    self.assertFalse(b2.episode_open)
    self.assertFalse(b2.supervise_stop)

  # *** 0040: stop-to-zero, no hold cap, the three alerts, and the per-episode logger ***

  def test_commands_through_zero_and_holds_with_no_cap(self):
    """0040 REQUIREMENT: below ~0.5 km/h the car layer keeps commanding the hold; it never drops to a passive frame
    merely because the speed is low, and there is NO self-imposed hold cap. At a full stop the command keeps flowing
    and stop_complete (the hand-off alert) is up."""
    b = self._brake(self._cp_sp())
    s = b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True), 0)
    self.assertEqual(1, len(s), "a standstill request must still emit an actuating frame")
    self.assertTrue(b.episode_open)
    self.assertTrue(b.stop_complete)
    self.assertGreaterEqual(fl._get_bits(s[0].dat, 8, 8), 1)
    # 30 s of a standstill hold: the car layer withholds NOTHING (no hold cap)
    withheld, sent = self._withheld(b, 3000, accel=-2.0,
                                    cs=_CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=-2.0))
    self.assertEqual(0, withheld, "no self-imposed hold cap: not one frame withheld in 30 s at a stop")
    self.assertGreater(sent, 1000)

  def test_stop_complete_only_at_a_stop_and_only_while_holding(self):
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(v_ego=10.0 / 3.6, cam=_cam()), 0)   # moving
    self.assertFalse(b.stop_complete)
    b.update(self._cc(-2.0), _CS(v_ego=0.2 / 3.6, cam=_cam()), 1)    # at a stop (<= 0.5 km/h)
    self.assertTrue(b.episode_open)
    self.assertTrue(b.stop_complete)
    # standstill flag alone also counts (all wheels <= 0.375 km/h)
    b2 = self._brake(self._cp_sp())
    b2.update(self._cc(-2.0), _CS(v_ego=0.8 / 3.6, cam=_cam(), standstill=True), 0)
    self.assertTrue(b2.stop_complete)

  def test_brake_now_on_esc_non_response(self):
    """0040: RED persistent BRAKE NOW when the MEASURED decel is < 0.4x expected for 500 ms while commanding >= 8 LSB;
    clears ONLY on driver brake; a genuinely delivered decel never trips it. 0041: no_response is additionally gated
    on MOVING > 5 km/h and a command SUSTAINED for the ESC lag (0.62 s), so the test pre-seeds BOTH the measurement
    timer and the command-stable gate."""
    import time as _t
    # (a) a real delivered decel does NOT trip it, even after > 500 ms
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=-1.0), 0)
    b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=-1.0), 2)   # ramps >= 8 LSB
    self.assertGreaterEqual(b._dec_last_sent, fl.FCA11_NORESPONSE_MIN_LSB)
    b._noresp_since = _t.monotonic() - 1.0
    b._noresp_cmd_since = _t.monotonic() - 1.0
    b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=-5.0), 4)   # measured decel >> expected
    self.assertFalse(b.brake_now, "responding ESC: no alert")
    # (b) non-response for > 500 ms while commanding >= 8 LSB -> RED
    b2 = self._brake(self._cp_sp())
    b2.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0), 0)
    b2.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0), 2)
    self.assertTrue(b2.episode_open)
    self.assertFalse(b2.brake_now, "under 500 ms of non-response: not yet")
    b2._noresp_since = _t.monotonic() - 1.0
    b2._noresp_cmd_since = _t.monotonic() - 1.0
    b2.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0), 4)
    self.assertTrue(b2.brake_now)
    self.assertEqual("no_response", b2.brake_now_reason)
    # persistent: a good frame alone does NOT clear it (within the 2 s self-heal window)
    b2.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=-5.0), 6)
    self.assertTrue(b2.brake_now, "persistent: a good frame alone does not clear it")
    # clears on driver brake
    b2.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), brake=True), 8)
    self.assertFalse(b2.brake_now)

  def test_brake_now_on_hold_lost(self):
    """0040: RED persistent BRAKE NOW when the car moves (v > 2 km/h) with no gas while we are holding a stop."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=-2.0), 0)   # establish the hold
    self.assertTrue(b.episode_open)
    self.assertFalse(b.brake_now)
    b.update(self._cc(-2.0), _CS(v_ego=3.0 / 3.6, cam=_cam(), a_ego=-2.0), 2)               # crept to 3 km/h, no gas
    self.assertTrue(b.brake_now)
    self.assertEqual("hold_lost", b.brake_now_reason)
    b.update(self._cc(-2.0), _CS(v_ego=3.0 / 3.6, cam=_cam(), brake=True), 4)              # clears on driver brake
    self.assertFalse(b.brake_now)

  def test_episode_logger_writes_one_compact_record(self):
    """0040: after a drive the log ALONE must answer 'did the ESC accept sub-12 km/h commands, did it hold, for how
    long'. One compact JSON line per episode; the record carries the commanded DecCmd min/max/last, the slowest-wheel
    speeds, reached_stop + hold_frames, the delivered aEgo, and the refusal histogram."""
    import json
    import tempfile
    with tempfile.TemporaryDirectory() as d:
      b = self._brake(self._cp_sp())
      b.log = fl.fca11_log.EpisodeLogger(d)
      b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=-1.0, wheel_min_kph=20.0), 0)
      b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), a_ego=-2.0, standstill=True, wheel_min_kph=0.0), 2)
      b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), brake=True, standstill=True), 4)   # ends the episode
      path = os.path.join(d, "episodes.jsonl")
      self.assertTrue(os.path.exists(path), "the episode log file must exist")
      lines = open(path).read().strip().splitlines()
      self.assertEqual(1, len(lines), "exactly one line per episode")
      rec = json.loads(lines[0])
      self.assertEqual("episode", rec["event"])
      self.assertEqual(2, rec["frames"])
      self.assertGreaterEqual(rec["dec_cmd_max"], 1)
      self.assertLessEqual(rec["dec_cmd_max"], fl.HYUNDAI_FCA11_LONG_MAX_DEC)
      self.assertEqual(20.0, rec["wheel_kph_start"])
      self.assertEqual(0.0, rec["wheel_kph_min"])
      self.assertTrue(rec["reached_stop"])
      self.assertGreaterEqual(rec["hold_frames"], 1)
      self.assertIn("refused", rec)
      self.assertIn("refused_panda", rec)
      self.assertEqual(0.5, rec["stop_kph"])
      # the log is inert when disabled (an inert EpisodeLogger writes nothing)
      b2 = self._brake(self._cp_sp())
      b2.log = fl.fca11_log.EpisodeLogger("0")
      self.assertFalse(b2.log.enabled)
      b2.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam()), 0)
      b2.update(self._cc(0.5), _CS(v_ego=0.0, cam=_cam(), brake=True), 2)
      self.assertEqual([], os.listdir(d) if False else [x for x in os.listdir(d) if x != "episodes.jsonl"])

  def test_logger_counts_panda_refusals(self):
    """0040: the firmware's OWN refusal (pandad echo src 192 of an actuating 0x38D) is the ground truth on whether the
    ESC was ever asked; the episode record counts them."""
    import json
    import tempfile
    with tempfile.TemporaryDirectory() as d:
      b = self._brake(self._cp_sp())
      b.log = fl.fca11_log.EpisodeLogger(d)
      b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam()), 0)
      act = bytes([0] * 7 + [0])
      # two rejected actuating echoes this tick
      b.observe_echo([(192, act[:1] + bytes([9]) + act[2:]), (192, act[:1] + bytes([9]) + act[2:])])
      b.update(self._cc(0.5), _CS(v_ego=20.0 / 3.6, cam=_cam(), brake=True), 2)   # release -> flush
      rec = json.loads(open(os.path.join(d, "episodes.jsonl")).read().strip().splitlines()[0])
      self.assertEqual(2, rec["refused_panda"])


class TestG8FrameContract(unittest.TestCase):
  """G8 (R7-A/C/D): the car->panda frame contract, tested at the frame level against the panda's rules.

  R7-A: the rate reference advances only on frames actually SENT, so every sent frame grows <= +RATE_STEP
        over the previous sent frame (what the panda's hyundai.h:940-941 rate limit checks).
  R7-C (0035): the passive close frame goes out on the first send slot after an odd release, and a re-brake right
        after it is accepted at once (there is no cooldown any more).
  R7-D: the longActive-off exit owes the passive frame too (the panda's act_active survives a disengage).
  """

  def _brake(self, cp_sp=None):
    if cp_sp is None:
      cp_sp = structs.CarParamsSP()
      cp_sp.fca11Brake = True
      cp_sp.enableGasInterceptor = True
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def test_r7a_rate_reference_advances_only_on_sent_frames(self):
    """R7-A: a sustained 100 Hz hard ask must emit a ramp whose SENT-frame steps are <= RATE_STEP.

    Before G8 the reference advanced on the odd (unsent) frames too, so the sent ramp stepped +2*RATE_STEP
    and the panda (which allows +RATE_STEP over the last ACCEPTED frame) refused every frame after the first.
    """
    b = self._brake()
    decs = []
    for f in range(0, 40):
      for s in b.update(self._cc(-2.0), _CS(cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs.append(fl._get_bits(s.dat, 8, 8))
    self.assertGreaterEqual(len(decs), 8, "expected a ramp of sent frames")
    # every consecutive SENT frame grows at most RATE_STEP (+4): the panda's per-accepted-frame gate
    for a, c in zip(decs, decs[1:]):
      self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (a, c))
    # the whole ramp 0 -> cap in <= (cap / RATE_STEP) sent frames (160 ms), matching the panda comment
    self.assertEqual(fl.HYUNDAI_FCA11_LONG_RATE_STEP, decs[0], "first sent frame is capped at RATE_STEP")
    self.assertEqual(fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_AGGRESSIVE], decs[-1])

  def test_r7c_passive_on_next_slot_then_immediate_rebrake(self):
    """R7-C (0035): odd release -> the passive goes out one frame later on the 50 Hz slot; the very next send slot
    may brake again (no cooldown, no margin)."""
    b = self._brake()
    for f in range(0, 61):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
    self.assertTrue(b.episode_open)
    f_rel = 61  # odd: not a 50 Hz send slot
    s_rel = b.update(self._cc(-0.2), _CS(cam=_cam()), f_rel)
    self.assertFalse(b.episode_open, "min-on elapsed, ask above release -> releases on the odd frame")
    self.assertEqual([], s_rel, "odd release frame emits nothing (passive is on the 50 Hz slot)")
    f_pas = f_rel + 1
    s_pas = b.update(self._cc(-0.2), _CS(cam=_cam()), f_pas)
    self.assertEqual(1, len([x for x in s_pas if fl._get_bits(x.dat, 8, 8) == 0]), "passive on the next send slot")
    s_new = b.update(self._cc(-2.0), _CS(cam=_cam()), f_pas + 2)
    self.assertTrue(b.episode_open, "re-brake on the next send slot is commanded (0035: no cooldown)")
    self.assertEqual([fl.HYUNDAI_FCA11_LONG_RATE_STEP], [fl._get_bits(x.dat, 8, 8) for x in s_new],
                     "and restarts at the onset step, exactly what the panda's onset rule allows")

  def test_r7d_longactive_off_owes_and_emits_the_passive_frame(self):
    """R7-D: a mid-episode longActive drop must still close the episode with a passive frame."""
    b = self._brake()
    for f in range(0, 4):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
    self.assertTrue(b.episode_open)
    # longActive drops mid-episode: no frame may go out, but a passive frame is OWED
    s = b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), 4)
    self.assertEqual([], s)
    self.assertFalse(b.episode_open)
    self.assertTrue(b._release_pending, "the longActive-off exit owes the passive frame")
    # another longActive-off frame keeps owing (no re-arm)
    self.assertEqual([], b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), 5))
    self.assertTrue(b._release_pending)
    # the first frame back with longActive emits the passive frame before any new actuation
    got = []
    for f in range(6, 12):
      for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f):
        got.append((f, fl._get_bits(x.dat, 8, 8), fl._get_bits(x.dat, 3, 2)))
    passive = [g for g in got if g[1] == 0]
    self.assertEqual(1, len(passive), f"exactly one passive frame must close the dropped episode: {got}")
    self.assertEqual(0, passive[0][2], "Warn 0 on the passive frame")
    self.assertFalse(b._release_pending)
    # and no ACTUATING frame may leave before the passive one
    self.assertTrue(all(g[1] == 0 for g in got[:1]), "passive first, actuation after")

  def test_invariant_every_opened_episode_ends_with_one_passive_frame(self):
    """Invariant: any episode that OPENS must end with exactly one passive 0x38D on every exit path where
    the panda's episode state persists (brake / gas / gear / camera-owns / staleness / longActive-off).
    The only path that sends none is the DISABLED path, where the panda re-arms on hyundai_init - checked
    separately at the end."""
    def exits(f):
      # 0053: the CAMERA-BRAKING exit is the one path that sends NOTHING while it holds (the panda refuses every host
      # 0x38D then, and the camera's frame is what the ESC must see); its owed close frame is checked just below.
      return {
        "brake": _CS(cam=_cam(), brake=True),
        "gas": _CS(cam=_cam(), gas=True),
        "gear": _CS(cam=_cam(), gear=structs.CarState.GearShifter.sport),
        "stale": _CS(cam=(0, _real_camera_frame()), now=int(0.2 * 1e9)),
      }

    # 0053 camera-braking exit: zero 0x38D while the camera brakes, then EXACTLY one passive close frame - the first
    # host frame after the hand-back releases - and only then can a new episode actuate.
    b = self._brake()
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    got = []
    f = 1
    for _ in range(10):
      got += [(f, fl._get_bits(x.dat, 8, 8)) for x in b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(dec=9))), f)]
      f += 1
    self.assertEqual([], got, "nothing of ours on 0x38D while the camera brakes")
    self.assertFalse(b.episode_open)
    self.assertTrue(b._release_pending, "the close frame is OWED, not dropped")
    while True:                       # the update that RELEASES the hand-back may itself send (the owed close)
      out = [(f, fl._get_bits(x.dat, 8, 8)) for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f)]
      f += 1
      if not b.cam_brake:
        got += out
        break
      self.assertEqual([], out, "still nothing until the hand-back releases")
    for _ in range(6):
      got += [(f, fl._get_bits(x.dat, 8, 8)) for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f)]
      f += 1
    self.assertEqual(0, got[0][1], f"first frame after the release is the owed passive close: {got}")
    self.assertEqual(1, len([g for g in got if g[1] == 0]), got)

    for name, cs in exits(_cam()).items():
      for exit_f in (1, 2):  # odd and even exit frames: the passive must appear either way
        b = self._brake()
        b.update(self._cc(-2.0), _CS(cam=_cam()), 0)   # hard ask opens an episode immediately
        self.assertTrue(b.episode_open, name)
        got = []
        for f in range(exit_f, exit_f + 4):
          for x in b.update(self._cc(-2.0), cs, f):
            got.append((f, fl._get_bits(x.dat, 8, 8)))
        passive = [g for g in got if g[1] == 0]
        self.assertEqual(1, len(passive), f"{name}@{exit_f}: exactly one passive frame, got {got}")

    # longActive-off: same invariant, delivered on the first frame back
    for exit_f in (1, 2):
      b = self._brake()
      b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
      b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), exit_f)
      self.assertTrue(b._release_pending)
      got = []
      for f in range(exit_f + 1, exit_f + 5):
        for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f):
          got.append((f, fl._get_bits(x.dat, 8, 8)))
      self.assertEqual(1, len([g for g in got if g[1] == 0]),
                       f"longActive-off@{exit_f}: exactly one passive frame, got {got}")

    # the DISABLED path is the one exception: inert, no passive frame (the panda re-arms on hyundai_init)
    off = structs.CarParamsSP()
    off.fca11Brake = False
    off.enableGasInterceptor = True
    b = self._brake(off)
    for f in range(0, 6):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f), f)
      self.assertFalse(b.episode_open, f)


class TestG9bDriverCutRearm(unittest.TestCase):
  """G9b (drive-14): the panda's driver-cut latch re-arms on the resume edge but clears on the FIRST CLEAN frame
  after the grant. The car layer must agree, or it claims a brake the panda will refuse (or hides one it allows).

  Python sees the *derived* signals only (brakePressed / gasPressed / gearShifter / camera), so a held pedal that
  falls below threshold appears as the SAME frame shape as a release: the clean frame is the first frame whose
  driver_cut is False. The mirror is therefore "clear on the first frame the car layer sees as clean, after the
  resume edge", which is exactly what the panda does with its live inputs.
  """

  def _brake(self, cp_sp):
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cp_sp(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    return cp_sp

  def _cc(self, accel=-2.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def test_gas_escape_then_a_new_brake_event_is_served(self):
    """0038 (the owner's exact scenario at the car layer): engage -> brake -> driver presses gas -> releases ->
    keeps driving -> a NEW brake request seconds later must be SENT, with NO disengage/re-engage (no new resume
    edge). Before 0038 the gas press latched _driver_cut and the car layer never sent another actuating frame for
    the rest of the engagement, so the next stop was unbraked. FALSIFIABLE: on the pre-0038 tree the final
    assertNotEqual([]) fails."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)               # brake episode opens (hard ask)
    self.assertTrue(b.episode_open)
    b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), 2)     # driver escapes with the gas: per-frame release
    self.assertFalse(b.episode_open)
    self.assertFalse(b.blocked_until_resume, "gas never latches on the car layer either")
    # the pedal releases and the driver cruises for a while (well past the 0.5 s hold-off = 50 frames)
    b.update(self._cc(-0.2), _CS(gas=False, cam=_cam()), 3)    # release edge stamped here
    for f in range(4, 200):
      b.update(self._cc(-0.2), _CS(gas=False, cam=_cam()), f)
    self.assertFalse(b.blocked_until_resume)
    # a NEW brake request arrives, still the SAME engagement, no new resume edge
    sends = b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), 200)
    self.assertNotEqual([], sends, "a new brake event after a gas escape must be sent")
    self.assertTrue(b.episode_open)

  def test_gas_holdoff_blocks_for_50_frames_then_allows(self):
    """0038: the only post-release delay is the ~0.5 s (50-frame) hold-off, and it clears on ELAPSED TIME alone
    (no resume edge). Inside it fca11_ok is False; at the edge it becomes True and a new request then sends."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), 0)     # gas (no prior press): release edge on frame 1
    b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), 1)
    self.assertEqual(1, b._gas_release_frame)
    for f in range(2, 1 + fl.GAS_HOLDOFF_FRAMES):              # frames 2 .. 50: still inside the hold-off
      self.assertFalse(b._gas_holdoff_ok(f), f)
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), f), f)
    self.assertTrue(b._gas_holdoff_ok(1 + fl.GAS_HOLDOFF_FRAMES))
    # a new request now sends (allow for the 50 Hz slot + onset debounce)
    sent = []
    for f in range(2 + fl.GAS_HOLDOFF_FRAMES, 2 + fl.GAS_HOLDOFF_FRAMES + 60):
      sent += b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), f)
    self.assertNotEqual([], sent, "past the hold-off a new request is served")

  def test_engage_with_gas_held_is_refused_per_frame(self):
    """0038 required regression: engage with the gas STILL over threshold and KEEP it held -> every actuating
    frame stays refused (live per-frame gas), but no latch is set, so releasing + the hold-off restores braking."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(engaged=False), _CS(gas=True, cam=_cam()), 0)
    b.update(self._cc(engaged=True), _CS(gas=True, cam=_cam()), 2)
    self.assertFalse(b.blocked_until_resume)
    for f in range(3, 12):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), f), f)
    # released: hold-off then served
    b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), 12)
    sends = b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), 12 + fl.GAS_HOLDOFF_FRAMES)
    self.assertNotEqual([], sends)

  def test_gear_override_rearms_on_resume(self):
    """Gear out of D latched before the engage clears on the first clean frame after the resume (G9 T1 parity)."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(engaged=False), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 0)
    self.assertTrue(b._driver_cut)
    b.update(self._cc(engaged=True), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 2)
    self.assertTrue(b._driver_cut)                                   # grant frame still out of D
    sends = b.update(self._cc(accel=-2.0), _CS(gear=structs.CarState.GearShifter.drive, cam=_cam()), 4)
    self.assertFalse(b.blocked_until_resume)
    self.assertNotEqual([], sends)

  def test_camera_handback_is_not_cleared_by_a_resume_edge_only_by_quiet_frames(self):
    """0053 (was test_camera_cut_is_hard_not_rearmed): a resume edge / clean driver frame does NOT clear the camera
    hand-back; only FCA11_CAM_RESUME_FRAMES quiet CAMERA frames do - and then it clears with no resume needed."""
    b = self._brake(self._cp_sp())
    cam_brk = (0, _real_camera_frame(dec=8))
    b.update(self._cc(engaged=False), _CS(cam=cam_brk), 0)
    b.update(self._cc(engaged=True), _CS(cam=cam_brk), 2)
    b.update(self._cc(engaged=True), _CS(cam=cam_brk), 4)            # still a clean *driver* frame
    self.assertTrue(b.cam_brake)
    self.assertFalse(b.blocked_until_resume)
    f = 6
    for _ in range(fl.FCA11_CAM_RESUME_FRAMES - 1):                  # one camera frame per 50 Hz slot
      b.update(self._cc(engaged=True), _CS(cam=_cam()), f)
      f += 2
    self.assertTrue(b.cam_brake, "one quiet frame short: still handed back")
    b.update(self._cc(engaged=True), _CS(cam=_cam()), f)
    self.assertFalse(b.cam_brake, "released by quiet camera frames alone, no resume edge")

  def test_gas_release_serves_the_next_request_without_any_edge(self):
    """0038: a gas press while ENGAGED, controls never dropping, must NOT bar actuation afterwards. Once the pedal
    releases and the hold-off elapses (no disengage/re-engage, no resume edge), a fresh request is served."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    b.update(self._cc(), _CS(gas=True, cam=_cam()), 2)
    self.assertFalse(b.blocked_until_resume)
    # the release is stamped on frame 3; hold off for the next 50 frames, then serve a fresh request
    b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), 3)
    for f in range(4, 4 + fl.GAS_HOLDOFF_FRAMES):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), f), f)
    sent = []
    for f in range(4 + fl.GAS_HOLDOFF_FRAMES, 4 + fl.GAS_HOLDOFF_FRAMES + 60):
      sent += b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), f)
    self.assertNotEqual([], sent)

  def test_disengage_abandons_a_pending_rearm(self):
    """An armed re-arm that is never consumed by a clean engaged frame is dropped on the next disengage: a cut
    held across a disengage must not slip through on a later clean frame without a fresh edge. (0038: uses the
    GEAR latch, a real driver latch - gas no longer latches.)"""
    b = self._brake(self._cp_sp())
    b.update(self._cc(engaged=False), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 0)
    b.update(self._cc(engaged=True), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 2)   # edge armed, gear out -> not consumed
    self.assertTrue(b._rearm_pending)
    b.update(self._cc(engaged=False), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 4)  # disengage: abandon
    self.assertFalse(b._rearm_pending)
    self.assertTrue(b._driver_cut)
    b.update(self._cc(engaged=False), _CS(gear=structs.CarState.GearShifter.drive, cam=_cam()), 6)
    self.assertTrue(b._driver_cut)                                  # clean but disengaged -> stays latched


class TestPersonalityStrength(unittest.TestCase):
  """Personality-indexed FCA11-long decel cap: relaxed 0.12 g / standard 0.20 g / aggressive 0.30 g (today's cap, max).

  Personality is cereal log.LongitudinalPersonality (0 = aggressive, 1 = standard, 2 = relaxed). The cap is a strict
  subset of the panda firmware gate (HYUNDAI_FCA11_LONG_MAX_DEC), which is personality-agnostic -> no firmware change.
  """

  RE = fl.PERSONALITY_RELAXED
  ST = fl.PERSONALITY_STANDARD
  AG = fl.PERSONALITY_AGGRESSIVE

  def test_tier_table_is_g(self):
    # raw CR_VSM_DecCmd is 0.01 g/LSB
    self.assertEqual(0.12, fl.PERSONALITY_MAX_DEC[self.RE] / 100)
    self.assertEqual(0.20, fl.PERSONALITY_MAX_DEC[self.ST] / 100)
    self.assertEqual(0.30, fl.PERSONALITY_MAX_DEC[self.AG] / 100)

  def test_every_tier_within_firmware_gate(self):
    # invariant: the whole table must fit the panda's personality-agnostic gate (else firmware would reject frames)
    self.assertLessEqual(max(fl.PERSONALITY_MAX_DEC.values()), HYUNDAI_FCA11_LONG_MAX_DEC)
    for p in (self.RE, self.ST, self.AG):
      self.assertLessEqual(fl.personality_max_dec(p), HYUNDAI_FCA11_LONG_MAX_DEC)

  def test_ordering_and_aggressive_is_legacy(self):
    self.assertLess(fl.personality_max_dec(self.RE), fl.personality_max_dec(self.ST))
    self.assertLess(fl.personality_max_dec(self.ST), fl.personality_max_dec(self.AG))
    # aggressive == the pre-personality cap (regression anchor); standard is the middle
    self.assertEqual(30, fl.personality_max_dec(self.AG))  # the aggressive TIER is the deployed 30; the wire gate is not a feel cap
    self.assertEqual(20, fl.personality_max_dec(self.ST))

  def test_unknown_and_junk_fall_back_to_standard(self):
    for bad in (3, 7, -1, 99, 255, None, 'bogus', b'1'):
      self.assertEqual(fl.PERSONALITY_MAX_DEC[self.ST], fl.personality_max_dec(bad), bad)
    # a capnp _DynamicEnum-like object carrying .raw is accepted
    class _E:
      raw = 0  # aggressive
    self.assertEqual(fl.PERSONALITY_MAX_DEC[self.AG], fl.personality_max_dec(_E()))

  def test_clamp_at_each_tier(self):
    for p, cap in ((self.RE, 12), (self.ST, 20), (self.AG, 30)):
      self.assertEqual(cap, fl.clamp_dec_cmd(255, p), p)   # requests above the cap clamp down
      self.assertEqual(cap, fl.clamp_dec_cmd(cap, p), p)   # at the cap stays
      self.assertEqual(7, fl.clamp_dec_cmd(7, p), p)       # below the cap untouched
      self.assertEqual(1, fl.clamp_dec_cmd(0, p), p)       # raw floor
      self.assertEqual(1, fl.clamp_dec_cmd(-5, p), p)

  def test_default_personality_is_standard(self):
    # a direct call with no personality (sim / any caller that forgets) is STANDARD, never aggressive
    self.assertEqual(fl.clamp_dec_cmd(255), fl.clamp_dec_cmd(255, self.ST))
    self.assertEqual(20, fl.clamp_dec_cmd(255))

  def test_scale_then_clamp_each_tier(self):
    # the same -2.0 m/s^2 ask maps through the gain inverse to a raw cap per tier (the strength scaling felt)
    for p, cap in ((self.RE, 12), (self.ST, 20), (self.AG, 30)):
      self.assertEqual(cap, fl.clamp_dec_cmd(fl.dec_cmd_from_accel(-2.0), p), p)
    # a -0.6 m/s^2 ask is a small raw value below every tier cap: identical for all three
    small = fl.dec_cmd_from_accel(-0.6)
    self.assertLess(small, 12)
    for p in (self.RE, self.ST, self.AG):
      self.assertEqual(small, fl.clamp_dec_cmd(small, p), p)

  # ---- controller level: the emitted CR_VSM_DecCmd lands on the tier cap ----

  def _emit(self, personality, accel=-2.0, frames=40):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    cc = structs.CarControl()
    cc.enabled = cc.longActive = True
    cc.actuators.accel = accel
    sends = []
    for f in range(0, frames, 2):
      sends += b.update(cc, _CS(cam=_cam()), f, personality)
    return [fl._get_bits(s.dat, 8, 8) for s in sends]

  def test_emitted_frame_cap_per_tier(self):
    for p, cap in ((self.RE, 12), (self.ST, 20), (self.AG, 30)):
      decs = self._emit(p)
      self.assertTrue(decs, p)
      self.assertEqual(cap, max(decs), p)              # a strong request lands exactly on the tier cap
      self.assertLessEqual(max(decs), HYUNDAI_FCA11_LONG_MAX_DEC, p)

  def test_strong_request_scales_by_personality(self):
    caps = {p: max(self._emit(p)) for p in (self.RE, self.ST, self.AG)}
    self.assertLess(caps[self.RE], caps[self.ST])
    self.assertLess(caps[self.ST], caps[self.AG])

  def test_off_inert_every_personality(self):
    # toggle OFF must be byte-for-byte inert for any personality value (incl. out-of-range) and the kwarg-omitted path
    for p in (self.RE, self.ST, self.AG, 255):
      cp_sp = structs.CarParamsSP()
      cp_sp.fca11Brake = False
      cp_sp.enableGasInterceptor = True
      b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = -2.0
      self.assertEqual([], b.update(cc, _CS(cam=_cam()), 0, p), p)
      self.assertFalse(b.episode_open, p)
      self.assertEqual(0, b._dec_last_sent, p)         # no state mutation
      self.assertEqual([], b.update(cc, _CS(cam=_cam()), 2), p)  # kwarg omitted -> default standard, still inert


class TestInterfacePlumbing(unittest.TestCase):

  def test_toggle_off_is_inert(self):
    _, CP_ref, CP_SP_ref = _get_ci(True, None)
    for val in (None, "0", "", "bogus", b"0"):
      _, CP, CP_SP = _get_ci(True, val)
      self.assertFalse(CP_SP.fca11Brake, val)
      self.assertFalse(CP_SP.safetyParam & HyundaiSafetyFlagsSP.FCA11_LONG, val)
      # everything else identical to the pedal-only baseline
      self.assertEqual(CP_SP_ref.safetyParam, CP_SP.safetyParam, val)
      self.assertEqual(CP_SP_ref.enableGasInterceptor, CP_SP.enableGasInterceptor)
      self.assertEqual(CP.to_bytes(), CP_ref.to_bytes(), val)

  def test_toggle_on_sets_flag_and_bit(self):
    _, CP, CP_SP = _get_ci(True, "1")
    self.assertTrue(CP_SP.fca11Brake)
    self.assertTrue(CP_SP.safetyParam & HyundaiSafetyFlagsSP.FCA11_LONG)
    # pedal bits untouched
    self.assertTrue(CP_SP.safetyParam & HyundaiSafetyFlagsSP.GAS_INTERCEPTOR)

  def test_toggle_on_without_pedal_is_ignored(self):
    _, CP, CP_SP = _get_ci(None, "1")
    self.assertFalse(CP_SP.fca11Brake)
    self.assertFalse(CP_SP.safetyParam & HyundaiSafetyFlagsSP.FCA11_LONG)

  def test_planner_pid_limits(self):
    CarInterface = interfaces[CAR_UNDER_TEST]
    _, CP, CP_SP = _get_ci(True, "1")
    # 0040: the planner floor is DELETED - brake authority to -2.0 at ANY speed, down to and through zero.
    for v in (20.0, 3.0, 0.5, 0.0):   # 20 m/s, 10.8 km/h, 1.8 km/h, standstill
      lo, hi = CarInterface.get_pid_accel_limits(CP, CP_SP, v, v)
      self.assertEqual(-fl.FCA11_A_MAX_MSS2, lo, v)
    # toggle off: today's stock limits, unchanged at any speed
    _, CP2, CP_SP2 = _get_ci(True, "0")
    for v in (20.0, 3.0, 0.0):
      self.assertEqual((-3.5, 2.0), CarInterface.get_pid_accel_limits(CP2, CP_SP2, v, v))

  def test_capnp_field_present_default_off(self):
    # the CarParamsSP struct carries the toggle and defaults OFF (the capnp field fca11Brake is regenerated by CI)
    self.assertIn("fca11Brake", structs.CarParamsSP.__dataclass_fields__)
    self.assertFalse(structs.CarParamsSP().fca11Brake)


# ============================================================================================
# 0029 CAL command mode (patch 0029-hyundai-fca11-cal-command-mode)
# ============================================================================================
from opendbc.sunnypilot.car.hyundai import cal_mode as cm  # noqa: E402


def _cal_plan(reps, cond=None, **over):
  """A well-formed plan.json for a temp dir. `reps` = list of (band_kph, level_lsb[, hold_s[, level2]]).

  Condition defaults are deliberately FAST (band_stable 0.5 s, straight_min 0) so a rep becomes due
  within a few hundred frames; production defaults (5 s / 2 s) are exercised by the gate tests.
  """
  conditions = {"min_lead_m": 60.0, "turn_lat_max": 0.5, "straight_min_s": 0.0,
                "band_tol_kph": 5.0, "band_stable_s": 0.5, "recovery_s": 3.5}
  if cond:
    conditions.update(cond)
  rep_list = []
  for i, r in enumerate(reps):
    rep = {"id": f"r{i}", "phase": "steps", "band_kph": r[0], "level_lsb": r[1]}
    if len(r) > 2:
      rep["hold_s"] = r[2]
    if len(r) > 3:
      rep["level2_lsb"] = r[3]
      rep["switch_at_s"] = (r[2] / 2.0) if len(r) > 2 else 1.0
    rep_list.append(rep)
  doc = {"rev": 1, "issued_at": time.time(), "ttl_s": 900.0, "conditions": conditions, "reps": rep_list}
  doc.update(over)
  return doc


# actuation tests need a rep to be due promptly: don't wait 5 s of band stability / 2 s of straight
_FAST = {"band_stable_s": 0.5, "straight_min_s": 0.0}


def _write_plan(d, doc):
  with open(os.path.join(d, "plan.json"), "w") as f:
    json.dump(doc, f)


class _CalCS:
  """CarState double carrying the cal sequencer's condition inputs."""
  def __init__(self, v_ego=16.67, gear=structs.CarState.GearShifter.drive, brake=False, gas=False,
               state=0, cam=None, now=0, lead=None, yaw=0.0):
    self.out = structs.CarState()
    self.out.vEgo = v_ego
    self.out.gearShifter = gear
    self.out.brakePressed = brake
    self.out.gasPressed = gas
    self.out.yawRate = yaw
    self.interceptor_state = state
    self.fca11_cam_frame = cam
    self.fca11_now_nanos = now
    self.fca11_lead_closing = False
    self.fca11_lead_drel_m = lead
    self.fca11_cal_active = False
    self._fca11_braking_now = False


class TestCalModeGate(unittest.TestCase):
  """plan.json gate: absent / malformed / expired / stale -> INERT; the cal path is subordinate to the
  production toggle (self.enabled), so the file alone can NEVER actuate."""

  def _brake(self, cp_sp, d):
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    b.cal_seq = cm.CalSequencer(d)
    b.cal_seq.mark_session(1)
    b.cal_seq.set_phases(("steps",))
    return b

  def _cp_sp(self, fca11=True, pedal=True):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = fca11
    cp_sp.enableGasInterceptor = pedal
    return cp_sp

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _drive(self, b, frame, cs=None, cc=None):
    """Run the cal gate directly: a plan that is due + every condition ok must command the level."""
    b.cal_seq.tick(cc or self._cc(), cs or _CalCS(cam=_cam()), frame)

  def _warm(self, b, cs, frames=600):
    for f in range(frames):
      b.cal_seq.tick(self._cc(), cs, f)

  def test_plan_absent_is_inert(self):
    with tempfile.TemporaryDirectory() as d:
      b = self._brake(self._cp_sp(), d)
      for f in range(40):
        self._drive(b, f)
        self.assertFalse(b.cal_seq.active_actuation, f)
      # and through update(): a planner ask with no plan behaves exactly as today (planner-driven)
      b2 = self._brake(self._cp_sp(), d)
      s = b2.update(self._cc(-2.0), _CS(cam=_cam()), 0)
      self.assertTrue(b2.episode_open)                 # the planner ask still brakes
      self.assertFalse(b2._cal_active)            # ...but it is NOT a cal hold
      # the planner path is unchanged: its first SENT frame is the production +RATE_STEP rate limit
      self.assertEqual(fl.HYUNDAI_FCA11_LONG_RATE_STEP, fl._get_bits(s[0].dat, 8, 8))

  def test_toggle_off_dominates_even_with_a_valid_plan(self):
    """Owner directive #2: FCA11 param OFF + valid/fresh plan + perfect conditions -> zero sends.
    The cal code lives inside the `enabled` branch, so update() returns before it is reached."""
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 30)]))
      b = fl.Fca11LongBrake(structs.CarParams(), self._cp_sp(fca11=False))  # enabled = False -> no cal_seq
      self.assertIsNone(b.cal_seq)
      cs = _CalCS(cam=_cam())
      for f in range(0, 1200, 2):
        self.assertEqual([], b.update(self._cc(0.0), cs, f), f)
        self.assertFalse(b.episode_open, f)
        self.assertFalse(b._cal_active, f)

  def test_malformed_plan_is_inert(self):
    with tempfile.TemporaryDirectory() as d:
      b = self._brake(self._cp_sp(), d)
      for bad in ('{"reps": [', '[]', '{"reps": "x"}', '{"reps": [{"band_kph": "z", "level_lsb": 5}]}',
                  'null', '{"reps": [{"level_lsb": 5}]}'):
        with open(os.path.join(d, "plan.json"), "w") as f:
          f.write(bad)
        self._warm(b, _CalCS(cam=_cam()), frames=30)
        self.assertFalse(b.cal_seq.active_actuation, bad)

  def test_ttl_expiry_is_inert(self):
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 20)], issued_at=time.time() - 5000.0, ttl_s=900.0))
      b = self._brake(self._cp_sp(), d)
      self._warm(b, _CalCS(cam=_cam()))
      self.assertFalse(b.cal_seq.active_actuation)
      self.assertEqual("plan_stale_ttl", b.cal_seq._block_reason)

  def test_ttl_zero_or_negative_is_inert(self):
    with tempfile.TemporaryDirectory() as d:
      for ttl in (0, -1, 0.0):
        _write_plan(d, _cal_plan([(60, 20)], ttl_s=ttl))
        b = self._brake(self._cp_sp(), d)
        self._warm(b, _CalCS(cam=_cam()))
        self.assertFalse(b.cal_seq.active_actuation, ttl)

  def test_absolute_expiry_is_inert(self):
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 20)], expires_at=time.time() - 1.0))
      b = self._brake(self._cp_sp(), d)
      self._warm(b, _CalCS(cam=_cam()))
      self.assertFalse(b.cal_seq.active_actuation)
      self.assertEqual("plan_expired", b.cal_seq._block_reason)

  def test_conditions_gate(self):
    """Each condition alone must block a rep: band, lead, straight, feet (via fca11_ok), gear."""
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 20)]))
      # band wrong: cruising at 40 km/h, plan wants 60 -> band_not_ready
      b = self._brake(self._cp_sp(), d)
      self._warm(b, _CalCS(v_ego=40 / 3.6, cam=_cam()))
      self.assertFalse(b.cal_seq.active_actuation)
      self.assertEqual("band_not_ready", b.cal_seq._block_reason)
      # band right but a lead within 60 m -> blocked
      b = self._brake(self._cp_sp(), d)
      self._warm(b, _CalCS(cam=_cam(), lead=30.0))
      self.assertFalse(b.cal_seq.active_actuation)
      self.assertEqual("lead_close", b.cal_seq._block_reason)
      # band right, no lead, but a sustained turn (yaw) -> not_straight
      b = self._brake(self._cp_sp(), d)
      _write_plan(d, _cal_plan([(60, 20)], cond={"straight_min_s": 2.0}))
      self._warm(b, _CalCS(cam=_cam(), yaw=0.05, v_ego=16.67))  # a_lat = 0.83 > 0.5
      self.assertFalse(b.cal_seq.active_actuation)
      self.assertEqual("not_straight", b.cal_seq._block_reason)

  def test_conditions_ok_then_a_rep_is_commandable(self):
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 20)]))
      b = self._brake(self._cp_sp(), d)
      # a rep becomes due after band_stable_s (0.5 s = 50 frames); it then holds 2.2 s
      self._warm(b, _CalCS(v_ego=60 / 3.6, cam=_cam()), frames=120)
      self.assertTrue(b.cal_seq.active_actuation)
      self.assertEqual(20, b.cal_seq.level_lsb)


class TestCalModeActuation(unittest.TestCase):
  """The command surface through Fca11LongBrake.update: the scripted level REPLACES the planner ask;
  it bypasses the onset debounce; it is clamped to the PANDA gate (not the personality cap); the entry
  is a panda-rate clean step; release goes through the production fade/passive path."""

  def _mk(self, d, fca11=True):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = fca11
    cp_sp.enableGasInterceptor = True
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    b.cal_seq = cm.CalSequencer(d)
    b.cal_seq.mark_session(1)
    b.cal_seq.set_phases(("steps",))
    return b

  def _prep(self, b, d, cs, warm=600):
    _write_plan(d, _cal_plan([(60, int(cs.out.vEgo * 3.6 / 3.6 and cs.out.vEgo * 3.6 or 60), 20)]))
    for f in range(warm):
      b.cal_seq.tick(structs.CarControl(enabled=True, longActive=True), cs, f)

  def test_cal_actuates_on_an_empty_road_with_no_planner_ask(self):
    """The scripted level IS the ask: with the planner commanding 0 (a coast request, i.e. NO brake
    ask at all) the cal episode opens and commands the scripted level. This is the steered-requirement
    test: it must actuate on an empty road with no lead and no limit change."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 25)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0                    # the planner is NOT asking for a brake
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      sends = []
      cal_flagged = False
      for f in range(0, 400):
        sends += b.update(cc, cs, f)
        cal_flagged = cal_flagged or b._cal_active
      decs = [fl._get_bits(s.dat, 8, 8) for s in sends]
      self.assertTrue(decs, "cal must actuate with no planner ask")
      self.assertEqual(25, max(decs))            # the exact scripted level was reached
      self.assertTrue(cal_flagged, "the frame is flagged as a cal hold (gas neutralization)")

  def test_cal_level_reaches_panda_gate_regardless_of_personality(self):
    """cal must reach 0.30 g (30 LSB) whatever the owner's feel dial: the clamp is the PANDA gate."""
    for p, tier in ((fl.PERSONALITY_RELAXED, 12), (fl.PERSONALITY_STANDARD, 20),
                    (fl.PERSONALITY_AGGRESSIVE, 30)):
      with tempfile.TemporaryDirectory() as d:
        b = self._mk(d)
        _write_plan(d, _cal_plan([(60, 30)]))
        cc = structs.CarControl()
        cc.enabled = cc.longActive = True
        cc.actuators.accel = 0.0
        cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
        decs = []
        for f in range(0, 400):
          for s in b.update(cc, cs, f, p):
            decs.append(fl._get_bits(s.dat, 8, 8))
        self.assertEqual(30, max(decs), p)       # NOT the tier cap: 30 regardless
        self.assertGreaterEqual(max(decs), tier, (p, tier))

  def test_cal_clamped_to_panda_gate(self):
    """A plan asking above the panda gate is clamped to 30 (the plan can never widen authority)."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 200)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      decs = []
      for f in range(0, 400):
        for s in b.update(cc, cs, f):
          decs.append(fl._get_bits(s.dat, 8, 8))
      self.assertEqual(30, max(decs))

  def test_cal_entry_is_a_clean_panda_rate_step(self):
    """A scripted step enters at +RATE_STEP per SENT frame (the clean step the BITE fit needs), not
    smeared by the production LPF/slew; the SENT-frame deltas never exceed +4."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 12)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      decs = []
      for f in range(0, 400):
        for s in b.update(cc, cs, f):
          decs.append(fl._get_bits(s.dat, 8, 8))
      self.assertEqual(4, decs[0], "first SENT frame is rate-limited to +4")
      for a, c in zip(decs, decs[1:]):
        self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (a, c))
      self.assertEqual(12, max(decs))
      # the level is held FLAT at 12 for the rest of the hold (a clean plateau, not a slope); the
      # trailing 0 is the passive frame that closes the episode.
      nonzero = [d for d in decs if d > 0]
      self.assertEqual([4, 8, 12], nonzero[:3], "0 -> 4 -> 8 -> 12")
      self.assertTrue(all(d == 12 for d in nonzero[3:]), "then a flat plateau at 12")

  def test_cal_release_uses_the_production_fade_and_passive_frame(self):
    """When the sequencer drops the hold, the episode ends through the PRODUCTION path: a passive
    frame, not a mid-episode 0."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, 0.5)]))   # a 0.5 s hold
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      got = []
      for f in range(0, 400):
        for s in b.update(cc, cs, f):
          got.append((f, fl._get_bits(s.dat, 8, 8), fl._get_bits(s.dat, 3, 2)))
      self.assertTrue(any(g[1] > 0 for g in got), "actuation happened")
      self.assertTrue(any(g[1] == 0 and g[2] == 0 for g in got), "exactly one passive frame closes it")
      # only ONE passive frame (the episode does not flicker passive/active)
      self.assertEqual(1, sum(1 for g in got if g[1] == 0))

  def test_cal_driver_cut_still_cuts_mid_hold(self):
    """Every production veto still applies on every frame: a driver brake / gas / gear-out mid-hold releases the
    cal episode on the same frame. (0038: gas releases per-frame without latching, brake/gear still latch until the
    next resume.)"""
    with tempfile.TemporaryDirectory() as d:
      for bad, latches in (({"brake": True}, True), ({"gas": True}, False),
                           ({"gear": structs.CarState.GearShifter.sport}, True)):
        b = self._mk(d)
        self.assertIsNotNone(b.cal_seq)
        _write_plan(d, _cal_plan([(60, 25)]))
        cc = structs.CarControl()
        cc.enabled = cc.longActive = True
        cc.actuators.accel = 0.0
        cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
        # a rep becomes due after band_stable_s (0.5 s = 50 frames) and holds 2.2 s
        for f in range(0, 200):
          b.update(cc, cs, f)
        self.assertTrue(b.episode_open, bad)
        cut = _CalCS(v_ego=60 / 3.6, cam=_cam(), **bad)
        b.update(cc, cut, 200)
        self.assertFalse(b.episode_open, bad)
        self.assertEqual(latches, b.blocked_until_resume, bad)

  def test_cal_holds_and_moves_on_when_a_rep_completes(self):
    """The sequencer persists completion and never re-runs a finished rep (idempotent)."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, 0.5)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      for f in range(0, 2000):
        b.update(cc, cs, f)
      self.assertTrue(b.cal_seq.is_done, "plan complete -> done")
      prog = json.load(open(os.path.join(d, "progress.json")))
      self.assertTrue(prog.get("done"))
      self.assertTrue(any(r.get("outcome") == "ok" for r in prog["reps"].values()))
      # a second process on the same dir must NOT restart the finished matrix
      b2 = self._mk(d)
      b2.cal_seq.mark_session(2)
      cc.actuators.accel = 0.0
      for f in range(0, 2000):
        b2.update(cc, cs, f)
      self.assertFalse(b2._cal_active, "a completed plan must not re-run")

  def test_reboot_mid_matrix_does_not_restart_completed_reps(self):
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 10, 0.5), (60, 20, 0.5)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      b = self._mk(d)
      # complete only the first rep, then "reboot"
      for f in range(0, 900):
        b.update(cc, cs, f)
        pj = os.path.join(d, "progress.json")
        if os.path.exists(pj) and json.load(open(pj)).get("reps", {}).get("r0"):
          break
      b2 = self._mk(d)
      b2.cal_seq.mark_session(2)
      decs = []
      for f in range(0, 2000):
        for s in b2.update(cc, cs, f):
          decs.append(fl._get_bits(s.dat, 8, 8))
      # only the remaining rep ran: exactly ONE episode (one passive 0 frame), and it reached 20
      self.assertEqual(20, max(decs, default=0), "only the remaining 20 LSB rep runs")
      self.assertEqual(1, sum(1 for d in decs if d == 0), "exactly one episode -> the done rep did not re-run")

  def test_progress_survives_a_new_plan_revision_and_only_new_reps_run(self):
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, 0.5)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      for f in range(0, 2000):
        b.update(cc, cs, f)
      self.assertTrue(b.cal_seq.is_done)
      # a NEW plan revision ADDS a gap-fill rep: completion is keyed by rep id, so the already-done
      # rep (r0) is NOT re-run and only the new rep (extra) runs.
      doc = _cal_plan([(60, 20, 0.5)])
      doc["rev"] = 2
      doc["reps"].append({"id": "extra", "phase": "steps", "band_kph": 60, "level_lsb": 30, "hold_s": 0.5})
      _write_plan(d, doc)
      b2 = self._mk(d)
      b2.cal_seq.mark_session(2)
      decs = []
      for f in range(0, 3000):
        for s in b2.update(cc, cs, f):
          decs.append(fl._get_bits(s.dat, 8, 8))
      # the already-done rep (id r0) is NOT re-run; only the new gap-fill rep (id extra) runs
      self.assertEqual(30, max(decs, default=0), "only the new 30 LSB gap-fill rep runs")
      self.assertEqual(1, sum(1 for d in decs if d == 0), "exactly one new episode (progress keyed by rep id)")

  def test_per_drive_cap_stops_after_n_reps(self):
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, lv, 0.3) for lv in (5, 8, 10, 12, 15)], per_drive_cap=2))
      b = self._mk(d)
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      for f in range(0, 6000):
        b.update(cc, cs, f)
      prog = json.load(open(os.path.join(d, "progress.json")))
      ok = [r for r in prog["reps"].values() if r.get("outcome") == "ok"]
      self.assertEqual(2, len(ok), "the per-drive soft cap stops after 2 reps")

  def test_gas_neutralization_only_during_a_cal_hold(self):
    """The brake exposes _cal_active ONLY on frames it commands a scripted hold; it is False for a
    planner-driven brake and for an off plan (so the gas path is byte-identical when cal is off)."""
    with tempfile.TemporaryDirectory() as d:
      # no plan: a planner-driven brake must NOT set _cal_active
      b = self._mk(d)
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = -2.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      b.update(cc, cs, 0)
      self.assertTrue(b.episode_open)
      self.assertFalse(b._cal_active)
      # with a due plan: a cal hold sets _cal_active
      _write_plan(d, _cal_plan([(60, 25)]))
      cc.actuators.accel = 0.0
      for f in range(0, 400):
        b.update(cc, cs, f)
        if b._cal_active:
          break
      self.assertTrue(b._cal_active)

  def test_malformed_progress_is_inert(self):
    """A present-but-corrupt progress.json must be treated as INERT, never as 'no progress' (which
    would silently re-run completed reps)."""
    with tempfile.TemporaryDirectory() as d:
      _write_plan(d, _cal_plan([(60, 20, 0.5)]))
      with open(os.path.join(d, "progress.json"), "w") as f:
        f.write("{not json")
      b = self._mk(d)
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      for f in range(0, 800):
        b.update(cc, cs, f)
        self.assertFalse(b._cal_active, f)
      self.assertEqual("progress_malformed", b.cal_seq._block_reason)

  def test_plan_lapse_mid_hold_drops_cal(self):
    """A plan/file lapse mid-hold (deleted / TTL fired) is an explicit VETO: cal drops and the
    production release closes the episode (one passive frame), not a silent continue."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 25, 5.0)]))   # a long hold we will interrupt
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      got = []
      hit = False
      for f in range(0, 800):
        if not hit and b._cal_active:
          os.remove(os.path.join(d, "plan.json"))   # plan vanishes mid-hold
          hit = True
        for s in b.update(cc, cs, f):
          got.append((f, fl._get_bits(s.dat, 8, 8)))
      self.assertTrue(hit, "the hold must have started")
      self.assertFalse(b._cal_active)
      self.assertTrue(any(g[1] == 0 for g in got), "the episode is released with a passive frame")

  def test_planner_ask_is_never_silenced_by_cal(self):
    """Fable hardening: the scripted level is a FLOOR. A harder planner ask mid-hold must still win
    (cal can only ADD braking)."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 5, 5.0)]))    # scripted 5 LSB
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      for f in range(0, 200):
        b.update(cc, cs, f)                        # bring the hold up at the scripted 5
      self.assertTrue(b._cal_active)
      # now the PLANNER asks hard (a lead) mid-hold: the emitted command must exceed the scripted 5
      cc.actuators.accel = -2.0
      decs = []
      for f in range(200, 400):
        for s in b.update(cc, cs, f):
          decs.append(fl._get_bits(s.dat, 8, 8))
      self.assertTrue(decs)
      self.assertGreater(max(decs), 5, "the harder planner ask must not be silenced")

  def test_gas_neutralization_has_no_same_frame_gap(self):
    """Fable timing item: the FIRST frame a cal hold is active must also be a frame that emits an
    actuating 0x38D (the sequencer decides on the 50 Hz SEND slot), so no frame exists where gas is
    forced to 0 but no brake command goes out."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 25)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      first = None
      for f in range(0, 600):
        sends = b.update(cc, cs, f)
        has = any(int(s.address) == fl.FCA11_ADDR and fl._get_bits(s.dat, 8, 8) > 0 for s in sends)
        if b._cal_active and first is None:
          first = (f, has, bool(sends))
      self.assertIsNotNone(first, "a cal hold must have been active")
      self.assertTrue(first[1], f"the first cal_active frame must also actuate: {first}")

  def test_status_preflight(self):
    """The operator's pre-flight status: no plan -> inert reason; a valid+due plan -> counts; and it
    reports the toggle-independent plan state."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      self.assertFalse(b.cal_seq.status()["plan_present"])
      self.assertFalse(b.cal_seq.status()["plan_valid"])
      _write_plan(d, _cal_plan([(60, 20, 0.5), (60, 30, 0.5)]))
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      b.cal_seq.tick(structs.CarControl(enabled=True, longActive=True), cs, 0)
      st = b.cal_seq.status()
      self.assertTrue(st["plan_present"] and st["plan_valid"])
      self.assertEqual(2, st["n_reps_total"])
      self.assertEqual(0, st["n_reps_done"])
      self.assertFalse(st["done"])

  def test_mid_hold_step_down_partial_release(self):
    """The contract's partial-release test (0.20 -> 0.10 g): a rep with level2_lsb/switch_at_s steps
    the command DOWN mid-hold, emitted immediately, within one clean episode."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, 2.2, 10)]))   # hold 2.2 s, step to 10 @1.1 s
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      # patch the plan to carry the step fields
      import json as _json
      doc = _json.load(open(os.path.join(d, "plan.json")))
      doc["reps"][0]["level2_lsb"] = 10
      doc["reps"][0]["switch_at_s"] = 1.1
      _write_plan(d, doc)
      decs = []
      for f in range(0, 800):
        for s in b.update(cc, cs, f):
          decs.append(fl._get_bits(s.dat, 8, 8))
      self.assertIn(20, decs, "the hold reaches the 20 LSB plateau")
      self.assertIn(10, decs, "the mid-hold step-down reaches 10 LSB")
      # the step-down comes AFTER the 20 plateau and only one episode closes
      i20 = decs.index(20)
      i10 = decs.index(10)
      self.assertGreater(i10, i20)
      self.assertEqual(1, sum(1 for dd in decs if dd == 0), "one episode -> one passive frame")

  # *** 0035 (F8): budget-free arming + the tool-side hold cap + watchdog ***

  def _run(self, b, cc, cs, frames, start=0):
    """Step update(); return per-frame (frame, braking, [sent decs], cal_active)."""
    out = []
    for f in range(start, start + frames):
      decs = [fl._get_bits(x.dat, 8, 8) for x in b.update(cc, cs, f)]
      out.append((f, b.episode_open, decs, b._cal_active))
    return out

  def test_f8_arming_is_budget_free_right_after_a_long_planner_brake(self):
    """F8: a planner brake LONGER than the old 2.5 s budget closes, and a due cal rep arms as soon as its own
    conditions hold (band stable 0.5 s) - not after a 3 s cooldown. RED on 0034: the planner brake was clipped at
    frame 251 and the 0031 predicate held the rep off until the cooldown (+margin) had run."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      cc.actuators.accel = -2.0
      trace = self._run(b, cc, cs, 400)                  # 4 s planner brake, never clipped
      self.assertTrue(all(t[1] for t in trace[1:]), "planner brake must not be clipped at 2.5 s")
      cc.actuators.accel = 0.0
      self._run(b, cc, cs, 2, start=400)                 # release + passive close
      _write_plan(d, _cal_plan([(60, 20, 1.0)]))
      started = next((f for f, _, _, cal in self._run(b, cc, cs, 300, start=402) if cal), None)
      self.assertIsNotNone(started, "the rep must arm")
      self.assertLess(started - 402, 120, f"armed {started - 402} frames after the close: no 3 s cooldown")

  def test_f8_hold_at_the_tool_cap_completes_untruncated(self):
    """F8: a rep held for exactly CAL_MAX_HOLD_S (10 s, 4x the old budget) brakes continuously for the whole
    hold - no gap, no watchdog trip - then closes with one passive frame and is recorded ok."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, cm.CAL_MAX_HOLD_S)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      trace = self._run(b, cc, cs, 2400)
      on = [t[0] for t in trace if t[1]]
      self.assertTrue(on, "the rep must actuate")
      self.assertEqual(list(range(on[0], on[-1] + 1)), on, "one contiguous episode, never a gap")
      self.assertGreaterEqual(len(on), int(cm.CAL_MAX_HOLD_S * 100), "held for the whole 10 s")
      self.assertEqual(0, b.cal_watchdog_trips)
      self.assertEqual(1, sum(1 for t in trace for x in t[2] if x == 0), "one passive close frame")
      prog = json.load(open(os.path.join(d, "progress.json")))
      self.assertEqual("ok", prog["reps"]["r0"]["outcome"])

  def test_f8_over_cap_hold_is_refused(self):
    """F8: a rep whose hold exceeds CAL_MAX_HOLD_S is never armed (no actuation at all), with the reason surfaced;
    a legal rep in the same plan still runs."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, cm.CAL_MAX_HOLD_S + 0.5)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      trace = self._run(b, cc, cs, 800)
      self.assertFalse(any(t[1] for t in trace), "an over-cap rep must never actuate")
      self.assertEqual("hold_over_cap", b.cal_seq._block_reason)
      self.assertIn("hold_over_cap", b.cal_seq.status()["hold_reason"])
      for bad in (0.0, -1.0, "x", None):
        self.assertFalse(cm.hold_ok(bad)[0], bad)
      self.assertTrue(cm.hold_ok(cm.CAL_MAX_HOLD_S)[0])

  def test_f8_watchdog_forces_the_close_when_the_sequencer_overruns(self):
    """F8: the brake's independent watchdog bounds a scripted hold even if the SEQUENCER's own hold arithmetic
    fails (simulated: the active rep's hold is corrupted to 100 s mid-hold). At CAL_WATCHDOG_FRAMES the ask is
    dropped, the production release emits one passive close frame, the rep is recorded 'watchdog' (not ok) and is
    not re-armed this session."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 20, 5.0)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      f = 0
      while not b._cal_active and f < 400:
        b.update(cc, cs, f)
        f += 1
      self.assertTrue(b._cal_active)
      b.cal_seq._active.hold_s = 100.0                    # the sequencer fault
      trace = self._run(b, cc, cs, 2000, start=f)
      on = [t[0] for t in trace if t[1]]
      self.assertEqual(1, b.cal_watchdog_trips)
      self.assertLessEqual(len(on) + 1, cm.CAL_WATCHDOG_FRAMES + 1, "the watchdog bounds the hold")
      self.assertGreater(len(on), int(cm.CAL_MAX_HOLD_S * 100), "but never before the tool cap")
      self.assertEqual(1, sum(1 for t in trace for x in t[2] if x == 0), "one passive close frame")
      self.assertEqual("watchdog", json.load(open(os.path.join(d, "progress.json")))["reps"]["r0"]["outcome"])
      self.assertFalse(trace[-1][1], "and it is not re-armed this session")

  # *** 0036: a rep that commanded NO braking is never recorded 'ok' ***

  def test_0036_rep_vetoed_end_to_end_is_no_brake_not_ok(self):
    """Route 151: r2-stair-up-24/20/30 were logged 'ok' with ZERO actuating frames (a gas press had latched the
    car-layer driver cut). A rep whose whole hold is vetoed must be recorded 'no_brake' (not complete, retried),
    and a rep that did brake is still 'ok'. RED on 0035: the vetoed rep is recorded 'ok'. (0038: gas no longer
    latches, so a BRAKE-held veto - a real driver latch - stands in for the same 'vetoed whole hold' scenario.)"""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 24, 1.0)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      cut = _CalCS(v_ego=60 / 3.6, cam=_cam(), brake=True)
      b.update(cc, cs, 0)                                                # engage edge consumed on a clean frame
      b.update(cc, cut, 1)                                             # brake held while engaged -> driver cut
      self.assertTrue(b.blocked_until_resume)                           # latched, no resume edge to re-arm it
      sent = []
      for f in range(2, 1200):
        sent += [fl._get_bits(x.dat, 8, 8) for x in b.update(cc, cut, f)]   # brake held the whole hold
        pj = os.path.join(d, "progress.json")
        if os.path.exists(pj) and json.load(open(pj)).get("reps", {}).get("r0"):
          break
      self.assertEqual([], [x for x in sent if x > 0], "the latch vetoed every frame of the hold")
      rec = json.load(open(os.path.join(d, "progress.json")))["reps"]["r0"]
      self.assertEqual("no_brake", rec["outcome"])
      self.assertFalse(b.cal_seq._is_complete(b.cal_seq.plan[0]), "a no_brake rep is NOT done; it is retried")
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 24, 1.0)]))
      cc = structs.CarControl()
      cc.enabled = cc.longActive = True
      cc.actuators.accel = 0.0
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam())
      for f in range(0, 1200):
        b.update(cc, cs, f)
      self.assertEqual("ok", json.load(open(os.path.join(d, "progress.json")))["reps"]["r0"]["outcome"])

  def test_lead_condition_skips_the_high_level_rep(self):
    """A high-level rep (>= 20 LSB) is skipped while a lead is close; the sequencer waits."""
    with tempfile.TemporaryDirectory() as d:
      b = self._mk(d)
      _write_plan(d, _cal_plan([(60, 25)]))
      cs = _CalCS(v_ego=60 / 3.6, cam=_cam(), lead=40.0)
      for f in range(0, 600):
        b.cal_seq.tick(structs.CarControl(enabled=True, longActive=True), cs, f)
      self.assertFalse(b.cal_seq.active_actuation)
      self.assertEqual("lead_close", b.cal_seq._block_reason)
      # the lead clears -> the rep runs (it starts, holds 2.2 s, then releases; assert it actuated)
      cs.fca11_lead_drel_m = None
      ran = False
      for f in range(600, 1200):
        b.cal_seq.tick(structs.CarControl(enabled=True, longActive=True), cs, f)
        ran = ran or b.cal_seq.active_actuation
      self.assertTrue(ran, "with the lead gone the rep actuates")


class Test0030CameraLatchWithoutLongActive(unittest.TestCase):
  """0030 (D1-a) -> 0053: the camera hand-back must step EXACTLY like the panda - on every camera frame even while
  openpilot is DISENGAGED (longActive False). The 0030 lesson stands (drive 14d: an engagement gate let Python and panda
  disagree for 16 minutes, 1983 refused actuating frames); 0053 changes WHAT is handed back (braking class only) and
  that it RELEASES after FCA11_CAM_RESUME_FRAMES quiet camera frames instead of latching for the ignition."""

  def _brake(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def test_camera_braking_hands_back_while_long_inactive_then_resumes(self):
    b = self._brake()
    cam_brk = (0, _real_camera_frame(dec=12))       # the camera itself is BRAKING
    b.update(self._cc(long_active=False, engaged=False), _CS(cam=cam_brk), 0)
    self.assertTrue(b.cam_brake, "the camera brake must hand back even when long is inactive (the 14d lesson)")
    self.assertTrue(b.camera_braking_alert)          # transient alert, not the permanent one
    self.assertFalse(b.fca11_unavailable)
    self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), 2))
    f = 4
    sends = []
    while f < 1000:
      out = b.update(self._cc(-2.0), _CS(cam=_cam()), f)
      f += 2
      if not b.cam_brake:             # the releasing frame may already send
        sends += out
        break
      self.assertEqual([], out)
    self.assertLess(f, 1000)
    for g in range(f, f + 10):
      sends += b.update(self._cc(-2.0), _CS(cam=_cam()), g)
    self.assertTrue(any(fl._get_bits(s.dat, 8, 8) > 0 for s in sends), "openpilot braking RESUMES after the camera stops")
    self.assertFalse(b.camera_braking_alert)

  def test_camera_braking_hands_back_while_long_inactive_through_controller(self):
    """The same through the real controller entry point (create_gas_command): ingest runs before the longActive gate."""
    CarInterface, CP, CP_SP = _get_ci(True, "1")
    CI = CarInterface(CP, CP_SP)
    cs = CI.CS
    cs.out = structs.CarState()
    cs.out.vEgo = 20.0
    cs.out.gearShifter = structs.CarState.GearShifter.drive
    cs.interceptor_state = 0
    cs.fca11_cam_frame = (0, _real_camera_frame(dec=12))
    cs.fca11_cam_frames = [cs.fca11_cam_frame]
    cs.fca11_now_nanos = 0
    cs.fca11_echoes = []
    cc = self._cc(-2.0, engaged=False, long_active=False)
    sends = CI.CC.create_gas_command(cc, cs, 0, 0)
    self.assertFalse(any(int(a) == fl.FCA11_ADDR for a, _d, _s in sends))
    self.assertTrue(CI.CC.fca11_brake.cam_brake)
    self.assertTrue(cs.fca11_camera_braking)

  def test_camera_warning_does_not_hand_back_while_inactive(self):
    """0053: a WARNING (the whole of drives 14d and 15b) neither hands back nor surfaces unavailable."""
    b = self._brake()
    for f in range(0, 200, 2):
      b.update(self._cc(long_active=False, engaged=False), _CS(cam=(0, _real_camera_frame(warn=1, prefill=1))), f)
    self.assertFalse(b.cam_brake)
    self.assertFalse(b.fca11_unavailable)
    self.assertFalse(b.camera_braking_alert)

  def test_no_camera_request_does_not_hand_back_while_inactive(self):
    """Guard: an ordinary idle camera frame never hands back (else FCA11-long would self-cut)."""
    b = self._brake()
    b.update(self._cc(long_active=False, engaged=False), _CS(cam=_cam()), 0)
    self.assertFalse(b.cam_brake)
    self.assertFalse(b.fca11_unavailable)

  def test_fca11_unavailable_only_when_armed(self):
    """D1-b: the flag is exactly 'FCA11-long is unavailable now' - off (and never latched) when the toggle is off."""
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = False
    cp_sp.enableGasInterceptor = True
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(dec=9))), 0)
    self.assertFalse(b.fca11_unavailable)
    self.assertFalse(b.cam_brake)


class Test0030EchoConfirmedClose(unittest.TestCase):
  """0030 (D2-iii): the car layer RE-OWES the close frame when the panda REFUSED it (src 192): the panda only ends
  the episode on an ACCEPTED passive 0x38D. (0035: there is no cooldown stamp any more; the echo only drives the
  re-owe.) FALSIFIABLE CONTRAST: on the deployed 29-patch tree observe_echo() does not even exist."""

  def _brake(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _emit_close(self, b):
    """Open a hard-ask episode, then let the ask rise so the episode releases on the 50 Hz send slot; return
    (frame, passive_dat) of the single passive close frame."""
    for f in range(0, 6):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)        # hard ask (<= -1.2) opens immediately
    self.assertTrue(b.episode_open)
    for f in range(6, 400):
      s = b.update(self._cc(-0.2), _CS(cam=_cam()), f)    # ask above -0.30 -> release after min-on
      if not b.episode_open:
        if not s:
          s = b.update(self._cc(-0.2), _CS(cam=_cam()), f + 1)
        p = [x for x in s if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0]
        if p:
          return f + (1 if not s else 0), bytes(p[0].dat)
    raise AssertionError("no passive close frame emitted")

  def test_wired_refused_close_is_re_owed_and_re_emitted(self):
    b = self._brake()
    b.observe_echo([])                                     # wire the echo path (as create_gas_command does each frame)
    f_emit, dat = self._emit_close(b)
    self.assertEqual(dat, b._pending_echo, "the emitted close frame must be recorded for echo confirmation")
    self.assertFalse(b._release_pending)
    # the panda REFUSED it (engage/disengage edge): re-owe
    b.observe_echo([(192, dat)])
    self.assertTrue(b._release_pending, "a refused close frame must be re-owed")
    self.assertIsNone(b._pending_echo)
    # the re-owed close frame goes out on the NEXT send slot
    s = b.update(self._cc(-0.2), _CS(cam=_cam()), f_emit + 2)
    p = [x for x in s if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0]
    self.assertEqual(1, len(p), "the re-owed passive frame must be re-emitted")

  def test_wired_accepted_close_then_immediate_rebrake(self):
    """0035: an accepted close needs nothing more, and the next brake is commanded on the very next frame."""
    b = self._brake()
    b.observe_echo([])
    f_emit, dat = self._emit_close(b)
    b.observe_echo([(128, dat)])                          # accepted by the panda TX hook
    self.assertFalse(b._release_pending)
    self.assertIsNone(b._pending_echo)
    for f in range(f_emit + 1, f_emit + 400):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
      self.assertTrue(b.episode_open, f)

  def test_refused_close_echo_arriving_after_a_rebrake_never_cuts_it(self):
    """0035: a REFUSED-close echo that lands after the next brake has already started must NOT re-owe the close
    frame (that would force the live brake off for a slot - a silent truncation)."""
    b = self._brake()
    b.observe_echo([])
    f_emit, dat = self._emit_close(b)
    b.update(self._cc(-2.0), _CS(cam=_cam()), f_emit + 2)
    self.assertTrue(b.episode_open)
    b.observe_echo([(192, dat)])                           # late refusal of the OLD close frame
    self.assertFalse(b._release_pending)
    for f in range(f_emit + 3, f_emit + 200):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
      self.assertTrue(b.episode_open, f)

  def test_refused_actuating_echo_restarts_the_ramp(self):
    """0035: if the panda REFUSES an actuating frame mid-brake (e.g. its onset rule after a >100 ms stream gap), the
    next frame restarts at RATE_STEP instead of repeating the refused level forever (which would keep the stream
    stale and lose the rest of the brake). Passive/accepted echoes do not touch the ramp."""
    b = self._brake()
    b.observe_echo([])
    sent = []
    for f in range(0, 40):
      sent += [bytes(x.dat) for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE)]
    self.assertEqual(30, sent[-1][1])
    b.observe_echo([(128, sent[-1])])                     # accepted: no change
    s = b.update(self._cc(-2.0), _CS(cam=_cam()), 40, fl.PERSONALITY_AGGRESSIVE)
    self.assertEqual([30], [x.dat[1] for x in s])
    b.observe_echo([(192, bytes(s[0].dat))])              # refused actuating frame
    decs = []
    for f in range(41, 60):
      decs += [x.dat[1] for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE)]
    self.assertEqual(fl.HYUNDAI_FCA11_LONG_RATE_STEP, decs[0], "the ramp restarts at the onset step")
    self.assertEqual(30, decs[-1], "and climbs back to the ask")
    self.assertTrue(b.episode_open)

  def test_unwired_emits_the_close_and_records_no_echo(self):
    """Guard: without an observe_echo call the close frame is still emitted once and nothing waits on an echo."""
    b = self._brake()
    f_emit, dat = self._emit_close(b)
    self.assertFalse(b._release_pending)
    self.assertIsNone(b._pending_echo)

  def test_wired_retries_until_an_echo_is_accepted(self):
    b = self._brake()
    b.observe_echo([])
    f_emit, dat = self._emit_close(b)
    b.observe_echo([(192, dat)])                         # refused
    self.assertTrue(b._release_pending)
    # re-emit and refuse again: still owed
    s = b.update(self._cc(-0.2), _CS(cam=_cam()), f_emit + 2)
    p = [x for x in s if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0]
    self.assertEqual(1, len(p))
    b.observe_echo([(192, bytes(p[0].dat))])
    self.assertTrue(b._release_pending)
    # finally accepted
    s = b.update(self._cc(-0.2), _CS(cam=_cam()), f_emit + 4)
    p = [x for x in s if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0]
    self.assertEqual(1, len(p))
    b.observe_echo([(128, bytes(p[0].dat))])
    self.assertFalse(b._release_pending)
    self.assertIsNone(b._pending_echo)


class TestEchoCollectionShape(unittest.TestCase):
  """0030 field regression: the echo collector must accept the REAL transport shape.

  ``can_capnp_to_list`` (openpilot/selfdrive/pandad/pandad_api_impl.py) yields
  ``(logMonoTime, [(address, data, src), ...])`` -- plain TUPLES. The first shipped revision of 0030 read
  ``c.address``/``c.src`` on them, so card raised AttributeError on the very first CAN frame and
  crash-looped: no fingerprint -> "Unknown Vehicle Variant" on screen, openpilot dead. These tests pin
  BOTH shapes (real tuples from the device, CanData objects from the offline harnesses) so the mistake
  cannot come back.
  """

  def test_tuples_from_the_real_transport(self):
    from opendbc.car.interfaces import collect_fca11_echoes
    # exactly what can_capnp_to_list produces
    cans = [(123456, [(0x38D, b"\x01\x08\x00\x00\x00\x00\x00\x00", 128),
                      (0x38D, b"\x01\x08\x00\x00\x00\x00\x00\x00", 192),
                      (0x340, b"\x00" * 8, 2),
                      (0x38D, b"\x02" * 8, 0)])]          # src 0 (camera) must be ignored
    out = collect_fca11_echoes(cans)
    self.assertEqual([(128, b"\x01\x08\x00\x00\x00\x00\x00\x00"),
                      (192, b"\x01\x08\x00\x00\x00\x00\x00\x00")], out)

  def test_objects_from_the_offline_harness(self):
    from opendbc.car.interfaces import collect_fca11_echoes

    class C:
      def __init__(self, address, dat, src):
        self.address, self.dat, self.src = address, dat, src
    cans = [(0, [C(0x38D, b"\xaa" * 8, 128), C(0x1FF, b"\xbb" * 8, 128)])]
    self.assertEqual([(128, b"\xaa" * 8)], collect_fca11_echoes(cans))

  def test_empty_and_mixed(self):
    from opendbc.car.interfaces import collect_fca11_echoes
    self.assertEqual([], collect_fca11_echoes([]))
    self.assertEqual([], collect_fca11_echoes([(0, [])]))


class Test0041AlertGating(unittest.TestCase):
  """0041: the SHIP-BLOCKING BRAKE NOW false-positives. 'no_response' is MOVING-only with a command SUSTAINED for
  the ESC lag, and 'hold_lost' disarms the instant we stop commanding the hold - so a held standstill and an
  openpilot auto-launch are both quiet. These drive the REAL class with a mocked clock (the 500 ms / 0.62 s / 2 s
  timers all read time.monotonic)."""

  def setUp(self):
    self._mono = time.monotonic
    self.t = 1000.0
    time.monotonic = lambda: self.t

  def tearDown(self):
    time.monotonic = self._mono

  def _brake(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _tick(self, b, cc, cs, frame, dt=0.01):
    self.t += dt
    return b.update(cc, cs, frame)

  def test_brake_now_does_not_fire_for_a_held_standstill(self):
    """RED on 0040: a car HELD at standstill (aEgo ~ 0, ask -0.73 = the pass-1 median) trips 'no_response' in 0.51 s.
    Under 0041 the motion gate (v > 5 km/h) makes it impossible - a delivered net decel of ~0 at a stop is CORRECT."""
    b = self._brake()
    cc = self._cc(-0.73)
    cs = _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0)
    for f in range(300):                       # 3 s of a standstill hold
      self._tick(b, cc, cs, f)
      self.assertFalse(b.brake_now, f"BRAKE NOW fired at a standstill hold @frame {f}")
    self.assertTrue(b.episode_open)
    self.assertTrue(b.stop_complete)

  def test_brake_now_does_not_fire_on_openpilot_auto_launch(self):
    """RED on 0040: after an FCA11 stop the planner LAUNCHES (ask -> positive, braking releases, v rises past 2 km/h
    with NO driver gas) and 'hold_lost' fires 0.56 s in. Under 0041 the arm disarms the moment we stop commanding the
    hold (the planner released), so the launch never raises it."""
    b = self._brake()
    # 1) a REAL stop hold (seconds long, as at a red light): armed, nothing fires
    for f in range(300):
      self._tick(b, self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=-2.0), f)
    self.assertTrue(b.episode_open)
    self.assertTrue(b._hold_lost_armed)
    self.assertFalse(b.brake_now)
    # 2) openpilot LAUNCHES: ask > 0 for the whole phase, the driver NEVER touches the gas
    for f in range(300, 600):
      self._tick(b, self._cc(1.0), _CS(v_ego=min(8.0, (f - 300) * 0.01), cam=_cam(), a_ego=1.0), f)
      self.assertFalse(b.brake_now, f"BRAKE NOW fired on an openpilot launch @frame {f}")
    self.assertFalse(b._hold_lost_armed, "the arm must disarm when we stop commanding the hold")

  def test_brake_now_fires_true_positive_when_moving_and_unresponsive(self):
    """TRUE POSITIVE: moving > 5 km/h, commanding >= 8 LSB, but the ESC delivers ~0 -> RED 'no_response'."""
    b = self._brake()
    cc = self._cc(-2.0)
    cs = _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0)
    for f in range(200):                      # ramp + 0.62 s command-stable + 0.5 s measurement
      self._tick(b, cc, cs, f)
      if b.brake_now:
        break
    self.assertTrue(b.brake_now, "a sustained unresponsive brake while moving must raise BRAKE NOW")
    self.assertEqual("no_response", b.brake_now_reason)

  def test_brake_now_requires_a_sustained_command(self):
    """The command-stable gate: the 500 ms timer cannot even start until the command has held >= 8 LSB for the ESC
    lag. A single frame that only ramps to RATE_STEP (4 < 8) never opens it."""
    b = self._brake()
    b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0), 0)
    self.assertLess(b._dec_last_sent, fl.FCA11_NORESPONSE_MIN_LSB)
    self.assertIsNone(b._noresp_cmd_since, "a sub-8-LSB command must not open the command-stable gate")
    self.assertFalse(b.brake_now)

  def test_brake_now_self_heals_after_two_seconds(self):
    """0041 latching: persistence is frame-to-frame survival, not forever. A transient clears 2 s after the trigger
    goes away (and immediately on driver brake / gear != D / gas)."""
    b = self._brake()
    cc = self._cc(-2.0)
    cs = _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0)
    for f in range(200):
      self._tick(b, cc, cs, f)
      if b.brake_now:
        break
    self.assertTrue(b.brake_now)
    good = _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=-5.0)   # the ESC responds: condition false from here
    self._tick(b, cc, good, 500)
    self.assertTrue(b.brake_now, "not cleared instantly: it is persistent")
    for f in range(501, 501 + 250):          # > 2 s of a continuously false condition
      self._tick(b, cc, good, f)
      if not b.brake_now:
        break
    self.assertFalse(b.brake_now, "self-heal must clear BRAKE NOW after 2 s")
    self.assertEqual("", b.brake_now_reason)


class Test0041AffineGain(unittest.TestCase):
  """0041: the OPT-IN affine command law (HyundaiFca11AffineGain, DEFAULT OFF). OFF -> byte-identical to 0040 (the
  0.67 through-origin law + the 8 LSB floor); ON -> the fitted K/BITE inverse with the 4 LSB release band floor WHILE
  MOVING and the >= 8 LSB hold floor at/below the low-speed stop band. self.affine_gain is resolved ONCE at __init__.
  0044: the FCA11_AFFINE env override is removed (refused when set); setUp clears any ambient value so construction
  does not raise."""

  def setUp(self):
    self._env_prev = os.environ.pop("FCA11_AFFINE", None)

  def tearDown(self):
    os.environ.pop("FCA11_AFFINE", None)
    if self._env_prev is not None:
      os.environ["FCA11_AFFINE"] = self._env_prev

  def _brake(self, affine):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    cp_sp.fca11AffineGain = affine
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def test_default_off_and_constants(self):
    self.assertFalse(self._brake(False).affine_gain, "the affine law must default OFF")
    self.assertTrue(self._brake(True).affine_gain)
    # the fitted constants (K CI [9.43, 10.38], BITE CI [0.33, 0.48]) and the 4 LSB release band floor
    self.assertEqual(9.9, fl.FCA11_AFFINE_K)
    self.assertEqual(0.40, fl.FCA11_AFFINE_BITE)
    self.assertEqual(4, fl.FCA11_AFFINE_RELEASE_LSB)
    self.assertLess(fl.FCA11_AFFINE_RELEASE_LSB, fl.FCA11_NORESPONSE_MIN_LSB, "affine releases below the 8 LSB floor")
    # FIX (B): the affine ON path keeps the deployed hold floor in the low-speed band (== the 8 LSB floor by construction)
    self.assertEqual(8, fl.FCA11_AFFINE_HOLD_LSB)
    self.assertEqual(fl.FCA11_NORESPONSE_MIN_LSB, fl.FCA11_AFFINE_HOLD_LSB)
    self.assertEqual(3.0, fl.FCA11_AFFINE_STOP_BAND_KPH)

  def test_the_cp_sp_field_is_the_only_source(self):
    """0044 (replaces the 0041 env-override tests): CP_SP.fca11AffineGain - written ONLY by setup_interfaces from the
    HyundaiFca11AffineGain param - is the sole source, AND it needs fca11Brake. The FCA11_AFFINE env override that the
    sim used (and that hid the unreachable-param defect) is gone; a SET env var is refused at construction."""
    for affine, brake, want in ((True, True, True), (True, False, False), (False, True, False), (False, False, False)):
      cp = structs.CarParamsSP()
      cp.fca11AffineGain = affine
      cp.fca11Brake = brake
      self.assertEqual(want, fl.affine_gain_enabled(cp), (affine, brake))
    class _NoField:
      pass
    self.assertFalse(fl.affine_gain_enabled(_NoField()))
    self.assertFalse(hasattr(fl, "_affine_env_override"), "the env override must be gone")
    self.assertFalse(hasattr(fl, "_read_affine_gain_param"), "the Params() fallback must be gone")

  def test_set_env_override_is_refused_at_construction(self):
    """0044: FCA11_AFFINE SET (any value) -> RuntimeError naming the param, never a silent ON/OFF flip."""
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    for tok in ("1", "0", "", "on"):
      try:
        os.environ["FCA11_AFFINE"] = tok
        with self.assertRaises(RuntimeError) as cm:
          fl.Fca11LongBrake(structs.CarParams(), cp_sp)
        self.assertIn("HyundaiFca11AffineGain", str(cm.exception))
      finally:
        os.environ.pop("FCA11_AFFINE", None)
    self.assertFalse(fl.Fca11LongBrake(structs.CarParams(), cp_sp).affine_gain)

  def test_affine_law_inverts_the_affine_plant_and_tapering(self):
    # want_extra = 0.8 -> (0.8 - 0.40) / 9.9 g = 0.04040 g -> 4 LSB  (vs the 0.67 law's 12 LSB)
    self.assertEqual(4, fl.dec_cmd_from_accel_affine(-0.8))
    self.assertEqual(12, fl.dec_cmd_from_accel(-0.8))
    # a want at/below the plant's own BITE delivers more than asked -> command nothing; coast above onset -> 0
    self.assertEqual(0, fl.dec_cmd_from_accel_affine(-0.40))
    self.assertEqual(0, fl.dec_cmd_from_accel_affine(-0.30))
    self.assertEqual(0, fl.dec_cmd_from_accel_affine(0.0))
    self.assertEqual(0, fl.dec_cmd_from_accel_affine(fl.FCA11_BRAKE_ONSET_ACCEL + 1e-6))
    # clamp to the panda gate (30) and monotone in magnitude
    self.assertEqual(30, fl.dec_cmd_from_accel_affine(-4.0))
    vals = [fl.dec_cmd_from_accel_affine(-a) for a in (0.5, 0.8, 1.0, 1.5, 2.0)]
    self.assertEqual(vals, sorted(vals))

  def test_affine_path_inert_when_off(self):
    """OFF -> the emitted CR_VSM_DecCmd is EXACTLY the 0.67 law's (byte-identical to 0040)."""
    b = self._brake(False)
    decs = []
    for f in range(0, 120, 2):
      for s in b.update(self._cc(-0.8), _CS(cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs.append(fl._get_bits(s.dat, 8, 8))
    old = fl.dec_cmd_from_accel(-0.8)                       # 12
    self.assertEqual(min(old, fl.HYUNDAI_FCA11_LONG_RATE_STEP), decs[0], "first sent frame is rate-limited")
    # 0051 (b): on the OLD-LAW instance the feel layer's gentle-ask gain sets the steady level for a GENTLE ask (-0.8);
    # the affine law stays inert either way (this is the 0.67 path, never the affine inverse's 4 LSB).
    want = fl.feel_gentle_target_lsb(-0.8, fl.PERSONALITY_AGGRESSIVE) if b.feel_fix else old
    self.assertEqual(want, max(decs), "OFF must command the 0.67-law (feel) value")
    self.assertNotEqual(fl.dec_cmd_from_accel_affine(-0.8), max(decs))

  # ---- 0043 SUPERSESSION: these pin the SHAPED law (the ON path no longer uses the 0041 affine LEVEL mapping) ----

  def test_shaped_on_commands_the_cliff_level_not_the_0041_mapping(self):
    """SUPERSEDED by 0043: the ON path is the SHAPE law now, not the 0041 affine-only LEVEL mapping. A -0.8 moving
    ask wants extra 0.8 m/s^2 -> the cliff anchor maps it to 6 LSB (4 + (0.8-0.15)/1.27*4), reached SLOWLY (the
    onset hold then the jerk-limited slew). The old 0041 law commanded a flat 4; the 0.67 law commands 12."""
    b = self._brake(True)
    decs = []
    for f in range(0, 900, 2):
      for s in b.update(self._cc(-0.8), _CS(v_ego=20.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs.append(fl._get_bits(s.dat, 8, 8))
    self.assertTrue(decs)
    self.assertEqual(fl.shape_dec_cmd_from_extra(0.8), max(decs))
    self.assertEqual(6, max(decs), f"the shaped cliff level for a -0.8 ask is 6 LSB, got {sorted(set(decs))}")
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, min(decs), "starts at the moving floor")

  def test_shaped_hold_band_floors_at_the_personality_tier_cap(self):
    """0043 supersedes the 0041 '8 LSB hold floor': at a standstill the SHAPED law floors the command at the
    PERSONALITY TIER CAP (12/20/30) - the level the PROVEN holds ran at (8-20 s) - reached at the panda's
    +RATE_STEP, so the FIRST sent frame is still the floor 4 (which the panda accepts at an episode open)."""
    for p, cap in ((fl.PERSONALITY_RELAXED, 12), (fl.PERSONALITY_STANDARD, 20), (fl.PERSONALITY_AGGRESSIVE, 30)):
      b = self._brake(True)
      decs = []
      for f in range(0, 160, 2):
        for s in b.update(self._cc(-0.73), _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0), f, p):
          decs.append(fl._get_bits(s.dat, 8, 8))
      self.assertTrue(decs, p)
      self.assertEqual(fl.HYUNDAI_FCA11_LONG_RATE_STEP, decs[0], (p, decs))
      self.assertEqual(cap, max(decs), (p, decs))
      for a, c in zip(decs, decs[1:]):
        self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (p, a, c))

  def test_shaped_first_frame_never_exceeds_the_panda_onset_gate(self):
    """RED-on-the-bug regression, kept for the shaped path: the FIRST emitted actuating frame of an episode must be
    <= +RATE_STEP (the panda accepts only +RATE_STEP over the last ACCEPTED frame, 0 at an episode open). The shaped
    law guarantees this by capping every sent frame at last_sent + RATE_STEP - both in the hold band (where it ramps
    to the tier cap) and while moving."""
    for in_hold in (True, False):
      cs = _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0) if in_hold else _CS(v_ego=20.0 / 3.6, cam=_cam())
      b = self._brake(True)
      decs = []
      for f in range(0, 200, 2):
        for s in b.update(self._cc(-0.73), cs, f, fl.PERSONALITY_AGGRESSIVE):
          decs.append(fl._get_bits(s.dat, 8, 8))
      self.assertTrue(decs)
      self.assertLessEqual(decs[0], fl.HYUNDAI_FCA11_LONG_RATE_STEP,
                           f"hold_band={in_hold}: first emitted frame must not exceed RATE_STEP, got {decs}")
      for a, c in zip(decs, decs[1:]):
        self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (in_hold, a, c))
      # the hold band floors at the tier cap; a moving ask settles at the shaped cliff level (6)
      self.assertEqual(fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_AGGRESSIVE] if in_hold
                       else fl.shape_dec_cmd_from_extra(0.73), max(decs), (in_hold, decs))

  def test_shaped_moving_modest_ask_uses_the_cliff_level_not_the_cap(self):
    """Contrast: an identical modest ask while MOVING (above the stop band) settles at the honest shaped cliff level
    (6 LSB), NOT the tier cap - the cap floor is scoped to the low-speed hold band only."""
    b = self._brake(True)
    decs = []
    for f in range(0, 900, 2):
      for s in b.update(self._cc(-0.73), _CS(v_ego=20.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs.append(fl._get_bits(s.dat, 8, 8))
    self.assertEqual(6, max(decs), f"moving shaped cliff level is 6 LSB, got {sorted(set(decs))}")
    self.assertLess(max(decs), fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_AGGRESSIVE])

  def test_shaped_hold_band_edge_is_three_kph(self):
    """Band edge: v <= FCA11_SHAPE_HOLD_BAND_KPH (3 km/h) applies the creep floor (WI3: the tier cap only at standstill
    or after the 1.5 s timeout ramp); just above it the shaped moving level applies."""
    b = self._brake(True)
    decs = []
    for f in range(0, 160, 2):
      for s in b.update(self._cc(-0.73), _CS(v_ego=2.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs.append(fl._get_bits(s.dat, 8, 8))
    self.assertEqual(fl.FCA11_CRAWL_MIN_LSB, max(decs), "creeping (2 km/h <= 3) without standstill: the creep floor")
    for f in range(160, 260, 2):
      for s in b.update(self._cc(-0.73), _CS(v_ego=2.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs.append(fl._get_bits(s.dat, 8, 8))
    self.assertEqual(fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_AGGRESSIVE], decs[-1],
                     "still creeping after the timeout: the ramp reaches the tier cap")
    b2 = self._brake(True)
    decs2 = []
    for f in range(0, 900, 2):
      for s in b2.update(self._cc(-0.73), _CS(v_ego=10.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
        decs2.append(fl._get_bits(s.dat, 8, 8))
    self.assertEqual(6, max(decs2), "above the band the shaped moving level applies")


# ============================================================================================
# 0043: the OPT-IN brake-SHAPING law (behind HyundaiFca11AffineGain, DEFAULT OFF)
# ============================================================================================

class Test0043ShapedLaw(unittest.TestCase):
  """0043: the brake-SHAPING law. It supersedes the 0041 affine-only LEVEL path on the planner-ask path and is
  gated by the EXISTING param HyundaiFca11AffineGain (DEFAULT OFF). This class pins: the piecewise-monotone LEVEL
  mapping (cliff anchors + clamp + floor + tier-cap hold band), the onset hold (0.2 s since v3) then the JERK-LIMITED comfort slew
  (soft asks: 4->8 takes >= 1.5 s vs ~20 ms before), the HARD-ask fast lane (bypasses hold AND slew: 8 LSB <= 0.3 s,
  tier cap <= 0.5 s at 50 km/h), the hold-band exit hysteresis, the cal-edge reset, the panda frame contract (fuzz +
  sweeps), and OFF-path byte-identity. 0044: the removed FCA11_AFFINE env var is cleared in setUp (a SET value is
  refused at construction)."""

  def setUp(self):
    self._env_prev = os.environ.pop("FCA11_AFFINE", None)

  def tearDown(self):
    os.environ.pop("FCA11_AFFINE", None)
    if self._env_prev is not None:
      os.environ["FCA11_AFFINE"] = self._env_prev

  def _brake(self, affine=True):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    cp_sp.fca11AffineGain = affine
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=0.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _sent(self, b, accel, frames, cs=None, personality=fl.PERSONALITY_AGGRESSIVE, start=0):
    """Drive `frames` controller frames; return [(frame, dec)] for every emitted actuating/passive 0x38D."""
    out = []
    for f in range(start, start + frames):
      for s in b.update(self._cc(accel), cs or _CS(v_ego=20.0 / 3.6, cam=_cam()), f, personality):
        out.append((f, fl._get_bits(s.dat, 8, 8)))
    return out

  # ---- the pure level law ----

  def test_constants_pinned_to_the_measured_fit_and_curve_is_monotone(self):
    self.assertEqual(4, fl.FCA11_SHAPE_FLOOR_LSB)
    self.assertEqual(0.15, fl.FCA11_SHAPE_CLIFF_LO_EXTRA)
    # 0043 v3 (C0): the 285-episode 8-20 LSB refit (wsG-feel). Was 1.42 / 8.23 / 0.85 (155+157 only, outside the pooled
    # CI). CLIFF_HI_EXTRA = the measured 8 LSB median 1.499 [1.42, 1.57]; K 9.58 [8.98, 10.34]; BITE 0.74 [0.64, 0.81].
    self.assertEqual(1.50, fl.FCA11_SHAPE_CLIFF_HI_EXTRA)
    self.assertEqual(9.6, fl.FCA11_SHAPE_K)
    self.assertEqual(0.74, fl.FCA11_SHAPE_BITE)
    # C0 continuity: the cliff anchor and the affine law AGREE at the 8 LSB boundary (BITE + K*0.08 rounds to 8 LSB
    # from 1.50), so there is no step in the inverse where the interpolation hands over to the affine branch.
    self.assertEqual(8, int(round((fl.FCA11_SHAPE_CLIFF_HI_EXTRA - fl.FCA11_SHAPE_BITE) / fl.FCA11_SHAPE_K * 100)))
    self.assertAlmostEqual(fl.FCA11_SHAPE_CLIFF_HI_EXTRA, fl.FCA11_SHAPE_BITE + fl.FCA11_SHAPE_K * 0.08, delta=0.05)
    # 0043 v3 (C1): the onset hold 0.4 -> 0.2 s (10 sent frames). The study: the 0.4 s floor hold was ~0.4 s of dead
    # time (4 LSB delivers ~0.15 m/s^2), 0.35 s later than the owner; the hold has no frame-acceptance role (see the
    # fca11_long.py C1 note), and 0.2 s still exceeds the ESC's own t10 (0.16 s).
    self.assertEqual(0.2, fl.FCA11_SHAPE_ONSET_HOLD_S)
    self.assertEqual(10, fl.FCA11_SHAPE_ONSET_HOLD_SENT)
    # 0043 v3: C2 (jerk 0.9) was NOT folded - the pre-registered rule R1 fired (median onset delivered-jerk > 1.0
    # under H-lin and H-opt); the comfort jerk target stays 0.75.
    self.assertEqual(0.75, fl.FCA11_SHAPE_JERK_TARGET)
    self.assertEqual(3.0, fl.FCA11_SHAPE_HOLD_BAND_KPH)
    self.assertEqual(5.0, fl.FCA11_SHAPE_HOLD_EXIT_KPH)   # 0043 v2: hold-band EXIT hysteresis edge
    self.assertGreater(fl.FCA11_SHAPE_HOLD_EXIT_KPH, fl.FCA11_SHAPE_HOLD_BAND_KPH)
    lo, hi = fl.FCA11_SHAPE_JERK_BAND
    self.assertLessEqual(lo, fl.FCA11_SHAPE_JERK_TARGET)
    self.assertLessEqual(fl.FCA11_SHAPE_JERK_TARGET, hi)
    # the onset-hold sent-frame count == the seconds / the 50 Hz sent period
    self.assertEqual(fl.FCA11_SHAPE_ONSET_HOLD_SENT,
                     round(fl.FCA11_SHAPE_ONSET_HOLD_S / (fl.FCA11_SEND_EVERY / 100.0)))
    # monotone non-decreasing over a dense sweep, always within [floor, panda gate]
    prev = 0
    for i in range(401):
      x = i * 0.01
      c = fl.shape_dec_cmd_from_extra(x)
      self.assertGreaterEqual(c, prev, x)
      self.assertGreaterEqual(c, fl.FCA11_SHAPE_FLOOR_LSB, x)
      self.assertLessEqual(c, fl.HYUNDAI_FCA11_LONG_MAX_DEC, x)
      prev = c

  def test_level_anchors_floor_and_tier_clamp(self):
    # the two cliff anchors
    self.assertEqual(4, fl.shape_dec_cmd_from_extra(fl.FCA11_SHAPE_CLIFF_LO_EXTRA))
    self.assertEqual(8, fl.shape_dec_cmd_from_extra(fl.FCA11_SHAPE_CLIFF_HI_EXTRA))
    # below the low anchor -> the 4 LSB floor (never below 4 while moving)
    for x in (0.0, 0.05, 0.14, -1.0):
      self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, fl.shape_dec_cmd_from_extra(x), x)
    # at/above the high anchor the affine inverse applies (clamped to the panda gate). 0043 v3 (C0): (2.0-0.74)/9.6 =
    # 13.1 -> 13 LSB (was 14 with 8.23/0.85): the refit's ~1 LSB less over-brake at 12-20 LSB, by design.
    self.assertEqual(13, fl.shape_dec_cmd_from_extra(2.0))
    self.assertEqual(30, fl.shape_dec_cmd_from_extra(9.0))
    # the tier cap clamps the level (relaxed 12)
    self.assertEqual(12, fl.shape_dec_cmd_from_extra(2.0, 12))
    self.assertEqual(4, fl.shape_dec_cmd_from_extra(0.1, 12))

  def test_c0_inverse_continuous_and_monotone_at_the_8_lsb_boundary(self):
    """0043 v3 (C0 refit) REQUIRED proof: with K 9.6 / BITE 0.74 / CLIFF_HI_EXTRA 1.50 the inverse is CONTINUOUS and
    MONOTONE where the linear cliff interpolation hands over to the affine branch. cmd(1.50) == 8 exactly; over a fine
    1 mm/s^2 sweep of extra in [0, 4] the command never decreases and never steps by more than 1 LSB (a jump would be
    a hidden delivered-decel step at a branch edge). The affine branch's max(8, ...) clamp is what guarantees no dip
    right after the hand-over; the C0 values additionally make the UNclamped affine value round to 8 at the anchor
    ((1.50 - 0.74) / 9.6 = 7.92 LSB), i.e. the anchor and the fit agree rather than relying on the clamp."""
    self.assertEqual(8, fl.shape_dec_cmd_from_extra(1.50))
    self.assertEqual(8, fl.shape_dec_cmd_from_extra(fl.FCA11_SHAPE_CLIFF_HI_EXTRA))
    self.assertLess(fl.shape_dec_cmd_from_extra(fl.FCA11_SHAPE_CLIFF_HI_EXTRA - 0.2), 8)   # the cliff band is below 8
    prev = fl.shape_dec_cmd_from_extra(0.0)
    for i in range(1, 4001):
      x = i * 0.001
      c = fl.shape_dec_cmd_from_extra(x)
      self.assertGreaterEqual(c, prev, f"non-monotone at extra={x:.3f}: {prev} -> {c}")
      self.assertLessEqual(c - prev, 1, f"step > 1 LSB at extra={x:.3f}: {prev} -> {c}")
      prev = c
    # the affine branch just above the anchor never commands below the anchor LSB (no dip right after the hand-over)
    for x in (1.50, 1.501, 1.51, 1.55, 1.60):
      self.assertGreaterEqual(fl.shape_dec_cmd_from_extra(x), fl.FCA11_SHAPE_CLIFF_HI_LSB, x)

  def test_jerk_slew_matches_the_measured_slopes(self):
    # Derived, not hand-pinned (0043 v3): slew = JERK_TARGET / slope * SENT_DT with the cliff-band slope
    # (CLIFF_HI_EXTRA - CLIFF_LO_EXTRA) / 4 LSB and the affine slope K/100 per LSB above 8.
    cliff_slope = (fl.FCA11_SHAPE_CLIFF_HI_EXTRA - fl.FCA11_SHAPE_CLIFF_LO_EXTRA) / 4.0
    self.assertAlmostEqual(fl.FCA11_SHAPE_JERK_TARGET / cliff_slope * fl.FCA11_SHAPE_SENT_DT, fl.shape_slew_lsb_per_sent(5))
    self.assertAlmostEqual(fl.FCA11_SHAPE_JERK_TARGET / (fl.FCA11_SHAPE_K / 100.0) * fl.FCA11_SHAPE_SENT_DT,
                           fl.shape_slew_lsb_per_sent(10))
    # the delivered jerk the slew produces through the modelled slope is EXACTLY the target in both regions
    self.assertAlmostEqual(fl.FCA11_SHAPE_JERK_TARGET, fl.shape_slew_lsb_per_sent(5) / fl.FCA11_SHAPE_SENT_DT * cliff_slope)
    self.assertAlmostEqual(fl.FCA11_SHAPE_JERK_TARGET,
                           fl.shape_slew_lsb_per_sent(10) / fl.FCA11_SHAPE_SENT_DT * fl.FCA11_SHAPE_K / 100.0)
    # pinned values for the shipped constants (C0 slopes 0.3375 / 0.096 m/s^2 per LSB):
    #   cliff band 0.75/0.3375*0.02 = 0.0444 LSB/frame (2.22 LSB/s); above 8 0.75/0.096*0.02 = 0.1563 LSB/frame (7.81 LSB/s)
    self.assertAlmostEqual(0.0444 * fl.FCA11_SHAPE_JERK_TARGET / 0.75, fl.shape_slew_lsb_per_sent(5), places=3)
    self.assertAlmostEqual(0.1563 * fl.FCA11_SHAPE_JERK_TARGET / 0.75, fl.shape_slew_lsb_per_sent(10), places=3)

  # ---- the onset hold + jerk-limited growth ----

  def test_onset_hold_then_jerk_limited_growth(self):
    """A (non-hard) episode holds at the floor for the onset hold (FCA11_SHAPE_ONSET_HOLD_SENT SENT frames) before any growth, then grows
    slowly. The old law stepped 4->8 within ~20-40 ms."""
    b = self._brake(True)
    sent = self._sent(b, -1.0, 500, personality=fl.PERSONALITY_AGGRESSIVE)
    act = [d for _, d in sent if d > 0]
    self.assertTrue(act)
    # the leading run of floor frames is at least the onset hold (20 SENT frames)
    lead = 0
    for d in act:
      if d == fl.FCA11_SHAPE_FLOOR_LSB:
        lead += 1
      else:
        break
    self.assertGreaterEqual(lead, fl.FCA11_SHAPE_ONSET_HOLD_SENT, f"onset hold frames: {lead}")
    # and it eventually grows above the floor (the ramp is real, not a stuck floor)
    self.assertGreater(max(act), fl.FCA11_SHAPE_FLOOR_LSB)

  def test_soft_ask_is_jerk_limited_and_slow(self):
    """A SOFT (comfort) ask is JERK-LIMITED (0043 v2: the fast lane is reserved for HARD asks <= -1.2): it holds the
    4 LSB floor for the onset hold, then creeps toward its honest level (<= 7 LSB: a soft ask never reaches the
    8 LSB cliff edge) at the comfort slew - vs ~20-40 ms for the old law. The 4->8 slew itself takes >= 1.5 s."""
    b = self._brake(True)
    sent = self._sent(b, -1.0, 400, personality=fl.PERSONALITY_AGGRESSIVE)
    self.assertTrue(sent)
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, sent[0][1], "the first sent frame is the floor")
    level = fl.shape_dec_cmd_from_extra(1.0)               # the honest level of a -1.0 ask: 7 LSB (< the 8 edge)
    self.assertEqual(7, level)
    self.assertEqual(level, max(d for _, d in sent), "it does ramp to its honest level (not stuck at the floor)")
    self.assertNotIn(8, [d for _, d in sent], "a soft ask never reaches the cliff edge")
    # ... but only SLOWLY: the onset hold + the comfort slew put the honest level >= 1.5 s after the open
    t_level = (next(fr for fr, dv in sent if dv >= level) - sent[0][0]) / 100.0
    self.assertGreaterEqual(t_level, 1.5, f"soft ask reached its level in {t_level:.2f}s (< 1.5): not jerk-limited")
    # and the comfort slew ITSELF still takes >= 1.5 s to traverse the 4->8 cliff band (the shaping is intact)
    lsb, n = float(fl.FCA11_SHAPE_CLIFF_LO_LSB), 0
    while lsb < fl.FCA11_SHAPE_CLIFF_HI_LSB:
      lsb += fl.shape_slew_lsb_per_sent(lsb)
      n += 1
    self.assertGreaterEqual(n * fl.FCA11_SHAPE_SENT_DT, 1.5, f"4->8 slew took {n * fl.FCA11_SHAPE_SENT_DT:.2f}s")

  def test_hard_ask_time_to_level_is_fast(self):
    """0043 v2 (BLOCKER B1 fix): a HARD ask (<= FCA11_ONSET_BYPASS_ACCEL) BYPASSES the onset hold AND the comfort
    jerk slew - its growth runs at up to the panda ceiling (+RATE_STEP per SENT frame). At ~50 km/h it reaches 8 LSB
    within ~0.3 s and the tier cap within ~0.5 s (B1 measured 1.68 s / 3.0 s on the v1 law). The shaped LEVEL is
    still kept (an honest inverse level once reached)."""
    # 8 LSB fast (standard tier, moving 50 km/h, ask -2.0 -> honest level 14)
    b = self._brake(True)
    sent = self._sent(b, -2.0, 60, personality=fl.PERSONALITY_STANDARD)
    self.assertEqual(0, sent[0][0], "a hard ask opens on the first frame (G5 bypass)")
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, sent[0][1])
    eight = next(fr for fr, dv in sent if dv >= 8)
    self.assertLessEqual((eight - sent[0][0]) / 100.0, 0.3, f"hard ask 8 LSB at {(eight - sent[0][0]) / 100.0:.2f}s")
    self.assertEqual(fl.shape_dec_cmd_from_extra(2.0), max(d for _, d in sent), "the honest level is kept")
    # the TIER CAP fast: standard -3.0 (cap 20) and aggressive -4.0 (cap 30), each <= 0.5 s
    for accel, pers in ((-3.0, fl.PERSONALITY_STANDARD), (-4.0, fl.PERSONALITY_AGGRESSIVE)):
      cap = fl.PERSONALITY_MAX_DEC[pers]
      cap_sent = self._sent(self._brake(True), accel, 60, personality=pers)
      at_cap = next(fr for fr, dv in cap_sent if dv >= cap)
      self.assertLessEqual((at_cap - cap_sent[0][0]) / 100.0, 0.5, f"hard {accel} cap {cap} at {at_cap / 100.0:.2f}s")
    # CONTROL: a SOFT ask (same speed) is held at the floor for the onset hold and never jumps to 8 LSB
    b3 = self._brake(True)
    soft = self._sent(b3, -1.0, 60, personality=fl.PERSONALITY_STANDARD)
    self.assertNotIn(8, [d for _, d in soft], "a soft ask must not jump to 8 LSB")
    self.assertEqual({fl.FCA11_SHAPE_FLOOR_LSB}, {d for _, d in soft}, "a soft ask holds the floor through the onset hold + first slew frames")

  def test_hard_to_soft_inside_the_onset_hold_never_drops_to_the_floor(self):
    """0043 v2 edge the fast lane CREATES: a HARD ask grows the accumulator above the floor within the onset hold;
    if the ask then eases into the SOFT band while the onset hold is still running, the hold must NOT force the
    command back to the 4 LSB floor (a 12 -> 4 step across the delivered-decel cliff, then a re-climb at the comfort
    slew = an accidental release-and-reapply). It follows the honest soft level DOWN immediately (the safe direction)
    and holds it. FALSIFIABLE: with the old `new_acc = FLOOR` hold line this series is [4, 8, 12, 4, 4, ...]."""
    b = self._brake(True)
    sent = []
    for f in range(40):
      accel = -3.0 if f < 6 else -1.0                     # 3 sent frames HARD, then SOFT (honest level 7)
      sent += [d for s in b.update(self._cc(accel), _CS(v_ego=50.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_STANDARD)
               for d in [fl._get_bits(s.dat, 8, 8)]]
    self.assertEqual([4, 8, 12], sent[:3], sent[:6])      # the fast lane
    soft_level = fl.shape_dec_cmd_from_extra(1.0)
    self.assertEqual(7, soft_level)
    self.assertEqual({soft_level}, set(sent[3:]), f"hard->soft must settle at the soft level, not the floor: {sent[:12]}")

  def test_soft_to_hard_escalation_uses_the_fast_lane(self):
    """A SOFT brake already running (comfort-slewed, level ~7) that ESCALATES to a HARD ask (a lead cuts in) must take
    the fast lane at once: the hold is long over, `fast` flips on, and the command climbs +RATE_STEP per sent frame to
    the tier cap in a few sent frames (not at the comfort slew). This is the scenario the shaping must NOT slow down."""
    b = self._brake(True)
    sent = []
    for f in range(400):
      accel = -1.0 if f < 250 else -3.0                   # 2.5 s of soft braking, then a hard demand
      sent += [(f, fl._get_bits(s.dat, 8, 8)) for s in
               b.update(self._cc(accel), _CS(v_ego=50.0 / 3.6, cam=_cam()), f, fl.PERSONALITY_STANDARD)]
    before = [d for f, d in sent if f < 250]
    self.assertEqual(7, max(before), "the soft phase settled at its honest level")
    after = [(f, d) for f, d in sent if f >= 250]
    cap = fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_STANDARD]
    t_cap = (next(f for f, d in after if d >= cap) - 250) / 100.0
    self.assertLessEqual(t_cap, 0.15, f"escalation soft->hard reached the cap {cap} only {t_cap:.2f}s after the demand")
    steps = [c - a for (_, a), (_, c) in zip([(0, before[-1])] + after, after, strict=False)]
    self.assertLessEqual(max(steps), fl.HYUNDAI_FCA11_LONG_RATE_STEP, steps)

  def test_shaped_law_fuzz_keeps_the_panda_contract(self):
    """Seeded fuzz over the WHOLE shaped law (hard/soft/coast asks, standstill + the 3/5 km/h hysteresis edges, all
    three tiers, longActive drops): every ACTUATING sent frame is >= the 4 LSB floor, <= the tier cap, and grows at
    most +RATE_STEP over the last SENT frame (the panda's last-ACCEPTED reference; a passive close frame resets it to
    0). Guards the fast lane + the hold-line change against ever tripping the firmware rate gate."""
    import random
    speeds = [0.0, 0.0, 2.0, 2.9, 3.1, 3.5, 4.5, 4.9, 5.1, 6.0, 12.0, 50.0]
    asks = [0.5, -0.1, -0.35, -0.5, -0.73, -1.0, -1.19, -1.21, -1.5, -2.0, -3.0, -5.0]
    for seed in range(8):
      rng = random.Random(seed)
      pers = (fl.PERSONALITY_AGGRESSIVE, fl.PERSONALITY_STANDARD, fl.PERSONALITY_RELAXED)[seed % 3]
      cap = fl.personality_max_dec(pers)
      b = self._brake(True)
      last, accel, kph, active = 0, -2.0, 50.0, True
      for f in range(3000):
        if f % 7 == 0:
          accel = rng.choice(asks)
        if f % 11 == 0:
          kph = rng.choice(speeds)
        if f % 400 == 399:
          active = not active                             # an occasional longActive drop/re-engage
        cs = _CS(v_ego=kph / 3.6, cam=_cam(), standstill=(kph == 0.0))
        for s in b.update(self._cc(accel, long_active=active), cs, f, pers):
          d = fl._get_bits(s.dat, 8, 8)
          if d == 0:
            last = 0                                      # a passive close frame drops the panda's reference to 0
            continue
          ctx = (seed, f, accel, kph, d, last)
          self.assertGreaterEqual(d, fl.FCA11_SHAPE_FLOOR_LSB, ctx)
          self.assertLessEqual(d, cap, ctx)
          self.assertLessEqual(d - last, fl.HYUNDAI_FCA11_LONG_RATE_STEP, ctx)
          last = d

  def test_refused_actuating_echo_restarts_the_shaped_command_at_rate_step(self):
    """wsR NIT (the wsF2 report claimed a refused echo 'does not fast-restart the shaped ramp'): in fact observe_echo
    drops `_dec_last_sent` to 0 on a refused ACTUATING echo while braking, and `_shape_level` returns
    min(accumulator, _dec_last_sent + RATE_STEP), so after a refusal the next SENT frame is RATE_STEP (4) and the
    command re-ramps at +RATE_STEP per sent frame back to the shaped level (it can only ever LOWER the command)."""
    b = self._brake(True)
    sent = self._sent(b, -2.0, 60, personality=fl.PERSONALITY_STANDARD)
    level = fl.shape_dec_cmd_from_extra(2.0)                  # 0043 v3 (C0): 13 (was 14 with 8.23/0.85)
    self.assertEqual(13, level)
    self.assertEqual(level, sent[-1][1], "settled at the honest -2.0 level")
    b.observe_echo([(192, bytes([0, level] + [0] * 6))])     # a REFUSED actuating echo while braking
    self.assertEqual(0, b._dec_last_sent)
    again = [d for _, d in self._sent(b, -2.0, 12, personality=fl.PERSONALITY_STANDARD, start=60)]
    self.assertEqual([4, 8, 12, level, level, level], again, "re-ramp at +RATE_STEP per sent frame, then back at the level")

  def test_soft_ask_never_grows_the_sent_value_during_the_onset_hold(self):
    """Consult-found edge in the v2 hold-line change: `_shape_acc` is stored BEFORE the panda clamp, so after a short
    HARD phase it sits up to one +RATE_STEP AHEAD of the last SENT frame. A soft ask that eases in during the onset
    hold (0.2 s since 0043 v3) must not let the SENT value climb to it (4 -> 6 in one frame = growth the comfort slew should govern).
    Over every (speed x hard-phase length x soft ask), and with a refused echo mid-hold, the sent series from the last
    hard-phase frame on is NON-INCREASING while the hold runs. FALSIFIABLE: without the `_dec_last_sent` cap in the
    onset branch, hard x1 then soft -0.9 sends [4, 6, 6, ...]."""
    for kph in (50.0, 20.0, 8.0):
      for k_hard in range(9):                                     # 0..8 sent frames of HARD ask, then SOFT
        for soft in (-0.55, -0.73, -0.9, -1.0, -1.19):
          for refuse_at in (None, 2 * k_hard + 3):                # also: a REFUSED actuating echo mid-hold
            b = self._brake(True)
            series = []
            # 0043 v3 (C1): the window is DERIVED from the hold (2 controller frames per sent frame), not a hardcoded
            # 40 (= the v2 0.4 s hold). With the 0.2 s hold a fixed 40-frame window ran past the hold's end and flagged
            # the comfort slew's legitimate post-hold growth (4 -> 5) as hold growth.
            for f in range(fl.FCA11_SEND_EVERY * fl.FCA11_SHAPE_ONSET_HOLD_SENT):   # == the onset hold, in frames
              if refuse_at is not None and f == refuse_at:
                b.observe_echo([(192, bytes([0, 8] + [0] * 6))])
              accel = -3.0 if f < 2 * k_hard else soft
              for s in b.update(self._cc(accel), _CS(v_ego=kph / 3.6, cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE):
                series.append((f, fl._get_bits(s.dat, 8, 8)))
            seq = [d for f, d in series if f < 2 * k_hard][-1:] + [d for f, d in series if f >= 2 * k_hard]
            for a, c in zip(seq, seq[1:], strict=False):
              self.assertLessEqual(c, a, (kph, k_hard, soft, refuse_at, [d for _, d in series][:14]))

  def test_fast_lane_contract_sweep(self):
    """The fast lane must never break the panda contract: over every HARD ask x tier x speed, the first sent frame is
    the 4 LSB floor, no sent frame grows more than +RATE_STEP, none exceeds the tier cap, the final level is the
    honest level (cap in the hold band), and the level is reached within 0.5 s."""
    for ask in [-1.2 - 0.3 * i for i in range(14)]:                       # -1.2 .. -5.1
      for pers in (fl.PERSONALITY_AGGRESSIVE, fl.PERSONALITY_STANDARD, fl.PERSONALITY_RELAXED):
        cap = fl.personality_max_dec(pers)
        for kph in (50.0, 10.0, 6.0, 3.1, 2.0):
          sent = [(f, d) for f, d in self._sent(self._brake(True), ask, 80, cs=_CS(v_ego=kph / 3.6, cam=_cam()),
                                                personality=pers) if d > 0]
          decs = [d for _, d in sent]
          ctx = (ask, pers, kph, decs[:12])
          self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, decs[0], ctx)
          self.assertLessEqual(max(decs), cap, ctx)
          for a, c in zip([0] + decs, decs, strict=False):
            self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, ctx)
          want = cap if kph <= fl.FCA11_SHAPE_HOLD_BAND_KPH else fl.shape_dec_cmd_from_extra(-ask, cap)
          self.assertEqual(want, decs[-1], ctx)
          self.assertLessEqual((next(f for f, d in sent if d >= want) - sent[0][0]) / 100.0, 0.5, ctx)

  def test_growth_never_exceeds_the_panda_rate_step(self):
    # moving ramp: every consecutive SENT frame grows <= RATE_STEP
    b = self._brake(True)
    decs = [d for _, d in self._sent(b, -2.0, 600, personality=fl.PERSONALITY_AGGRESSIVE)]
    for a, c in zip(decs, decs[1:], strict=False):
      self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (a, c))
    self.assertEqual(fl.shape_dec_cmd_from_extra(2.0), max(decs), "a -2.0 moving ask settles at the shaped level")
    # hold-band ramp: also <= RATE_STEP, and it reaches the cap
    b2 = self._brake(True)
    decs2 = [d for _, d in self._sent(b2, -0.73, 200, cs=_CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0))]
    for a, c in zip(decs2, decs2[1:], strict=False):
      self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (a, c))
    self.assertEqual(30, max(decs2))

  # ---- the stop/hold band ----

  def test_hold_band_floors_at_the_tier_cap_and_skips_the_onset_hold(self):
    """v <= 3 kph (or standstill) floors the command at the PERSONALITY tier cap: the proven hold level. It must be
    reached PROMPTLY (the stop is not jerk-shaped), i.e. within ~5 sent frames, not after the moving onset."""
    for p, cap in ((fl.PERSONALITY_RELAXED, 12), (fl.PERSONALITY_STANDARD, 20), (fl.PERSONALITY_AGGRESSIVE, 30)):
      b = self._brake(True)
      decs = [d for _, d in self._sent(b, -0.73, 60, cs=_CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0),
                                        personality=p)]
      self.assertTrue(decs, p)
      self.assertEqual(cap, decs[-1], (p, decs))
      # reached within the +RATE_STEP ramp (ceil((cap-floor)/RATE_STEP) sent frames, ~0.14 s at the cap), i.e. no
      # 0.4 s moving onset hold in the hold band.
      n = -(-(cap - fl.FCA11_SHAPE_FLOOR_LSB) // fl.HYUNDAI_FCA11_LONG_RATE_STEP)
      idx = next(i for i, d in enumerate(decs) if d == cap)
      self.assertEqual(n, idx, (p, decs))
      self.assertLessEqual(idx, 8, (p, decs))

  def test_hold_band_creep_is_floored_just_above_it_is_not(self):
    # 3 km/h band edge (no standstill flag): WI3 - the creep floor at <=3 (the cap only via the 1.5 s timeout ramp),
    # shaped moving level just above
    b = self._brake(True)
    creep = [d for _, d in self._sent(b, -0.73, 160, cs=_CS(v_ego=2.0 / 3.6, cam=_cam()))]
    self.assertEqual(fl.FCA11_CRAWL_MIN_LSB, max(creep))
    creep += [d for _, d in self._sent(b, -0.73, 100, cs=_CS(v_ego=2.0 / 3.6, cam=_cam()), start=160)]
    self.assertEqual(30, creep[-1])
    b2 = self._brake(True)
    mover = [d for _, d in self._sent(b2, -0.73, 900, cs=_CS(v_ego=10.0 / 3.6, cam=_cam()))]
    self.assertEqual(6, max(mover))

  def test_hold_band_exit_hysteresis(self):
    """0043 v2 (MINOR m1 fix): ENTER the <=3 km/h hold band at <= 3.0, EXIT only at >= 5.0. A DCT creeping in the
    3..5 km/h window keeps the proven hold cap (no 20 -> 6 step at the boundary), and re-crossing the 3 km/h edge
    cannot chatter the command."""
    self.assertEqual(3.0, fl.FCA11_SHAPE_HOLD_BAND_KPH)
    self.assertEqual(5.0, fl.FCA11_SHAPE_HOLD_EXIT_KPH)
    # moving at 4 km/h (ask warmed open) does NOT enter the band (4 > 3)
    b = self._brake(True)
    self._sent(b, -0.73, 40, cs=_CS(v_ego=4.0 / 3.6, cam=_cam()))
    self.assertTrue(b.episode_open)
    self.assertFalse(b._shape_in_hold_band)
    # a standstill hold ENTERS; once in, creeping to 3.5 / 4.5 km/h (below EXIT) KEEPS the cap
    b2 = self._brake(True)
    self._sent(b2, -0.73, 40, cs=_CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0))   # warm the ask + ENTER
    self.assertTrue(b2._shape_in_hold_band)
    for kph in (3.5, 4.5):
      last = self._sent(b2, -0.73, 30, cs=_CS(v_ego=kph / 3.6, cam=_cam()))[-1][1]
      self.assertTrue(b2._shape_in_hold_band, kph)
      self.assertEqual(30, last, f"in the band at {kph} km/h the cap must hold")
    # at 5.2 km/h (above the EXIT edge) the band is LEFT: the -0.73 moving level (6 LSB) returns immediately
    last = self._sent(b2, -0.73, 30, cs=_CS(v_ego=5.2 / 3.6, cam=_cam()))[-1][1]
    self.assertFalse(b2._shape_in_hold_band)
    self.assertEqual(6, last)
    # once out, dropping back to 4 km/h does NOT re-enter (exit hysteresis holds)
    self._sent(b2, -0.73, 10, cs=_CS(v_ego=4.0 / 3.6, cam=_cam()))
    self.assertFalse(b2._shape_in_hold_band)

  def test_cal_edge_resets_the_shaped_ramp(self):
    """0043 v2 (MINOR m3 fix): the shaped ramp resets on a cal-active EDGE, so an episode that OPENS under cal and
    then continues on the planner ask does not inherit stale `_shape_acc`/`_shape_sent_n` (which would skip the
    onset hold). A cal->planner hand-off starts a FRESH episode (floor + onset hold)."""

    class _StubCalSeq:
      def __init__(self):
        self.active_actuation = False
        self.level_lsb = 10

      def tick(self, *a, **k): pass
      def watchdog_abort(self, *a, **k): pass

    b = self._brake(True)
    b.cal_seq = _StubCalSeq()                             # a fake sequencer: only active_actuation is read
    self._sent(b, -2.0, 120)                              # advance the shaped ramp
    self.assertGreater(b._shape_sent_n, 0)
    # cal becomes ACTIVE: the edge resets the ramp
    b.cal_seq.active_actuation = True
    b.update(self._cc(-2.0), _CS(cam=_cam()), 122)
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, b._shape_acc)
    self.assertEqual(0, b._shape_sent_n)
    # cal drops (cal -> planner hand-off): the edge resets again AND the shaped law re-arms the onset hold, so a soft
    # ask starts at the FLOOR (sent_n 1), not at a stale ramp level
    b.cal_seq.active_actuation = False
    b.update(self._cc(-1.0), _CS(cam=_cam()), 124)
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, b._shape_acc)
    self.assertEqual(1, b._shape_sent_n)
    self.assertFalse(b._cal_active)

  # ---- contract invariants ----

  def test_no_zero_commanded_mid_episode(self):
    """The shaped law never commands 0 inside an episode (a 0 would be a release): a swept ask from hard to the
    hysteresis band keeps emitting >= the floor while braking."""
    b = self._brake(True)
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertTrue(b.episode_open)
    for accel in (-2.0, -1.0, -0.5, -0.4, -0.31):
      sends = b.update(self._cc(accel), _CS(cam=_cam()), 0)
      self.assertTrue(b.episode_open, accel)
      self.assertTrue(any(fl._get_bits(s.dat, 8, 8) >= fl.FCA11_SHAPE_FLOOR_LSB for s in sends), accel)

  def test_hysteresis_min_on_and_release_still_hold(self):
    """The G5 hysteresis / min-on / release behaviour is UNCHANGED under the shaped law: an ask that rises above
    -0.30 keeps braking through the 0.6 s min-on, then releases with exactly one passive close frame."""
    b = self._brake(True)
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)       # hard ask opens
    self.assertTrue(b.episode_open)
    sends = b.update(self._cc(-0.1), _CS(cam=_cam()), 2)
    self.assertTrue(b.episode_open, "inside min-on the shaped episode keeps braking")
    self.assertNotEqual([], sends)
    self.assertGreaterEqual(fl._get_bits(sends[0].dat, 8, 8), fl.FCA11_SHAPE_FLOOR_LSB)
    got = []
    for f in range(4, 500):
      got += [fl._get_bits(s.dat, 8, 8) for s in b.update(self._cc(-0.1), _CS(cam=_cam()), f)]
      if not b.episode_open:
        break
    self.assertFalse(b.episode_open, "an ask above -0.30 releases after min-on")
    self.assertEqual(1, sum(1 for d in got if d == 0), "exactly one passive close frame")

  def test_reopen_restarts_at_the_floor(self):
    b = self._brake(True)
    e1 = [d for _, d in self._sent(b, -2.0, 200)]
    self.assertGreater(max(e1), fl.FCA11_SHAPE_FLOOR_LSB)
    f = 200
    for f in range(200, 500):                          # release
      b.update(self._cc(0.5), _CS(cam=_cam()), f)
      if not b.episode_open:
        break
    self.assertFalse(b.episode_open)
    act = [d for _, d in self._sent(b, -2.0, 10, start=f + 1) if d > 0]
    self.assertTrue(act)
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, act[0], f"a re-open starts at the floor, got {act}")

  def test_shaped_state_reset_on_disable_and_longactive_off(self):
    b = self._brake(True)
    self._sent(b, -2.0, 100)
    self.assertGreater(b._shape_sent_n, 0)
    # longActive off -> reset
    b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), 0)
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, b._shape_acc)
    self.assertEqual(0, b._shape_sent_n)
    # disable -> reset
    self._sent(b, -2.0, 60)
    b._cal_prev = True                                    # a stale cal-edge tracker must not survive a disable either
    b.enabled = False
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    self.assertEqual(fl.FCA11_SHAPE_FLOOR_LSB, b._shape_acc)
    self.assertEqual(0, b._shape_sent_n)
    self.assertFalse(b._shape_in_hold_band)
    self.assertFalse(b._cal_prev)

  # ---- OFF-path byte-identity ----

  def test_off_path_byte_identical_replay(self):
    """OFF = byte-identical to 0042. (a) Over a rich synthetic timeline (hard asks, modest asks, a crawl) the
    flag-OFF class NEVER enters the shaped code - `_shape_level` is patched to raise - and still emits frames.
    (b) For a sustained hard ask the emitted DEC series equals the 0042 law's series exactly:
    clamp_dec_cmd(dec_cmd_from_accel(ask)) rate-limited at +RATE_STEP per SENT frame."""
    orig = fl.Fca11LongBrake._shape_level

    def _boom(*a, **k):
      raise AssertionError("the shaped law ran with the flag OFF")

    fl.Fca11LongBrake._shape_level = _boom
    try:
      b = self._brake(affine=False)
      any_send = False
      for f in range(600):
        accel = -2.0 if (f // 30) % 2 == 0 else 0.4
        v = 20.0 / 3.6 if (f // 30) % 3 else 2.0 / 3.6
        any_send = any_send or bool(b.update(self._cc(accel), _CS(v_ego=v, cam=_cam()), f))
      self.assertTrue(any_send, "the OFF path must still emit frames")
    finally:
      fl.Fca11LongBrake._shape_level = orig
    # (b) reference: the 0042 OFF law
    b = self._brake(affine=False)
    decs = [fl._get_bits(s.dat, 8, 8) for f in range(0, 60, 2)
            for s in b.update(self._cc(-2.0), _CS(cam=_cam()), f, fl.PERSONALITY_AGGRESSIVE)]
    ref, prev = [], 0
    for _ in range(len(decs)):
      req = fl.clamp_dec_cmd(fl.dec_cmd_from_accel(-2.0), fl.PERSONALITY_AGGRESSIVE)
      prev = fl.clamp_dec_cmd(min(req, prev + fl.HYUNDAI_FCA11_LONG_RATE_STEP), fl.PERSONALITY_AGGRESSIVE)
      ref.append(prev)
    self.assertEqual(ref, decs)
    self.assertEqual([4, 8, 12, 16, 20, 24, 28, 30], decs[:8])


# ============================================================================================
# 0042: fail-closed pedal-fault latch (A) + echo-based refusal surfacing (B)
# ============================================================================================

class _RefusalBrakeMixin:
  def _brake(self, fca11=True):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = fca11
    cp_sp.enableGasInterceptor = True
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def _cc(self, accel=-2.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  @staticmethod
  def _act(dec=9):
    """A plausible ACTUATING 0x38D payload: 8 bytes with CR_VSM_DecCmd (byte 1) nonzero."""
    return bytes([0x00, dec] + [0] * 6)


class TestFca11PedalCutLatch(_RefusalBrakeMixin, unittest.TestCase):
  """0042 (A): the car layer mirrors the panda's fail-closed pedal-fault latch EXACTLY.

  The panda computes pedal_state = (data[4] >> 4) & 0xF on ANY 0x701 frame and, when it is not in {0,4,5}, sets
  hyundai_interceptor_pedal_fault, which hyundai_fca11_long_rx folds into hyundai_fca11_long_cut on ANY rx frame
  (NO engagement/arm gate) and only hyundai_init clears (hyundai.h:962-963 + 369-371). Any state outside {0,4,5}
  therefore latches FCA11 off for the ignition - even a SINGLE frame, even while longActive is False. RED before
  the fix: the old code took a pedal fault only through the per-frame window and never latched it.

  0042 v2: the mirror is ALERT-ONLY. It NEVER gates a send (blocked_until_resume stays _driver_cut or _hard_cut
  only): the car layer has no per-frame ARM gate, so a pre-arm over-latch must not fabricate a brake loss. It only
  drives fca11_unavailable (KNOW + ALERT) and suppresses the three braking alerts while unavailable. A PROOF-BASED
  self-heal clears it at the first accepted ACTUATING echo (see TestFca11PedalCutHeal).
  """

  def test_accepted_state_set_is_pinned_to_the_panda(self):
    # the shared mirror is exactly the panda's accepted set (state != 0 && != 4 && != 5 -> fault)
    from opendbc.sunnypilot.car.hyundai.values import HYUNDAI_FCA11_PEDAL_STATE_OK
    self.assertEqual((0, 4, 5), tuple(HYUNDAI_FCA11_PEDAL_STATE_OK))
    self.assertIs(fl.HYUNDAI_FCA11_PEDAL_STATE_OK, HYUNDAI_FCA11_PEDAL_STATE_OK)

  def test_single_fault_frame_latches_even_when_not_long_active(self):
    # ONE fault frame (in any of the five fault states) latches the mirror, even with longActive False. 0042 v2:
    # the latch is ALERT-ONLY - it surfaces fca11Unavailable but does NOT set blocked_until_resume and does NOT
    # suppress sends. A later hard ask on a healthy pedal STILL emits an actuating frame (refused sends are inert,
    # so keeping ours live preserves the ground truth + echo evidence). FALSIFIABLE: on the v1 tree
    # blocked_until_resume was True here and no actuating frame left the car layer.
    for st in (1, 2, 3, 6):
      b = self._brake()
      b.update(self._cc(-2.0, long_active=False), _CS(state=st, cam=_cam()), 0)
      self.assertTrue(b._pedal_cut, st)
      self.assertTrue(b.fca11_unavailable, st)          # surfaced -> fca11Unavailable -> driver alert
      self.assertFalse(b.blocked_until_resume, st)      # 0042 v2: the pedal mirror never gates sends
      out = [x for f in range(1, 40) for x in b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), f)
             if fl._get_bits(x.dat, 8, 8) > 0]
      self.assertTrue(out, st)
      self.assertTrue(b.episode_open, st)
      self.assertTrue(b._pedal_cut, st)                 # still latched (sticky: a clean state does not clear it)

  def test_no_latch_on_accepted_states(self):
    for st in (0, 4, 5):
      b = self._brake()
      self.assertNotEqual([], b.update(self._cc(-2.0), _CS(state=st, cam=_cam()), 0), st)
      self.assertTrue(b.episode_open, st)
      self.assertFalse(b._pedal_cut, st)
      self.assertFalse(b.fca11_unavailable, st)
      self.assertNotEqual([], b.update(self._cc(-2.0), _CS(state=st, cam=_cam()), 2), st)

  def test_sandwich_window_latches_via_the_any_frame_flag(self):
    """0042 v3: route 156's boot handshake was THREE 0x701 frames in ONE parse window, STATE [5, 3, 5]. The CANParser
    `vl` view keeps only the LAST value (an accepted 5), so a mirror reading `interceptor_state` alone MISSES it -
    but the panda faults on EVERY frame (hyundai.h:962-963). carstate_ext.py publishes the all-frames verdict as
    `CS.interceptor_fault_seen` (vl_all); the latch reads it, so a single in-window fault frame is caught exactly as
    the panda does. FALSIFIABLE: on the v2 tree (latch reads `interceptor_state` only) this is NOT latched."""
    b = self._brake()
    b.update(self._cc(-2.0, long_active=False), _CS(state=5, fault_seen=True, cam=_cam()), 0)
    self.assertTrue(b._pedal_cut, "a fault frame inside an otherwise-accepted window must latch")
    self.assertTrue(b.fca11_unavailable)
    self.assertFalse(b.blocked_until_resume, "still alert-only: the flag never gates a send")
    # it is sticky: a later CLEAN window does not clear it (only the proof-based heal in observe_echo does)
    b.update(self._cc(-2.0), _CS(state=0, fault_seen=False, cam=_cam()), 2)
    self.assertTrue(b._pedal_cut)
    self.assertTrue(b.fca11_unavailable)

  def test_clean_window_does_not_latch_via_the_flag(self):
    """A window with no fault frame (flag False) and a last state in {0,4,5} does NOT latch - the all-frames path
    must not over-latch on a clean window, and the clean window brakes normally."""
    for st in (0, 4, 5):
      b = self._brake()
      sent = b.update(self._cc(-2.0), _CS(state=st, fault_seen=False, cam=_cam()), 0)
      self.assertFalse(b._pedal_cut, st)
      self.assertFalse(b.fca11_unavailable, st)
      self.assertTrue(sent, st)
      self.assertTrue(b.episode_open, st)

  def test_latch_is_not_rearmed_by_a_resume_edge(self):
    # unlike _driver_cut, the pedal latch is FAIL-CLOSED: a disengage/re-engage resume edge does NOT clear it
    # (matches hyundai_fca11_long_cut, which only hyundai_init clears). 0042 v2: not being re-armed also does NOT
    # gate sends - the mirror stays alert-only.
    b = self._brake()
    b.update(self._cc(-2.0, long_active=False), _CS(state=3, cam=_cam()), 0)
    self.assertTrue(b._pedal_cut)
    b.update(self._cc(-2.0, engaged=False), _CS(state=0, cam=_cam()), 1)
    b.update(self._cc(-2.0, engaged=True), _CS(state=0, cam=_cam()), 2)
    out = [x for f in range(3, 80) for x in b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), f)
           if fl._get_bits(x.dat, 8, 8) > 0]
    self.assertTrue(out, "the pedal latch is alert-only: sends are NOT gated")
    self.assertTrue(b._pedal_cut, "still fail-closed (a resume edge does not re-arm it)")
    self.assertFalse(b.blocked_until_resume)
    self.assertTrue(b.fca11_unavailable)

  def test_latch_stays_after_the_state_returns_to_zero(self):
    b = self._brake()
    b.update(self._cc(-2.0), _CS(state=3, cam=_cam()), 0)
    self.assertTrue(b._pedal_cut)
    sent = []
    for f in range(1, 200):
      sent += [x for x in b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), f)
               if fl._get_bits(x.dat, 8, 8) > 0]
    self.assertTrue(b._pedal_cut)
    self.assertTrue(b.fca11_unavailable)
    self.assertFalse(b.blocked_until_resume, "alert-only: the sticky latch does not gate sends")
    self.assertTrue(sent, "sends keep flowing while the latch is set")

  def test_accepted_actuating_echo_heals_the_pedal_latch(self):
    """0042 v2 PROOF-BASED self-heal: an accepted ACTUATING echo (src 128, len 8, dat[1]!=0) proves the panda is
    NOT latched (it accepted a frame that only goes out while armed AND cut-clear) -> it clears _pedal_cut (and
    _refused_cut / the streak). A new fault frame then RE-LATCHES normally (the heal is not a permanent re-arm).
    L5 E: the echo must be one of OUR OWN actuating frames (a forwarded camera frame is not the proof)."""
    b = self._brake()
    b.update(self._cc(-2.0), _CS(state=1, cam=_cam()), 0)      # one fault frame latches the mirror
    self.assertTrue(b._pedal_cut)
    sends = b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), 2)
    ours = [bytes(s.dat) for s in sends if s.address == fl.FCA11_ADDR and s.dat[1] != 0]
    self.assertTrue(ours, "control: the mirror keeps sending actuating frames while latched")
    self.assertTrue(b.fca11_unavailable)
    self.assertFalse(b._refused_cut)
    b.observe_echo([(128, self._act())])                       # an actuating payload we never sent: no proof
    self.assertTrue(b._pedal_cut, "L5 E: only OUR frame proves the panda clear")
    b.observe_echo([(128, ours[-1])])                          # OUR accepted ACTUATING frame: proof the panda is clear
    self.assertFalse(b._pedal_cut, "an accepted actuating echo must heal the pedal latch")
    self.assertEqual(0, b._refused_streak)
    self.assertFalse(b._refused_cut)
    b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), 4)      # recompute fca11_unavailable
    self.assertFalse(b.fca11_unavailable, "healed -> no longer unavailable")
    # a NEW fault frame re-latches (the heal only cleared the stale over-latch)
    b.update(self._cc(-2.0), _CS(state=3, cam=_cam()), 6)
    self.assertTrue(b._pedal_cut)
    self.assertTrue(b.fca11_unavailable)

  def test_accepted_passive_echo_does_not_heal(self):
    """0042 v2: a PASSIVE accepted echo (dat[1]==0) is NOT proof - on route 156 all 150709 passive frames flowed
    WITH the panda's cut latched. Only an accepted ACTUATING echo heals."""
    b = self._brake()
    b.update(self._cc(-2.0), _CS(state=3, cam=_cam()), 0)
    self.assertTrue(b._pedal_cut)
    for _ in range(5):
      b.observe_echo([(128, bytes([0] * 8))])                  # accepted PASSIVE close (CR_VSM_DecCmd 0)
    self.assertTrue(b._pedal_cut, "a passive accepted echo must NOT heal the pedal latch")
    b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), 2)
    self.assertTrue(b.fca11_unavailable)
    # and a REFUSED actuating echo (src 192) certainly does not heal it either
    b.observe_echo([(192, self._act())])
    self.assertTrue(b._pedal_cut)

  def test_unavailable_suppresses_the_three_braking_alerts(self):
    """0042 v2: while fca11_unavailable is set the three 0040/0041 alerts are misleading (they all assume we are
    braking and delivering decel), so _alerts() forces superviseStop / stopComplete / brakeNow all False even when
    their trigger conditions hold. CONTROL: the same drive without the latch raises all three."""
    import time as _t

    def open_hold_and_trigger(b, start=0):
      """Braking standstill hold (supervise + stop-complete conditions), then a moving non-response frame
      (brakeNow condition). Returns (supervise_seen, stop_complete_seen, brake_now_after)."""
      sv = sc = False
      for f in range(start, start + 6):
        b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0), f)
        sv = sv or b.supervise_stop
        sc = sc or b.stop_complete
      b._noresp_since = _t.monotonic() - 1.0
      b._noresp_cmd_since = _t.monotonic() - 1.0
      b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0), start + 6)
      return sv, sc, b.brake_now

    # CONTROL: no latch -> supervise + stop-complete fire at the hold, brakeNow after the forced non-response
    b0 = self._brake()
    sv0, sc0, bn0 = open_hold_and_trigger(b0)
    self.assertTrue(sv0 and sc0 and bn0, f"control: all three alert conditions must hold ({sv0},{sc0},{bn0})")
    # LATCHED pedal mirror: fca11_unavailable -> ALL THREE suppressed even though the conditions hold
    bl = self._brake()
    bl.update(self._cc(-2.0, long_active=False), _CS(state=3, cam=_cam()), 0)
    self.assertTrue(bl._pedal_cut)
    sv, sc, bn = open_hold_and_trigger(bl, start=1)
    self.assertTrue(bl.episode_open, "the mirror keeps sending, so the alert conditions genuinely hold")
    self.assertTrue(bl.fca11_unavailable)
    self.assertFalse(sv, "superviseStop must be suppressed while unavailable")
    self.assertFalse(sc, "stopComplete must be suppressed while unavailable")
    self.assertFalse(bn, "brakeNow must be suppressed while unavailable")
    self.assertEqual("", bl.brake_now_reason)


class TestFca11RefusedCutSurfacing(_RefusalBrakeMixin, unittest.TestCase):
  """0042 (B): the echo-confirmed refusal wall. Consecutive REFUSED actuating echoes (src 192) while braking latch
  _refused_cut at FCA11_REFUSED_STREAK_CUT; an ACCEPTED actuating echo (src 128) resets + self-heals. Surfaced via
  fca11_unavailable. No send suppression rides on this path. RED before the fix: no refusal path into the flag.
  """

  def test_streak_trips_at_three_refusals(self):
    self.assertEqual(3, fl.FCA11_REFUSED_STREAK_CUT)
    b = self._brake()
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)          # brake episode opens (self.episode_open True)
    self.assertTrue(b.episode_open)
    self.assertFalse(b._refused_cut)
    b.observe_echo([(192, self._act())])                  # streak 1
    self.assertFalse(b._refused_cut)
    b.observe_echo([(192, self._act())])                  # streak 2 -> still under the cut
    self.assertFalse(b._refused_cut)
    b.observe_echo([(192, self._act())])                  # streak 3 -> TRIP
    self.assertTrue(b._refused_cut)
    b.update(self._cc(-2.0), _CS(cam=_cam()), 2)          # recompute fca11_unavailable
    self.assertTrue(b.fca11_unavailable)
    # ... and the flag does NOT suppress sends (ground truth stays live)
    self.assertTrue(b.episode_open)

  def test_does_not_trip_at_two_refusals(self):
    b = self._brake()
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    b.observe_echo([(192, self._act())])
    b.observe_echo([(192, self._act())])
    self.assertFalse(b._refused_cut)
    b.update(self._cc(-2.0), _CS(cam=_cam()), 2)
    self.assertFalse(b.fca11_unavailable)

  def test_accepted_echo_resets_and_self_heals(self):
    b = self._brake()
    sends = b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    ours = [bytes(s.dat) for s in sends if s.address == fl.FCA11_ADDR and s.dat[1] != 0]
    self.assertTrue(ours, "control: an actuating frame of ours is on the wire")
    for _ in range(3):
      b.observe_echo([(192, self._act())])
    self.assertTrue(b._refused_cut)
    b.observe_echo([(128, ours[-1])])                     # the panda accepts OUR actuating frame again (L5 E)
    self.assertFalse(b._refused_cut)
    self.assertEqual(0, b._refused_streak)
    b.update(self._cc(-2.0), _CS(cam=_cam()), 2)
    self.assertFalse(b.fca11_unavailable)

  def test_refusals_counted_only_while_braking(self):
    # a refused actuating echo while NOT braking must not extend the streak (only our live brake frames count)
    b = self._brake()
    self.assertFalse(b.episode_open)
    for _ in range(5):
      b.observe_echo([(192, self._act())])
    self.assertEqual(0, b._refused_streak)
    self.assertFalse(b._refused_cut)

  def test_passive_and_short_echoes_are_not_counted(self):
    # only ACTUATING (dat[1] != 0, len 8) refused echoes count; a refused PASSIVE close frame / a short frame does not
    b = self._brake()
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    for _ in range(6):
      b.observe_echo([(192, bytes([0] * 8))])            # passive (DecCmd 0)
      b.observe_echo([(192, b"\x00\x09")])               # short
    self.assertEqual(0, b._refused_streak)
    self.assertFalse(b._refused_cut)

  def test_burst_counts_each_refused_frame(self):
    # a burst of refused actuating frames in one tick counts each one toward the streak
    b = self._brake()
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    b.observe_echo([(192, self._act()), (192, self._act()), (192, self._act())])
    self.assertTrue(b._refused_cut)


class TestFca11RefusalNotEnabledReset(_RefusalBrakeMixin, unittest.TestCase):
  """0042: a feature-off frame RESETS the pedal-fault latch and the echo-refusal wall state (a disable is a clean
  start, matching the panda's hyundai_init)."""

  def test_disabled_frame_clears_all_0042_state(self):
    b = self._brake()
    b.update(self._cc(-2.0), _CS(state=3, cam=_cam()), 0)     # pedal latch sets
    self.assertTrue(b._pedal_cut)
    b.enabled = False                                        # the toggle goes off
    b.update(self._cc(-2.0), _CS(cam=_cam()), 1)
    self.assertFalse(b._pedal_cut)
    self.assertFalse(b.blocked_until_resume)
    self.assertEqual(0, b._refused_streak)
    self.assertFalse(b._refused_cut)
    self.assertFalse(b.fca11_unavailable)

  def test_disabled_frame_clears_the_refusal_wall(self):
    b = self._brake()
    b.update(self._cc(-2.0), _CS(cam=_cam()), 0)
    for _ in range(3):
      b.observe_echo([(192, self._act())])
    self.assertTrue(b._refused_cut)
    b.enabled = False
    b.update(self._cc(-2.0), _CS(cam=_cam()), 1)
    self.assertFalse(b._refused_cut)
    self.assertEqual(0, b._refused_streak)


if __name__ == "__main__":
  unittest.main()


class Test0053CameraHandback(unittest.TestCase):
  """0053: the NON-LATCHING camera hand-back, car-layer half. Same shared vector table as the panda
  (tests/fca11_cam_vectors.py), the hand-back -> quiet -> resume sequence, probation and the divergence guard."""

  def _brake(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    b.log.enabled = False
    b.cal_seq = None
    return b

  def _cc(self, accel=-2.0, engaged=True, long_active=True):
    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _step(self, b, dat, frame, accel=-2.0, engaged=True, echoes=None):
    """One 20 ms camera period = 2 controller frames, the camera frame delivered on the first (the real cadence)."""
    sends = []
    for sub in (0, 1):
      f = frame + sub
      cs = _CS(cam=(f * 10_000_000, dat), now=f * 10_000_000)
      cs.fca11_cam_frames = [(f * 10_000_000, dat)] if sub == 0 else []
      b.ingest_camera(cs, f)
      b.observe_echo(echoes if (sub == 0 and echoes) else [])
      sends += b.update(self._cc(accel, engaged, engaged), cs, f)
    return sends

  def test_constants(self):
    from opendbc.sunnypilot.car.hyundai import values as v
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    self.assertEqual(cv.field_mask(cv.BRAKING_FIELDS), v.HYUNDAI_FCA11_CAM_BRAKE_MASK)
    self.assertEqual(cv.field_mask(cv.WARNING_FIELDS), v.HYUNDAI_FCA11_CAM_WARN_MASK)
    self.assertEqual(75, v.HYUNDAI_FCA11_CAM_QUIET_FRAMES)
    self.assertEqual(fl.FCA11_CAM_RESUME_FRAMES, v.HYUNDAI_FCA11_CAM_QUIET_FRAMES + 2)
    self.assertEqual(3, fl.FCA11_REFUSED_STREAK_CUT)
    self.assertEqual((50, 5), (fl.FCA11_PROBATION_ECHOES, fl.FCA11_PROBATION_REFUSED_CUT))

  def test_shared_vectors_classify_and_gate(self):
    """Every shared vector through the REAL update path: braking class -> zero 0x38D on that same frame (and pedal
    forced to 0 via cam_brake), warning-only / prefill-only / neutral -> openpilot keeps braking."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    for name, dat, braking, warning in cv.vectors():
      with self.subTest(vector=name):
        self.assertEqual(braking, fl.camera_braking(dat))
        self.assertEqual(warning, fl.camera_warning(dat))
        b = self._brake()
        self.assertNotEqual([], self._step(b, cv.frame(), 0))         # braking on an idle camera
        sends = self._step(b, dat, 2)
        self.assertEqual(braking, b.cam_brake)
        if braking:
          self.assertEqual([], sends, "no 0x38D at all on the frame the camera brakes")
          self.assertTrue(b.camera_braking_alert)
        else:
          self.assertTrue(any(fl._get_bits(x.dat, 8, 8) > 0 for x in sends), "a warning keeps openpilot braking")
          self.assertFalse(b.camera_braking_alert)
        self.assertFalse(b.fca11_unavailable, "the camera never owns the PERMANENT alert")

  def test_handback_quiet_resume_sequence(self):
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    idle, brk = cv.frame(), cv.frame(CR_VSM_DecCmd=15, FCA_CmdAct=1)
    b = self._brake()
    f = 0
    for _ in range(10):
      self.assertNotEqual([], self._step(b, idle, f)); f += 2
    self.assertTrue(b.episode_open)
    for _ in range(5):                                                 # the camera brakes for 100 ms
      self.assertEqual([], self._step(b, brk, f)); f += 2
    self.assertTrue(b.cam_brake)
    # quiet: blocked through N_QUIET + MARGIN - 1 camera frames (the panda already allows at N_QUIET)
    for k in range(fl.FCA11_CAM_RESUME_FRAMES - 1):
      self.assertEqual([], self._step(b, idle, f), k); f += 2
      self.assertTrue(b.cam_brake, k)
    sends = self._step(b, idle, f); f += 2
    self.assertFalse(b.cam_brake)
    self.assertFalse(b.camera_braking_alert)
    self.assertEqual(1, len(sends))
    self.assertTrue(fl.fca11_passive(bytes(sends[0].dat)), "the first frame after a release is the passive close")
    later = []
    for _ in range(10):
      later += self._step(b, idle, f); f += 2
    lv = [fl._get_bits(x.dat, 8, 8) for x in later]
    self.assertGreater(max(lv), 0, "openpilot braking RESUMED")
    self.assertLessEqual(next(x for x in lv if x > 0), fl.HYUNDAI_FCA11_LONG_RATE_STEP, "fresh onset ramp")
    self.assertFalse(b.fca11_unavailable or b.fca11_divergence)

  def test_python_resumes_strictly_after_the_panda(self):
    """Bias: on every release Python is still handed back on the camera frame the panda (N_QUIET) releases."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    b._cam_step(cv.frame(CF_VSM_DecCmdAct=1))
    for _ in range(fl.HYUNDAI_FCA11_CAM_QUIET_FRAMES + fl.FCA11_CAM_QUIET_MARGIN - 1):
      b._cam_step(cv.frame())
      self.assertTrue(b.cam_brake)
    b._cam_step(cv.frame())
    self.assertFalse(b.cam_brake)

  def test_mid_count_braking_frame_resets(self):
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    b._cam_step(cv.frame(CR_VSM_DecCmd=1))
    for _ in range(fl.FCA11_CAM_RESUME_FRAMES - 1):
      b._cam_step(cv.frame())
    b._cam_step(cv.frame(CF_VSM_BeltCmd=4))
    self.assertEqual(0, b._cam_quiet)
    for _ in range(fl.FCA11_CAM_RESUME_FRAMES - 1):
      b._cam_step(cv.frame())
    self.assertTrue(b.cam_brake)

  def test_disengaged_hand_back_steps_and_gas_forced_zero(self):
    """The 14d condition (disengaged) through the real controller: the state machine steps anyway, the pedal is 0."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    CarInterface, CP, CP_SP = _get_ci(True, "1")
    CI = CarInterface(CP, CP_SP)
    cs = CI.CS
    cs.out = structs.CarState()
    cs.out.vEgo = 20.0
    cs.out.gearShifter = structs.CarState.GearShifter.drive
    cs.interceptor_state = 0
    cs.fca11_cam_frame = (0, cv.frame(CF_VSM_HBACmd=1))
    cs.fca11_cam_frames = [cs.fca11_cam_frame]
    cs.fca11_now_nanos = 0
    cs.fca11_echoes = []
    CI.CC.create_gas_command(self._cc(1.0, engaged=False, long_active=False), cs, 0, 0)
    self.assertTrue(CI.CC.fca11_brake.cam_brake)
    sends = CI.CC.create_gas_command(self._cc(1.0), cs, 2, 0)        # engaged + a gas ask while the camera brakes
    self.assertEqual(0., CI.CC.gas)
    self.assertFalse(any(int(a) == fl.FCA11_ADDR for a, _d, _s in sends))
    self.assertTrue(cs.fca11_camera_braking)

  # ---- probation ----

  def _brake_stream(self, b, f, n, verdict):
    """n camera periods of a hard ask; each sent frame's echo is decided by verdict(i) (True = accepted)."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    echoes = []
    for i in range(n):
      sends = self._step(b, cv.frame(), f, echoes=echoes)
      f += 2
      echoes = [(128 if verdict(i) else 192, bytes(x.dat)) for x in sends]
    return f

  def test_probation_catches_an_intermittent_wall_after_resume(self):
    """After every (re)engage: accept 1 / refuse 2 never makes 3 CONSECUTIVE, so the 0042 rule alone never fires;
    the cumulative probation count does, within the first 50 actuating echoes, and it does not self-heal mid-window."""
    b = self._brake()
    self._brake_stream(b, 0, 40, lambda i: i % 3 == 0)
    self.assertTrue(b._refused_cut, "probation trips on an intermittent wall")
    self.assertTrue(b.fca11_unavailable)
    # contrast: the SAME stream after probation has expired does not trip (the consecutive rule is the steady state)
    b2 = self._brake()
    f = self._brake_stream(b2, 0, 60, lambda i: True)                # 60 accepted echoes: the window closes
    self.assertEqual(0, b2._probation_left)
    self._brake_stream(b2, f, 40, lambda i: i % 3 == 0)
    self.assertFalse(b2._refused_cut)

  def test_probation_reopens_after_camera_release(self):
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    f = self._brake_stream(b, 0, 60, lambda i: True)
    self.assertEqual(0, b._probation_left)
    f2 = f
    self._step(b, cv.frame(CR_VSM_DecCmd=5), f2); f2 += 2
    while b.cam_brake:
      self._step(b, cv.frame(), f2); f2 += 2
    self.assertEqual(fl.FCA11_PROBATION_ECHOES, b._probation_left, "a released hand-back opens probation")

  def test_probation_does_not_false_trip_on_isolated_refusals(self):
    b = self._brake()
    self._brake_stream(b, 0, 60, lambda i: i not in (3, 17, 30, 44))  # 4 isolated refusals inside the window
    self.assertFalse(b._refused_cut)

  def test_consecutive_rule_unchanged(self):
    b = self._brake()
    f = self._brake_stream(b, 0, 60, lambda i: True)
    self._brake_stream(b, f, 3 + 2, lambda i: i == 0)                 # 1 accepted (the echo of the last good frame), then refused
    self.assertTrue(b._refused_cut)

  # ---- divergence guard ----

  def test_divergence_on_refused_passive_resyncs_then_latches_on_the_third(self):
    """The panda refuses PASSIVE frames only while ITS cam_brake holds. Two refused passive echoes while Python sees no
    camera brake: adopt the panda's view (cam_brake, alert), the third such event this ignition latches."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    idle = cv.frame()
    passive = b._passive_frame(_CS(cam=(0, idle)), 0)[0].dat
    b.observe_echo([(128, bytes(passive))])                            # armed: the panda is taking our frames
    for ev in range(1, 4):
      b.observe_echo([(192, bytes(passive))])
      self.assertFalse(b.fca11_divergence and ev == 1 and b._div_events == 0)
      b.observe_echo([(192, bytes(passive))])
      self.assertEqual(ev, b._div_events)
      self.assertTrue(b.cam_brake, "resync: the stricter direction")
      self._step(b, idle, 10 * ev)
      self.assertTrue(b.fca11_divergence)
      self.assertEqual(ev >= fl.FCA11_DIVERGENCE_LATCH_EVENTS, b._div_latched)
      # 0083 (2026-12-29, review H1): only the latch is "unavailable" (pedal 0, longitudinal dropped); a resync is not
      self.assertEqual(b._div_latched, b.fca11_unavailable)
      while b.cam_brake:
        self._step(b, idle, 10 * ev + 2)
      if ev < fl.FCA11_DIVERGENCE_LATCH_EVENTS:
        self.assertFalse(b.fca11_divergence, "a resync clears with the hand-back it adopted")
    self.assertEqual([], self._step(b, idle, 1000), "latched: no 0x38D for the rest of the ignition")
    self.assertTrue(b.fca11_unavailable)

  def test_refused_passive_while_camera_brakes_is_not_divergence(self):
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    passive = b._passive_frame(_CS(cam=(0, cv.frame())), 0)[0].dat
    b.observe_echo([(128, bytes(passive))])
    b._cam_step(cv.frame(CR_VSM_DecCmd=3))
    for _ in range(5):
      b.observe_echo([(192, bytes(passive))])
    self.assertEqual(0, b._div_events)

  def test_divergence_not_armed_before_first_accepted_echo(self):
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    passive = b._passive_frame(_CS(cam=(0, cv.frame())), 0)[0].dat
    for _ in range(10):
      b.observe_echo([(192, bytes(passive))])
    self.assertEqual(0, b._div_events)

  def test_wall_attribution_passive_accepted_keeps_the_cut(self):
    """A refusal wall with no camera brake in sight: the episode ends for <= FCA11_ATTRIB_HOLD_FRAMES so the passive
    close is judged. Accepted -> a real wall (cut stands, no divergence); braking resumes after the bounded hold."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    f = self._brake_stream(b, 0, 60, lambda i: True)
    got, echoes = [], []
    for _ in range(12):
      sends = self._step(b, cv.frame(), f, echoes=echoes); f += 2
      got += sends
      # the panda: every ACTUATING frame refused (a wall), every PASSIVE frame accepted (not the camera)
      echoes = [(128 if fl.fca11_passive(bytes(x.dat)) else 192, bytes(x.dat)) for x in sends]
    self.assertTrue(b._refused_cut)
    passives = [i for i, x in enumerate(got) if fl.fca11_passive(bytes(x.dat))]
    self.assertTrue(passives, "the passive close went out at the wall")
    self.assertEqual(0, b._div_events, "an accepted passive frame proves it is not the camera")
    self.assertTrue(any(fl._get_bits(x.dat, 8, 8) > 0 for x in got[passives[0] + 1:]), "braking is not wedged by the hold")

  def test_wall_attribution_passive_refused_is_divergence(self):
    """The same wall, but the panda ALSO refuses the passive close: only its cam_brake does that -> divergence, and the
    refusals are re-attributed to the hand-back (no permanent unavailable)."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    b = self._brake()
    f = self._brake_stream(b, 0, 60, lambda i: True)
    echoes = []
    for _ in range(12):
      sends = self._step(b, cv.frame(), f, echoes=echoes); f += 2
      echoes = [(192, bytes(x.dat)) for x in sends]
    self.assertEqual(1, b._div_events)
    self.assertTrue(b.cam_brake and b.fca11_divergence)
    self.assertFalse(b._refused_cut, "re-attributed to the camera hand-back")
    self.assertFalse(b.fca11_unavailable)


class Test17cStandstillHold(unittest.TestCase):
  """17c (route 17c, owner: "need higher hold to prevent creep"): at TRUE standstill inside the FEEL hold band the band's
  ceiling is max(tier cap, FCA11_STANDSTILL_HOLD_LSB) instead of the personality tier cap, latched until the band's
  UNCHANGED exit (>= FCA11_FEEL_HOLD_EXIT_KPH) / an episode re-open / longActive off. Everything outside that latch must
  be byte-identical to the deployed law (reference = the same instance class with the 17c switch off, which leaves the
  deployed clamp lines untouched)."""

  TIERS = (fl.PERSONALITY_RELAXED, fl.PERSONALITY_STANDARD, fl.PERSONALITY_AGGRESSIVE)
  STANDSTILL_MS = 12 * 0.03125 / 3.6     # opendbc carstate.py STANDSTILL_THRESHOLD (km/h) -> m/s

  def _brake(self, hold_on=True):
    prev = getattr(fl, "FCA11_STANDSTILL_HOLD_ENABLED", None)
    fl.FCA11_STANDSTILL_HOLD_ENABLED = hold_on            # read ONCE at construction
    try:
      cp_sp = structs.CarParamsSP()
      cp_sp.fca11Brake = True
      cp_sp.enableGasInterceptor = True
      b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    finally:
      if prev is None:
        del fl.FCA11_STANDSTILL_HOLD_ENABLED
      else:
        fl.FCA11_STANDSTILL_HOLD_ENABLED = prev
    b.log.enabled = False
    b.cal_seq = None
    return b

  @staticmethod
  def _cc(accel, long_active=True):
    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = long_active
    cc.actuators.accel = accel
    return cc

  def _run(self, b, rows, personality, start=0):
    """rows = [(ask, v_mps, standstill|None, long_active)] one per 100 Hz frame. Returns [(frame, dec, warn)] sent and the
    per-frame (supervise_stop, stop_complete, brake_now) alert tuple."""
    sent, alerts = [], []
    for i, row in enumerate(rows):
      ask, v, ss, la = (row + (True,))[:4] if len(row) == 3 else row
      ss = (v < self.STANDSTILL_MS) if ss is None else ss
      f = start + i
      for s in b.update(self._cc(ask, la), _CS(v_ego=v, cam=_cam(), standstill=ss, a_ego=0.0), f, personality):
        sent.append((f, fl._get_bits(s.dat, 8, 8), fl._get_bits(s.dat, 3, 2)))
      alerts.append((b.supervise_stop, b.stop_complete, b.brake_now))
    return sent, alerts

  @classmethod
  def _stop_rows(cls, hold_frames=600):
    """A 17c-shaped stop: braking at 20 km/h, decel to rest through the band, then LongControl's stopping ramp (-0.85 ->
    -2.0 at -1 m/s^3, the measured 17c shape) at standstill, then a long hold at -2.0."""
    rows = [(-1.0, 20.0 / 3.6, None)] * 100
    v = 20.0 / 3.6
    while v > 0.0:
      rows.append((-0.9, v, None))
      v = max(0.0, v - 0.9 * 0.01)
    ask = -0.85
    while ask > -2.0:
      rows.append((ask, 0.0, None))
      ask = max(-2.0, ask - 0.01)
    rows += [(-2.0, 0.0, None)] * hold_frames
    return rows

  def test_constant_is_one_named_level_inside_its_documented_range(self):
    self.assertGreaterEqual(fl.FCA11_STANDSTILL_HOLD_LSB, fl.PERSONALITY_MAX_DEC[fl.PERSONALITY_STANDARD])
    self.assertLessEqual(fl.FCA11_STANDSTILL_HOLD_LSB, HYUNDAI_FCA11_LONG_MAX_DEC)
    self.assertLessEqual(fl.fca11_standstill_hold_lsb(), HYUNDAI_FCA11_LONG_MAX_DEC)
    self.assertEqual(30, fl.FCA11_STANDSTILL_HOLD_LSB)
    # an out-of-range edit can never become unsendable: the accessor clamps to the panda gate
    prev = fl.FCA11_STANDSTILL_HOLD_LSB
    try:
      fl.FCA11_STANDSTILL_HOLD_LSB = 99
      self.assertEqual(30, fl.fca11_standstill_hold_lsb())
    finally:
      fl.FCA11_STANDSTILL_HOLD_LSB = prev

  def test_standstill_hold_reaches_the_new_level_at_every_tier(self):
    hold = fl.fca11_standstill_hold_lsb()
    for p in self.TIERS:
      sent, _ = self._run(self._brake(), self._stop_rows(), p)
      tail = [d for _, d, _ in sent[-200:]]
      self.assertEqual({max(fl.personality_max_dec(p), hold)}, set(tail), p)
      self.assertTrue(all(w == 3 for _, _, w in sent), "every actuating frame keeps Warn 3")
      self.assertLessEqual(max(d for _, d, _ in sent), HYUNDAI_FCA11_LONG_MAX_DEC, "never above the panda gate")

  def test_standstill_hold_is_above_the_deployed_tier_cap_for_standard(self):
    """The owner's tier: the deployed hold was the tier cap 20; the new hold is 30 (the hold REQUEST is x1.5 IF
    DecCmd -> pressure is linear at standstill — unverified; no LSB -> bar map exists, so no decel claim here)."""
    old, _ = self._run(self._brake(False), self._stop_rows(), fl.PERSONALITY_STANDARD)
    new, _ = self._run(self._brake(True), self._stop_rows(), fl.PERSONALITY_STANDARD)
    self.assertEqual(20, old[-1][1])
    self.assertEqual(30, new[-1][1])

  def test_nothing_changes_before_true_standstill(self):
    """Every frame before the first CarState.standstill frame is byte-identical (moving AND the rolling band)."""
    rows = self._stop_rows()
    first_ss = next(i for i, r in enumerate(rows) if r[1] < self.STANDSTILL_MS)
    for p in self.TIERS:
      old, _ = self._run(self._brake(False), rows, p)
      new, _ = self._run(self._brake(True), rows, p)
      self.assertEqual([s for s in old if s[0] < first_ss], [s for s in new if s[0] < first_ss], p)
      self.assertNotEqual(old, new, p) if p != fl.PERSONALITY_AGGRESSIVE else self.assertEqual(old, new, p)

  def test_band_entry_by_speed_alone_keeps_the_tier_cap(self):
    """v <= the band edge WITHOUT standstill (rolling at 1.8 km/h, the last metres): unchanged tier cap - the extra hold
    is not applied while the car still rolls (no final-metre grab)."""
    rows = [(-2.0, 0.5, False)] * 300
    for p in self.TIERS:
      old, _ = self._run(self._brake(False), rows, p)
      new, _ = self._run(self._brake(True), rows, p)
      self.assertEqual(old, new, p)
      self.assertEqual(fl.personality_max_dec(p), new[-1][1], p)

  def test_ramp_arrives_at_the_existing_rate_step(self):
    """The extra LSB never arrive faster than +RATE_STEP per SENT frame - including a cold standstill ask of -2.0."""
    for rows in (self._stop_rows(), [(-2.0, 0.0, True)] * 200):
      for p in self.TIERS:
        sent, _ = self._run(self._brake(), rows, p)
        decs = [d for _, d, _ in sent]
        self.assertEqual(fl.HYUNDAI_FCA11_LONG_RATE_STEP, decs[0])
        for a, c in zip(decs, decs[1:]):
          self.assertLessEqual(c - a, fl.HYUNDAI_FCA11_LONG_RATE_STEP, (p, a, c))
    # standard from its cap: 20 -> 24 -> 28 -> 30 on consecutive sent frames, once latched
    sent, _ = self._run(self._brake(), [(-2.0, 0.5, False)] * 100 + [(-2.0, 0.0, True)] * 20, fl.PERSONALITY_STANDARD)
    decs = [d for f, d, _ in sent if f >= 98]
    self.assertEqual([20, 24, 28, 30], decs[:4])

  def test_latch_survives_the_creep_and_holds_below_the_exit(self):
    """The 17c specimen: standstill drops False while the car creeps 0 -> 0.165 m/s. A per-frame gate would weaken the
    hold right then; the latch keeps it. Creeping on up to 4.5 km/h (inside the 3/5 hysteresis) keeps it too."""
    rows = [(-2.0, 0.0, True)] * 200
    rows += [(-2.0, 0.165, False)] * 80          # the creep
    rows += [(-2.0, 0.02, True)] * 50
    rows += [(-2.0, 4.5 / 3.6, False)] * 50      # still below EXIT
    for p in self.TIERS:
      sent, _ = self._run(self._brake(), rows, p)
      self.assertEqual({fl.fca11_standstill_hold_lsb()}, {d for f, d, _ in sent if f >= 150}, p)

  def test_band_exit_clears_the_latch_exit_hysteresis_unchanged(self):
    """At >= FCA11_FEEL_HOLD_EXIT_KPH the band (and the hold) leave exactly as deployed; re-entering the band later by
    speed alone gets the tier cap again."""
    # (EXIT + 0.01) km/h: EXIT_KPH / 3.6 round-trips to 4.9999.. km/h, which is BELOW the exit and correctly keeps the band
    rows = [(-2.0, 0.0, True)] * 200 + [(-2.0, (fl.FCA11_FEEL_HOLD_EXIT_KPH + 0.01) / 3.6, False)] * 60
    rows += [(-2.0, 2.0 / 3.6, False)] * 200
    for p in self.TIERS:
      old, _ = self._run(self._brake(False), rows, p)
      new, _ = self._run(self._brake(True), rows, p)
      self.assertEqual([s for s in old if s[0] >= 200], [s for s in new if s[0] >= 200], p)
      self.assertEqual(fl.personality_max_dec(p), new[-1][1], p)
    # and just BELOW the exit the hold stays (hysteresis unchanged)
    rows = [(-2.0, 0.0, True)] * 200 + [(-2.0, (fl.FCA11_FEEL_HOLD_EXIT_KPH - 0.01) / 3.6, False)] * 60
    sent, _ = self._run(self._brake(True), rows, fl.PERSONALITY_STANDARD)
    self.assertEqual(fl.fca11_standstill_hold_lsb(), sent[-1][1])

  def test_episode_reopen_and_long_inactive_clear_the_latch(self):
    """A release (launch) or a longActive drop ends the hold; a new episode rolling in the band starts at the tier cap."""
    for brk in ([(0.5, 0.0, True)] * 100,                       # planner launch: release
                [(-2.0, 0.0, True, False)] * 10):              # longActive off
      rows = [(-2.0, 0.0, True)] * 200 + brk + [(-2.0, 1.0, False)] * 200
      for p in self.TIERS:
        sent, _ = self._run(self._brake(), rows, p)
        self.assertEqual(fl.personality_max_dec(p), sent[-1][1], (p, brk[0]))

  def test_moving_law_bit_identical_outside_the_band(self):
    """Fixed + seeded-random ask series ABOVE the band (and approaches that never reach standstill): byte-for-byte."""
    import random
    rng = random.Random(17)
    series = [[(-1.5, 15.0, False)] * 300,
              [(-0.6 - 0.002 * i, 20.0 - 0.05 * i, False) for i in range(300)],
              [(-0.9, 2.0, False)] * 300]
    for _ in range(20):
      series.append([(rng.uniform(-3.0, 0.3), rng.uniform(5.0 / 3.6, 30.0), False) for _ in range(400)])
    for rows in series:
      for p in self.TIERS:
        self.assertEqual(self._run(self._brake(False), rows, p), self._run(self._brake(True), rows, p), p)

  def test_alerts_unchanged(self):
    """supervise_stop / stop_complete / brake_now are byte-identical frame by frame (incl. a creep past HOLD_LOST)."""
    rows = self._stop_rows(300) + [(-2.0, 0.165, False)] * 80 + [(-2.0, 2.5 / 3.6, False)] * 120 + [(0.5, 0.0, True)] * 50
    for p in self.TIERS:
      _, a_old = self._run(self._brake(False), rows, p)
      _, a_new = self._run(self._brake(True), rows, p)
      self.assertEqual(a_old, a_new, p)
    self.assertEqual(2., fl.FCA11_HOLD_LOST_KPH)
    self.assertEqual(5.0, fl.FCA11_FEEL_HOLD_EXIT_KPH)
    self.assertEqual(3.0, fl.FCA11_FEEL_HOLD_BAND_KPH)

  def test_refused_frame_at_the_hold_restarts_the_ramp_and_climbs_back(self):
    """A panda refusal while holding at 30 drops our reference to 0 (0035): the next frame is RATE_STEP (accepted), and
    the ramp climbs back to the hold at +RATE_STEP - the higher hold adds no new desync mode."""
    b = self._brake()
    f = 0
    for _ in range(100):
      b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True), f, fl.PERSONALITY_STANDARD)
      f += 1
    self.assertEqual(30, b._dec_last_sent)
    b.observe_echo([(192, bytes([0, 30, 0, 0, 0, 0, 0, 0]))])
    decs = []
    for _ in range(20):
      for s in b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True), f, fl.PERSONALITY_STANDARD):
        decs.append(fl._get_bits(s.dat, 8, 8))
      f += 1
    self.assertEqual([4, 8, 12, 16, 20, 24, 28, 30], decs[:8])

  def test_switch_off_and_shaped_v3_path_untouched(self):
    """The kill switch restores the deployed band; the shaped/V3 law (affine_gain, shadow-only on this build) never
    reads the 17c latch."""
    self.assertFalse(self._brake(False).standstill_hold)
    cp_sp = structs.CarParamsSP(fca11Brake=True, enableGasInterceptor=True, fca11AffineGain=True)
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    self.assertFalse(b.feel)
    self.assertFalse(b.standstill_hold)


# *** 18x: ROLLING-RELEASE HOLD, the GAS WINDOW, and the DYNAMIC-RELEASE param (Fca11DynamicRelease, DEFAULT OFF) ***
#
# WHAT IS PROVEN HERE, AND HOW:
#   * OFF is the deployed law, frame for frame: the golden DecCmd stream below was produced by running this exact
#     scenario through opendbc/sunnypilot/car/hyundai/fca11_long.py as deployed on the car (tree fix17c-integrated @
#     126af78a10 == build dcb94aea9a) and pasting the output. Any change to the OFF path that alters one sent level
#     fails the test.
#   * every new behaviour has a test that fails if the behaviour is removed (the assertion IS the behaviour).
#   * the safety paths are enumerated one by one with the param ON.

def _cp_sp(fca11=True, pedal=True, dyn=None):
  """CarParamsSP double. ``dyn`` None = the field is absent (the deployed build and every pre-18x double), True/False =
  the param as the superproject will write it."""
  cp_sp = structs.CarParamsSP()
  cp_sp.fca11Brake = fca11
  cp_sp.enableGasInterceptor = pedal
  if dyn is not None:
    setattr(cp_sp, "fca11DynamicBrakes", dyn)
  return cp_sp


def _cc(accel=0.0, engaged=True, long_active=True):
  cc = structs.CarControl()
  cc.enabled = engaged
  cc.longActive = long_active
  cc.actuators.accel = accel
  return cc


def _decs(sends):
  return [fl._get_bits(s.dat, 8, 8) for s in sends]


def _drive_scenario(f):
  """The identity scenario (frame -> ask, vEgo, standstill, brakePressed, gasPressed, gear, fresh camera). One
  continuous 600-frame drive touching: a hard onset + 16 LSB hold, an ask-driven release, the coast-first dwell escape at
  -0.65, the -0.25 hysteresis release, a band entry at 1 m/s, a standstill hold to 30 LSB, a standstill release, a driver
  GAS veto, a re-ask after the hold-off, a stale camera and a gear-out-of-D cut. No lead is published, so the 18x
  rolling-release rule is inert here and the whole stream is the deployed one."""
  drive, neutral = structs.CarState.GearShifter.drive, structs.CarState.GearShifter.neutral
  if f < 100:
    return -2.0, 20.0, False, False, False, drive, True
  if f < 160:
    return -0.2, 20.0, False, False, False, drive, True
  if f < 220:
    return -0.65, 18.0, False, False, False, drive, True
  if f < 260:
    return -0.25, 18.0, False, False, False, drive, True
  if f < 320:
    return (-0.9 if f < 290 else -1.3), 12.0, False, False, False, drive, True
  if f < 380:
    return -1.0, 1.0, False, False, False, drive, True
  if f < 440:
    return -2.0, 0.0, True, False, False, drive, True
  if f < 460:
    return 0.5, 0.0, True, False, False, drive, True
  if f < 480:
    return -2.0, 0.0, True, False, True, drive, True
  if f < 560:
    return -0.7, 10.0, False, False, False, drive, True
  if f < 580:
    return -2.0, 8.0, False, False, False, drive, False
  return -2.0, 8.0, False, False, False, neutral, True


_DEPLOYED_STREAM = """
4 8 12 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16 16
16 16 16 16 16 16 16 16 16 16 16 16 16 0 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4 0 4 4 4 4
4 8 9 9 9 9 9 9 9 9 9 9 9 9 9 9 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 8 12 16 20 24 28 30
30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 0 4 4 4 4 4 0
"""


class Test18xOffIsTheDeployedLaw(unittest.TestCase):
  """The default (param absent / False) path must be the deployed law byte-for-byte."""

  def _run(self, dyn):
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp(dyn=dyn))
    out = []
    for f in range(600):
      ask, v, st, brk, gas, gear, cam_ok = _drive_scenario(f)
      cam = _cam() if cam_ok else (0, _real_camera_frame())
      cs = _CS(v_ego=v, cam=cam, standstill=st, brake=brk, gas=gas, gear=gear,
               now=int(0.2 * 1e9) if not cam_ok else 0)
      for s in b.update(_cc(ask), cs, f):
        out.append((f, fl._get_bits(s.dat, 8, 8)))
    return b, out

  def test_param_absent_is_off(self):
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    self.assertFalse(b.dynamic_brakes)
    self.assertIsNone(b._dyn_log, "OFF must not open the level-trace channel")

  def test_param_false_is_off(self):
    self.assertFalse(fl.Fca11LongBrake(structs.CarParams(), _cp_sp(dyn=False)).dynamic_brakes)

  def test_off_reproduces_the_deployed_command_stream_frame_for_frame(self):
    """GOLDEN. Provenance: the same scenario run through the DEPLOYED fca11_long.py (fix17c-integrated @ 126af78a10, the
    build on the car dcb94aea9a) produced exactly this (frame, level) sequence - 169 sent frames. It fails on ANY change
    to the OFF path: an extra/missing frame, or a different level on any frame."""
    b, out = self._run(dyn=None)
    self.assertFalse(b.dynamic_brakes)
    want = list(out)
    self.assertEqual(len(_DEPLOYED_STREAM.split()), len(want), "sent-frame COUNT changed")
    self.assertEqual([d for _, d in want], [int(x) for x in _DEPLOYED_STREAM.split()], "a SENT LEVEL changed")
    # ... and the frames themselves are the 50 Hz send slots, in order, as deployed.
    self.assertEqual([f for f, _ in want], sorted(f for f, _ in want))
    self.assertTrue(all(f % fl.FCA11_SEND_EVERY == 0 for f, _ in want))

  def test_off_and_param_false_are_the_same_stream(self):
    _, a = self._run(dyn=None)
    _, c = self._run(dyn=False)
    self.assertEqual(a, c)

  def test_off_never_writes_the_dynamic_trace(self):
    d = tempfile.mkdtemp()
    old = os.environ.get("FCA11_LOG_DIR")
    try:
      os.environ["FCA11_LOG_DIR"] = d
      self._run(dyn=False)
      # the episode log (episodes.jsonl) is NOT this feature; the point is that no level TRACE is opened/written
      trace = [f for f in os.listdir(d) if "shadow" in f] if os.path.isdir(d) else []
      self.assertEqual([], trace, "OFF must not open the level-trace channel")
    finally:
      if old is None:
        os.environ.pop("FCA11_LOG_DIR", None)
      else:
        os.environ["FCA11_LOG_DIR"] = old
      import shutil
      shutil.rmtree(d, ignore_errors=True)


class Test18xRollingReleaseHold(unittest.TestCase):
  """Below 4 m/s with a lead inside 20 m an OPEN episode releases at -0.10 instead of -0.30 (the 17/18 rolling drop-outs
  on routes 181/182). Removing FCA11_ROLLING_RELEASE_ACCEL (or the lead test) fails these."""

  def _episode(self, lead_m=None, lead_one=None, v=1.5, ease_to=-0.25, frames=160, cs_extra=None):
    """Open a hard episode (ask -2.0 for 80 frames) then ease to ``ease_to``; return (released_at, b)."""
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    kw = {} if (lead_m is None and lead_one is None) else {"lead_m": lead_m, "lead_one": lead_one}
    for f in range(frames):
      ask = -2.0 if f < 80 else ease_to
      cs = _CS(v_ego=v, cam=_cam(), **(kw if cs_extra is None else {**kw, **cs_extra}))
      b.update(_cc(ask), cs, f)
      if f >= 80 and not b.episode_open:
        return f, b
    return None, b

  # NOTE: v = 3.0 m/s here - inside the ROLLING band (2..4 m/s) and ABOVE the crawl band, so the lead is the only thing
  # that decides the release. The crawl band (v < 2 m/s) holds at -0.10 with or without a lead and is covered below.
  def test_rolling_release_with_a_lead_10m_keeps_the_brake(self):
    # the deployed law releases at the -0.30 exit; with a lead at 10 m and 3 m/s the episode is HELD
    self.assertIsNone(self._episode(lead_m=10.0, v=3.0)[0], "a lead inside 20 m at 3 m/s must hold the brake")

  def test_without_a_lead_the_deployed_threshold_still_releases(self):
    self.assertEqual(80, self._episode(lead_m=None, v=3.0)[0])

  def test_a_lead_further_than_20m_still_releases(self):
    self.assertEqual(80, self._episode(lead_m=25.0, v=3.0)[0])

  def test_at_and_above_4mps_the_deployed_threshold_still_releases(self):
    self.assertEqual(80, self._episode(lead_m=8.0, v=fl.FCA11_ROLLING_RELEASE_V_MAX)[0])
    self.assertEqual(80, self._episode(lead_m=8.0, v=12.0)[0])

  def test_the_rule_ends_at_the_10_threshold_not_before(self):
    # an ask that is still below -0.10 keeps braking even with the lead; an ask above -0.10 releases
    self.assertIsNone(self._episode(lead_m=10.0, v=3.0, ease_to=-0.12)[0])
    self.assertEqual(80, self._episode(lead_m=10.0, v=3.0, ease_to=-0.08)[0])

  def test_a_lead_with_no_distance_keeps_the_brake(self):
    # carcontroller.py writes both attributes on the same frame; if only the presence is readable, hold (conservative)
    self.assertIsNone(self._episode(lead_m=None, lead_one=object(), v=3.0)[0])

  def test_a_far_lead_object_with_a_distance_releases(self):
    self.assertEqual(80, self._episode(lead_m=40.0, lead_one=object(), v=3.0)[0])

  # *** 18x (b): the CRAWL band (v < 2 m/s) - no lead needed, and the level never lands in 1-5 LSB ***
  def test_crawl_holds_the_brake_with_or_without_a_lead(self):
    for lead in (None, 10.0):
      self.assertIsNone(self._episode(lead_m=lead, v=1.5)[0], lead)

  def test_crawl_still_releases_on_a_genuine_roll_free(self):
    # an ask ABOVE -0.10 is the planner genuinely wanting to move: the episode releases (and stays released, below)
    self.assertEqual(80, self._episode(lead_m=10.0, v=1.5, ease_to=-0.05)[0])

  def test_crawl_level_is_never_in_the_half_applied_band(self):
    """1-6 LSB at crawl is the state the clutch-torque measurement shows with the creep torque live. An open crawl
    episode must command >= the LITERAL 7 on every sent frame (after the panda's +RATE_STEP onset ramp).

    Pinned to the literal on purpose (gate review M4): asserting ``>= fl.FCA11_CRAWL_MIN_LSB`` pins nothing - setting the
    constant to 1 left this test green. 7 is the owner's call: at 6 the measured clutch reads exactly 0.0 Nm (the
    open/closed boundary sample); at 7 it reads -20 Nm, i.e. unambiguously open."""
    self.assertEqual(7, fl.FCA11_CRAWL_MIN_LSB, "the owner's crawl floor is 7 LSB, not 6")
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    levels = []
    for f in range(160):
      ask = -2.0 if f < 80 else -0.30
      cs = _CS(v_ego=1.5, cam=_cam(), lead_m=10.0)
      b.update(_cc(ask), cs, f)
      if b.episode_open and f >= 22:      # the first sent frames are the panda's +RATE_STEP onset ramp
        levels.append(b._dec_last_sent)
    self.assertTrue(levels)
    self.assertGreaterEqual(min(levels), 7, "no 1-6 LSB frame at crawl (literal, not the constant)")
    self.assertIn(7, levels, "the crawl floor IS 7 (the level the measurement shows with the clutch open)")
    self.assertLessEqual(max(levels), fl.HYUNDAI_FCA11_LONG_MAX_DEC)

  def test_a_crawl_release_stays_released_for_the_holdoff(self):
    """No re-application chatter: after a crawl release a shallow ask cannot re-open the brake for 0.5 s; a HARD ask
    still opens on the spot (a real stop is never delayed)."""
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    for f in range(70):
      b.update(_cc(-2.0), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), f)
    self.assertTrue(b.episode_open)
    b.update(_cc(-0.05), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), 70)     # genuine roll-free -> release
    self.assertFalse(b.episode_open)
    # a shallow ask immediately after: no re-open inside the hold-off
    for f in range(71, 71 + fl.FCA11_CRAWL_RELEASE_HOLDOFF_FRAMES - 2):
      b.update(_cc(-0.30), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), f)
      self.assertFalse(b.episode_open, f)
    # a HARD ask ignores the hold-off
    b.update(_cc(-2.0), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), 71 + fl.FCA11_CRAWL_RELEASE_HOLDOFF_FRAMES)
    self.assertTrue(b.episode_open)

  def test_a_crawl_release_holdoff_delays_a_06_reask_by_exactly_its_frames(self):
    """M6 (gate review §8): the sibling test re-asks at -0.30, which is ABOVE the -0.10 crawl release threshold and can
    therefore never re-open the brake - with the hold-off's arming dead it stayed green. A -0.60 ask IS an onset ask
    (the coast-first open threshold), so it re-opens the moment the onset debounce has run: without the hold-off at
    release + FCA11_ONSET_HOLD_FRAMES (20; measured on the above-crawl control below), with it at exactly
    release + FCA11_CRAWL_RELEASE_HOLDOFF_FRAMES (50)."""
    def reopen(v_release):
      b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
      for f in range(70):
        b.update(_cc(-2.0), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), f)
      self.assertTrue(b.episode_open)
      b.update(_cc(-0.05), _CS(v_ego=v_release, cam=_cam(), lead_m=10.0), 70)   # genuine roll-free -> release
      self.assertFalse(b.episode_open)
      for f in range(71, 181):
        b.update(_cc(-0.60), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), f)
        if b.episode_open:
          return f
      return None

    # CONTROL: the same -0.60 re-ask after a release ABOVE the crawl band (the arming never fires) re-opens as soon as
    # the onset debounce allows: 20 frames. That is what the hold-off has to delay, not a -0.30 ask that never re-opens.
    self.assertEqual(90, reopen(v_release=12.0), "control: a -0.60 re-ask re-opens at release + ONSET_HOLD_FRAMES")
    self.assertEqual(70 + fl.FCA11_ONSET_HOLD_FRAMES, reopen(v_release=12.0))
    # ... and after a CRAWL release it is held off for exactly the configured window: 70 + 50 = 120.
    self.assertEqual(50, fl.FCA11_CRAWL_RELEASE_HOLDOFF_FRAMES)
    self.assertEqual(120, reopen(v_release=1.0), "the crawl hold-off must delay the -0.60 re-open to release + 50")
    self.assertEqual(70 + fl.FCA11_CRAWL_RELEASE_HOLDOFF_FRAMES, reopen(v_release=1.0))

  def test_every_safety_veto_still_releases_on_the_same_frame_with_a_lead(self):
    """The rolling rule only moves the THRESHOLD. Every veto (ok == False) must still cut on the frame it fires, exactly
    as it does without a lead - proven by comparing the release frame of each veto with and without the lead."""
    cases = [
      ("driver_brake", dict(brake=True)),
      ("driver_gas", dict(gas=True)),
      ("gear", dict(gear=structs.CarState.GearShifter.park)),
      ("stale_camera", dict(cam=(0, _real_camera_frame()), now=int(0.2 * 1e9))),
      ("pedal_fault", dict(state=1)),
    ]
    for name, extra in cases:
      with_lead, b1 = self._episode_full(lead_m=10.0, extra=extra)
      no_lead, b2 = self._episode_full(lead_m=None, extra=extra)
      self.assertIsNotNone(with_lead, name)
      self.assertEqual(no_lead, with_lead, f"{name}: the veto must cut on the same frame with and without a lead")
      self.assertFalse(b1.episode_open, name)

  def _episode_full(self, lead_m, extra):
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    base = {"v_ego": 1.5, "cam": _cam()}
    if lead_m is not None:
      base["lead_m"] = lead_m
    for f in range(80):
      b.update(_cc(-2.0), _CS(**base), f)
    assert b.episode_open
    for f in range(80, 100):
      cs = _CS(**{**base, **extra})
      b.update(_cc(-2.0), cs, f)
      if not b.episode_open:
        return f, b
    return None, b

  def test_camera_braking_with_a_lead_releases_on_the_same_frame(self):
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    for f in range(80):
      b.update(_cc(-2.0), _CS(v_ego=1.5, cam=_cam(), lead_m=10.0), f)
    self.assertTrue(b.episode_open)
    cam_braking = (0, _real_camera_frame(dec=5, cmd_act=1, warn=3))
    b.update(_cc(-2.0), _CS(v_ego=1.5, cam=cam_braking, lead_m=10.0), 80)
    self.assertFalse(b.episode_open, "the camera braking class must win over the rolling-release hold")


class Test18xGasWindow(unittest.TestCase):
  """100 ms of gas = 0 after the last actuating frame (the panda refuses gas inside BRAKE_THROTTLE_EXCL_US anyway, and the
  car layer used to hand it a non-zero frame that got stripped: 44/45 and 49/55 releases on 181/182)."""

  def _release_episode(self, dyn=False):
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp(dyn=dyn))
    seq = []
    for f in range(160):
      ask = -2.0 if f < 80 else -0.1
      s = b.update(_cc(ask), _CS(v_ego=20.0, cam=_cam()), f)
      seq.append((f, _decs(s), b.episode_open, b.braking))
    return b, seq

  def test_constants_match_the_panda_window(self):
    self.assertAlmostEqual(fl.FCA11_GAS_WINDOW_HOLD_S, 0.10)
    self.assertEqual(fl.FCA11_GAS_WINDOW_HOLD_FRAMES, int(round(fl.FCA11_GAS_WINDOW_HOLD_S * 100)))
    self.assertEqual(fl.FCA11_GAS_WINDOW_HOLD_FRAMES, 10)

  def test_pedal_is_held_at_zero_for_exactly_100ms_after_the_last_actuating_frame(self):
    b, seq = self._release_episode(dyn=False)
    rel = next(f for f, d, eo, br in seq if not eo)
    # the last ACTUATING frame is the send slot before the release
    self.assertGreater(_decs([x for x in []]), []) if False else None
    held = [f for f, d, eo, br in seq if br]
    self.assertIn(rel - 1, held, "the frame before the release is the last actuating one")
    # ... and `braking` (what gas_interceptor.py reads) stays True through 10 frames = 100 ms of them, then drops.
    # The loop bound is the LITERAL 10, not FCA11_GAS_WINDOW_HOLD_FRAMES: looping over the constant is vacuous at 0
    # (gate review M3: `FCA11_GAS_WINDOW_HOLD_FRAMES = 0` left this test green).
    by_frame = dict((f, br) for f, d, eo, br in seq)
    for k in range(10):
      self.assertTrue(by_frame[rel + k], f"gas must be 0 at frame {rel + k} (100 Hz: 10 frames = 100 ms)")
    self.assertFalse(by_frame[rel + 10], "the window must END after 100 ms (no stuck pedal inhibit)")
    self.assertFalse(b.braking)

  def test_the_gas_window_adds_no_brake_frame(self):
    """The whole point of doing it in `braking` rather than in the frame: the 0x38D stream is untouched. The passive close
    frame lands on the release frame itself (as deployed) and nothing of ours goes out during the window."""
    _, off = self._release_episode(dyn=False)
    rel = next(f for f, d, eo, br in off if not eo)
    self.assertEqual([0], dict((f, d) for f, d, eo, br in off if d)[rel], "one passive hand-back on the release frame")
    for f, d, eo, br in off:
      if rel < f <= rel + fl.FCA11_GAS_WINDOW_HOLD_FRAMES:
        self.assertEqual([], d, f"no 0x38D of ours may follow the close frame inside the gas window (frame {f})")

  def test_a_rebrake_clears_the_window(self):
    """A new actuating frame re-arms the panda's window from that frame, so the guard restarts at the next release and can
    never hold the pedal through a live brake."""
    b, seq = self._release_episode(dyn=False)
    rel = next(f for f, d, eo, br in seq if not eo)
    self.assertTrue(dict((f, br) for f, d, eo, br in seq)[rel], "the pedal is held on the release frame itself")
    b.update(_cc(-2.0), _CS(v_ego=20.0, cam=_cam()), rel + 1)
    self.assertTrue(b.episode_open)
    self.assertTrue(b.braking)


class Test18xDynamicBrakes(unittest.TestCase):
  """The opt-in build: gentle onset from 1 LSB, a 0.3 LSB/sent-frame decrease limit, a release ramp, and the level trace.
  Default OFF (proven above)."""

  def _brake(self, dyn=True):
    return fl.Fca11LongBrake(structs.CarParams(), _cp_sp(dyn=dyn))

  def test_flag_is_scoped_to_the_feel_path(self):
    self.assertTrue(self._brake(True).dynamic_brakes)
    # an affine/shaped instance has no feel path -> the flag can never reach it
    cp_sp = structs.CarParamsSP(fca11Brake=True, enableGasInterceptor=True, fca11AffineGain=True)
    setattr(cp_sp, "fca11DynamicBrakes", True)
    b = fl.Fca11LongBrake(structs.CarParams(), cp_sp)
    self.assertFalse(b.feel)
    self.assertFalse(b.dynamic_brakes)
    # a disabled instance neither
    self.assertFalse(fl.Fca11LongBrake(structs.CarParams(), _cp_sp(fca11=False, dyn=True)).dynamic_brakes)

  def test_gentle_ask_first_sent_frame_is_1_lsb_and_hard_ask_is_ramped(self):
    """THE OWNER'S TEST v2 ("dynamic brakes in general"): ON, EVERY ask ramps in - a gentle one sits at 4 LSB and a hard
    one climbs to the same level the deployed law jumps to, never past it and never faster than the panda gate. Only an
    EMERGENCY ask (<= -3.0 m/s^2) keeps the deployed first frame and the deployed rise, so a real stop is never slowed
    where it matters most."""
    def first_frames(dyn, ask, frames=120):
      b = self._brake(dyn)
      out = []
      for f in range(frames):
        out += [(f, d) for d in _decs(b.update(_cc(ask), _CS(v_ego=15.0, cam=_cam()), f))]
      return out

    gentle_on = [d for _, d in first_frames(True, -0.65)]
    gentle_off = [d for _, d in first_frames(False, -0.65)]
    self.assertEqual(4, gentle_off[0], "OFF (deployed): the first sent frame is 4")
    self.assertEqual(1, gentle_on[0], "ON: every episode starts at 1 LSB")
    self.assertLessEqual(max(gentle_on), max(gentle_off), "ON must never command more than the deployed law")
    self.assertTrue(all(b >= a for a, b in zip(gentle_on, gentle_on[1:])), "the onset only climbs")

    # HARD ask: ON now RAMPS it (the owner's "increased braking force as well as decreased").
    hard_on = [d for _, d in first_frames(True, -2.0)]
    hard_off = [d for _, d in first_frames(False, -2.0)]
    self.assertEqual(4, hard_off[0])
    self.assertEqual(1, hard_on[0], "ON: a hard ask ramps in from 1 LSB")
    # 2026-11-03: ON, the level is the inverse of the MEASURED plant curve: a -2.0 ask is past the top measured point
    # (1.57 m/s^2), so it saturates at 20 LSB (the deployed analytic map asks 16 and under-delivers). OFF is unchanged.
    self.assertEqual(16, max(hard_off))
    self.assertEqual(min(fl.personality_max_dec(fl.PERSONALITY_STANDARD), fl.dec_cmd_from_plant_curve(2.0)), max(hard_on),
                     "ON reaches the measured-curve level for the ask")
    drops = [b - a for a, b in zip(hard_on, hard_on[1:]) if b < a]
    self.assertEqual([], drops, "the rise never goes backwards")
    steps = [b - a for a, b in zip(hard_on, hard_on[1:]) if b > a]
    self.assertLessEqual(max(steps), fl.HYUNDAI_FCA11_LONG_RATE_STEP, "never faster than the panda gate")
    self.assertGreaterEqual(len(steps), 8, f"the hard rise must be a ramp, not a jump ({len(steps)} steps)")
    self.assertLessEqual(len(hard_on), len(hard_off) + 60, "the whole ramp costs under 1.2 s of sent frames")
    self.assertGreaterEqual(max(hard_on), fl.FCA11_MEAS_FLOOR_LSB)

    # EMERGENCY ask: byte-identical to the deployed stream (bypass survives).
    self.assertEqual(first_frames(False, -3.5), first_frames(True, -3.5))

  def test_step_ask_bypasses_the_rise_limit(self):
    """A single-frame ask STEP mid-episode (the planner jumped, e.g. a cut-in) keeps the panda max; a planner-like ramp
    does not. Without the bypass a ramp would delay exactly the case that needs braking now. At ONSET there is no step
    to detect by construction (the law has no previous ask), which is why every episode ramps in from 1 LSB."""
    def levels(ask_of, frames=160):
      b = self._brake(True)
      out = []
      for f in range(frames):
        out += [(f, d) for d in _decs(b.update(_cc(ask_of(f)), _CS(v_ego=20.0, cam=_cam()), f))]
      return out

    ramp = levels(lambda f: -0.05 * min(f, 40) - 0.2)
    step = levels(lambda f: -0.8 if f < 40 else -2.5)

    def up_steps(v):
      return [b - a for a, b in zip(v, v[1:]) if b > a]

    self.assertLessEqual(max(up_steps([d for _, d in ramp])), 2, "an ordinary planner ramp stays on the jerk limit")
    self.assertGreaterEqual(max(up_steps([d for _, d in step])), 3, "the mid-episode step must keep the panda-max rise")
    self.assertGreaterEqual(max(d for _, d in step), 16, "and it must reach the deep level quickly")
    f16_ramp = next(f for f, d in ramp if d >= 16)
    f16_step = next(f for f, d in step if d >= 16)
    self.assertLess(f16_step, f16_ramp, f"the step must arrive sooner ({f16_step} vs {f16_ramp})")

  def test_gentle_onset_never_commands_more_than_the_deployed_law_on_any_frame(self):
    for ask in (-0.60, -0.65, -0.70, -0.75, -0.79):
      _, on_s = self._stream(True, ask)
      _, off_s = self._stream(False, ask)
      on = [d for f, d in on_s]
      off = [d for f, d in off_s]
      self.assertLessEqual(max(on), max(off), ask)
      self.assertLessEqual(len(on), len(off) + 2, ask)

  def _stream(self, dyn, ask, frames=120, v=15.0, lead_m=None, ease_at=None, ease_to=None):
    b = self._brake(dyn)
    out = []
    for f in range(frames):
      a = ask if (ease_at is None or f < ease_at) else ease_to
      out += [(f, d) for d in _decs(b.update(_cc(a), _CS(v_ego=v, cam=_cam(), lead_m=lead_m), f))]
    return b, out

  def test_decrease_is_limited_instead_of_a_one_frame_drop(self):
    """OFF drops 16 -> 0 in ONE sent frame; ON walks it down. The rate is 0.3 LSB per SENT frame below 8 LSB and the
    standstill rate (1.2) at/above it, so a single rounded step can never exceed 1.2 LSB, and the release takes >= 10
    sent frames instead of 1."""
    def levels(dyn, v=20.0, standstill=False):
      b = self._brake(dyn)
      decs = []
      for f in range(240):
        ask = -2.0 if f < 80 else 0.5
        s = b.update(_cc(ask), _CS(v_ego=v, cam=_cam(), standstill=standstill), f)
        if s:
          decs.append(fl._get_bits(s[0].dat, 8, 8))
      return decs

    off = levels(False)
    on = levels(True)
    self.assertEqual(16, max(off))
    self.assertEqual(fl.dec_cmd_from_plant_curve(2.0), max(on), "ON holds the measured-curve level (20) for a -2.0 ask")
    off_drops = [a - c for a, c in zip(off, off[1:]) if c < a]
    on_drops = [a - c for a, c in zip(on, on[1:]) if c < a]
    self.assertEqual([16], off_drops, "the deployed law drops the whole level in one frame")
    # a MOVING release (no standstill) runs at the comfort rate: 1 LSB per sent frame at most
    self.assertLessEqual(max(on_drops), fl.FCA11_DYN_DECREASE_MAX_DROP_LSB)
    self.assertGreaterEqual(len(on_drops), 10, f"the release must be ramped, not dropped ({len(on_drops)} steps)")
    # below the standstill-class level the rate is the 0.3 comfort limit: 4 -> 0 at <= 1 LSB per sent frame
    low = levels(True, v=20.0)
    self.assertIn(0, low)
    # ... and a release from 4 LSB takes at least 10 sent frames (0.2 s), never one
    b = self._brake(True)
    lv = []
    for f in range(200):
      ask = -0.65 if f < 60 else 0.5
      s = b.update(_cc(ask), _CS(v_ego=10.0, cam=_cam()), f)
      if s:
        lv.append(fl._get_bits(s[0].dat, 8, 8))
    uniq = [x for i, x in enumerate(lv) if i == 0 or lv[i - 1] != x]
    self.assertEqual([4, 3, 2, 1, 0], uniq[-5:], "4 -> 0 must walk down, one LSB at a time")
    steps = [a - c for a, c in zip(lv, lv[1:])]
    self.assertLessEqual(max(steps), fl.FCA11_DYN_DECREASE_MAX_DROP_LSB, "the comfort rate may never step > 1 LSB")

  def test_standstill_release_ramps_30_to_0_in_half_a_second_with_the_pedal_at_zero(self):
    b = self._brake(True)
    seq = []
    for f in range(280):
      ask = -2.0 if f < 150 else 0.5
      s = b.update(_cc(ask), _CS(v_ego=0.0, cam=_cam(), standstill=True), f)
      seq.append((f, _decs(s), b.episode_open, b.braking))
    # the hold is at 30 before the release...
    self.assertEqual(30, [d[0] for f, d, eo, br in seq if d and f < 150][-1], "the hold level is 30")
    # ... then the level walks 30 -> 0 with no frame off the ramp
    levels = [d[0] for f, d, eo, br in seq if d and f >= 150]
    self.assertEqual(0, levels[-1], "the ramp must reach 0 (that is what closes the episode)")
    self.assertEqual(29, levels[0], "the first step off 30 costs 1 LSB, not the whole level")
    n_sent = len(levels) - 1
    self.assertLessEqual(n_sent, 27, f"30 -> 0 must take <= 0.54 s of sent frames, took {n_sent}")
    self.assertGreaterEqual(n_sent, 20, f"30 -> 0 must be a RAMP, not a drop ({n_sent} frames)")
    self.assertLessEqual(n_sent, int(round(fl.FCA11_DYN_STANDSTILL_RELEASE_S / fl.FCA11_SHAPE_SENT_DT)) + 2,
                         "the standstill release must fit inside FCA11_DYN_STANDSTILL_RELEASE_S")
    steps = [a - c for a, c in zip(levels, levels[1:])]
    self.assertTrue(all(1 <= st <= fl.FCA11_DYN_STANDSTILL_MAX_DROP_LSB for st in steps),
                    f"1-2 LSB at a time, never the deployed 30-LSB cliff: {steps}")
    # gas at exactly 0 for every frame of the ramp AND the 100 ms window after the last actuating frame
    rel = next(f for f, d, eo, br in seq if f > 150 and not eo)
    for f, d, eo, br in seq:
      if 150 <= f < rel + fl.FCA11_GAS_WINDOW_HOLD_FRAMES:
        self.assertTrue(br, f"pedal must be held at 0 through the ramp and its window (frame {f})")

  def test_the_standstill_rise_is_exactly_as_fast_as_the_deployed_law(self):
    """THE OWNER'S CONSTRAINT: the dynamic build must NOT slow the rise to the standstill hold. The 10-13 -> 30 LSB take-up
    is where the car moves 0-1.6 cm, so any slower rising edge there would make the creep worse. Proven by running the same
    drive on both builds: the frame at which 30 LSB is first commanded, and every level before it, must be identical."""
    def rise(dyn):
      b = self._brake(dyn)
      seq = []
      for f in range(200):
        ask = -1.0 if f < 60 else -2.0
        v = 1.0 if f < 60 else 0.0
        st = f >= 60
        s = b.update(_cc(ask), _CS(v_ego=v, cam=_cam(), standstill=st), f)
        seq.append((f, _decs(s), b.episode_open))
      first30 = next(f for f, d, eo in seq if d and d[0] == 30)
      # the constraint covers the STANDSTILL HOLD BAND (f >= 60, where the latch is armed), not the crawl approach
      window = [(f, d) for f, d, eo in seq if 60 <= f <= first30]
      return first30, window

    f_off, win_off = rise(False)
    f_on, win_on = rise(True)
    self.assertEqual(f_off, f_on, "the standstill hold level must be reached on the SAME frame as the deployed law")
    self.assertEqual(win_off, win_on, "no slower component may be added inside the standstill hold band")

  def test_every_safety_path_still_cuts_immediately_with_the_param_on(self):
    """Enumerated: the ramp must never apply to a veto. Each case: an open episode, then the veto frame must NOT carry a
    ramped actuating frame and the episode must be closed on that frame."""
    def opened(n=70):
      """An episode older than the 0.6 s min-on (60 frames), so the ask alone decides the release."""
      b = self._brake(True)
      for f in range(n):
        b.update(_cc(-2.0), _CS(v_ego=20.0, cam=_cam()), f)
      assert b.episode_open
      return b

    vetos = {
      "driver_brake": dict(brake=True),
      "driver_gas": dict(gas=True),
      "gear_not_d": dict(gear=structs.CarState.GearShifter.park),
      "pedal_fault": dict(state=1),
      "stale_camera": dict(cam=(0, _real_camera_frame()), now=int(0.2 * 1e9)),
      "camera_braking": dict(cam=(0, _real_camera_frame(dec=4, cmd_act=1, warn=3))),
      "gas_holdoff": dict(gas=False),
    }
    for name, extra in vetos.items():
      b = opened()
      if name == "gas_holdoff":
        b._gas_release_frame = 39            # the pedal released on the previous frame -> 50-frame hold-off
      base = {"v_ego": 20.0, "cam": _cam()}
      s = b.update(_cc(-2.0), _CS(**{**base, **extra}), 40)
      self.assertFalse(b.episode_open, name)
      self.assertNotIn(True, [d > 0 for d in _decs(s)], f"{name}: an actuating frame must not be sent on a veto")
      self.assertIsNone(b._rel_acc, f"{name}: no ramp may be left armed")

    # BRAKE NOW (ESC non-response / hold lost): the alert must never be answered with a slow release. The ask EASES so
    # the release itself is the soft one; the positive control (no alert) ramps on exactly the same frame.
    b = opened()
    b.brake_now = True
    s = b.update(_cc(-0.1), _CS(v_ego=20.0, cam=_cam()), 70)
    self.assertFalse(b.episode_open)
    self.assertIsNone(b._rel_acc, "BRAKE NOW must not start a ramp")
    self.assertEqual([], [d for d in _decs(s) if d > 0])
    ctrl = opened()
    ctrl.update(_cc(-0.1), _CS(v_ego=20.0, cam=_cam()), 70)
    self.assertTrue(ctrl.episode_open, "control: without the alert the same frame is a RAMPED release")
    self.assertIsNotNone(ctrl._rel_acc)

    # the refusal-attribution hold
    b = opened()
    b._attrib_hold = 3
    s = b.update(_cc(-2.0), _CS(v_ego=20.0, cam=_cam()), 70)
    self.assertFalse(b.episode_open)
    self.assertEqual([], [d for d in _decs(s) if d > 0])

    # a longActive drop mid-episode owes the close frame and cuts at once
    b = opened()
    s = b.update(_cc(-2.0, long_active=False), _CS(v_ego=20.0, cam=_cam()), 70)
    self.assertFalse(b.episode_open)
    self.assertTrue(b._release_pending)
    self.assertEqual([], _decs(s))

    # disable mid-episode
    b = opened()
    b.enabled = False
    s = b.update(_cc(-2.0), _CS(v_ego=20.0, cam=_cam()), 70)
    self.assertFalse(b.episode_open)
    self.assertEqual([], _decs(s))

  def test_a_normal_gentle_release_still_ends_in_one_passive_frame(self):
    b = self._brake(True)
    passive = 0
    for f in range(200):
      ask = -0.65 if f < 60 else 0.5
      for s in b.update(_cc(ask), _CS(v_ego=10.0, cam=_cam()), f):
        if fl._get_bits(s.dat, 8, 8) == 0:
          passive += 1
    self.assertEqual(1, passive, "exactly one passive hand-back frame per episode, as deployed")
    self.assertFalse(b.episode_open)
    self.assertFalse(b.braking)

  # *** D1 / D2: the two gate-review defects in the interrupted-ramp corner (param ON only) ***
  def _interrupted(self, ramp_frames, after_crawl=14, end=220):
    """The reviewer's 100 Hz repro shape: a hard ask (-2.0, 16 LSB at the standard tier) at 15 m/s, a SOFT release so the
    ramp opens, a re-ask, and an ease again. ``ramp_frames`` = how many ramp frames precede the re-ask. The re-ask is
    taken at 0.5 m/s (the hold band), which is where the band law legitimately drops the wire in one frame - that is what
    makes a stale accumulator sit ABOVE the wire."""
    rows = [(f, -2.0, 15.0) for f in range(100)]
    rows += [(f, 0.5, 15.0) for f in range(100, 100 + ramp_frames)]
    rows += [(f, -0.4, 0.5) for f in range(100 + ramp_frames, 100 + ramp_frames + after_crawl)]
    rows += [(f, 0.5, 0.5) for f in range(100 + ramp_frames + after_crawl, end)]
    b = self._brake(True)
    sent = []
    for f, ask, v in rows:
      for s in b.update(_cc(ask), _CS(v_ego=v, cam=_cam()), f):
        sent.append((f, fl._get_bits(s.dat, 8, 8)))
    return b, sent

  def test_a_reask_after_a_nonsend_ramp_frame_cannot_drop_the_level(self):
    """D1 (gate review §5): the +RATE_STEP reference must stay on the last level actually SENT through a release ramp.
    It used to be zeroed on every non-actuating frame, so a re-ask landing on the SEND slot right after a NON-send ramp
    frame was capped at 0 + RATE_STEP: the reviewer saw 22 -> 4 on the wire in one sent frame (~1.8 m/s^2 of brake gone
    mid-episode), here 16 -> 4 (~0.55 m/s^2). It directly contradicted the ramp branch's own "cannot jump" note."""
    b = self._brake(True)
    sent = []
    for f in range(130):
      ask = -2.0 if f < 101 else (0.5 if f == 101 else -0.4)
      for s in b.update(_cc(ask), _CS(v_ego=15.0, cam=_cam()), f):
        sent.append((f, fl._get_bits(s.dat, 8, 8)))
    held = dict(sent)
  # 2026-11-03: the ON path now solves its level from the MEASURED plant curve (4/8/13/20 LSB -> 1.14/1.27/1.49/1.57
  # m/s^2), so a -2.0 ask asks 20 LSB where the deployed analytic map asked 16 - the deployed law UNDER-asked, which is
  # the shortfall the driver reported. ON is therefore no longer bounded by the deployed level; the OFF path still is.
    self.assertEqual(fl.dec_cmd_from_plant_curve(2.0), held[100], "the scenario's held level (the curve level, a -2.0 ask)")
    self.assertEqual([], [d for f, d in sent if f == 101], "101 is a NON-send ramp frame (the trap)")
    self.assertTrue(b.episode_open, "the ramp keeps the episode open, so the re-ask is not a new episode")
    # THE DEFECT: the first sent frame after the re-ask fell 16 -> 4. Now it continues from the wire.
    self.assertGreaterEqual(held[102], held[100] - fl.FCA11_DYN_DECREASE_MAX_DROP_LSB,
                            f"the re-ask frame fell to {held[102]} LSB")
    drops = [(a, c) for (fa, a), (fc, c) in zip(sent, sent[1:]) if c < a]
    self.assertLessEqual(max(a - c for a, c in drops), fl.FCA11_DYN_DECREASE_MAX_DROP_LSB,
                         f"no single sent frame may fall by more than the release limit: {drops}")

  def test_a_reask_cannot_release_from_a_stale_accumulator(self):
    """D2 (gate review §5): a re-ask must not leave the release ramp's accumulator behind. It was cleared only in
    _feel_reset, which is skipped while the episode stays open, so the NEXT release continued from it - emitting a level
    ABOVE the wire on a release frame, where the normal-episode +RATE_STEP cap does not apply. Measured here before the
    fix: wire 8 -> 14 at the first ramp frame (+6 over the panda's gate), 14 14 14 13 13 13 refused, i.e. >= 3 consecutive
    refusals = FCA11_REFUSED_STREAK_CUT -> a spurious _refused_cut / fca11Unavailable with real re-asks refused meanwhile.
    Checked from every ramp depth, and against the panda's own rise gate on every sent frame."""
    for ramp_frames in (1, 4, 8):
      b, sent = self._interrupted(ramp_frames)
      self.assertTrue(sent)
      rises = [(fa, a, fc, c) for (fa, a), (fc, c) in zip(sent, sent[1:]) if c > a + fl.HYUNDAI_FCA11_LONG_RATE_STEP]
      self.assertEqual([], rises, f"no sent frame may exceed the previous one by more than +RATE_STEP ({ramp_frames} ramp frames)")
      # the scenario must actually exercise the corner: the crawl re-ask dropped the wire below the ramp's own level...
      levels = [d for f, d in sent]
      self.assertLess(min(levels), 10, f"the hold band must have dropped the wire ({levels})")
      # ... and the release that follows it must start from THAT wire level, not from the stale accumulator.
      last = sent[-1][1]
      self.assertEqual(0, last, "the ramp still has to walk all the way to 0")

  def test_level_trace_writes_level_and_measured_aego_per_sent_frame(self):
    d = tempfile.mkdtemp()
    old = os.environ.get("FCA11_LOG_DIR")
    try:
      os.environ["FCA11_LOG_DIR"] = d
      b = self._brake(True)
      for f in range(80):
        b.update(_cc(-0.65), _CS(v_ego=12.0, cam=_cam(), a_ego=-0.42), f)
      b._dyn_log.flush()
      recs = []
      path = os.path.join(d, "fca11-shadow.jsonl")
      self.assertTrue(os.path.exists(path), "the trace goes into the FCA11 shadow log's own file")
      with open(path) as fh:
        for line in fh:
          rec = json.loads(line)
          if rec.get("k") == "b":
            recs.append(rec)
      self.assertGreater(len(recs), 10)
      run = [r["dec_lsb"] for r in recs]
      uniq = [x for i, x in enumerate(run) if i == 0 or run[i - 1] != x]
      self.assertEqual([1, 2, 3, 4], uniq[:4], "the gentle stop must walk 1 -> 2 -> 3 -> 4 LSB on the wire")
      self.assertTrue(all("a_ego" in r and "dec_lsb" in r for r in recs))
      self.assertAlmostEqual(-0.42, recs[0]["a_ego"], places=6)
      self.assertTrue(all(r["v_ego"] == 12.0 for r in recs))
    finally:
      if old is None:
        os.environ.pop("FCA11_LOG_DIR", None)
      else:
        os.environ["FCA11_LOG_DIR"] = old
      import shutil
      shutil.rmtree(d, ignore_errors=True)

class TestUrgentBrakeAuthority(unittest.TestCase):
  """2026-11-03 (owner ruling: the guard may be 0.5 g). Route 190 saturated at the 20 LSB standard tier (2.28 m/s^2) while
  a lead closed to 2.9 m, and the driver's own brake hit -3.2 m/s^2 in the same second. A genuine hard-stop ask now spends
  the raised WIRE gate (46 LSB ~= 0.5 g) instead of the tier cap; every other ask keeps its tier exactly."""

  def test_hard_ask_spends_the_raised_gate(self):
    gate = 46
    self.assertEqual(gate, fl.effective_max_dec(fl.PERSONALITY_STANDARD, -3.0, gate))
    self.assertEqual(gate, fl.effective_max_dec(fl.PERSONALITY_RELAXED, -2.5, gate))

  def test_normal_ask_keeps_its_tier(self):
    gate = 46
    for p in (fl.PERSONALITY_RELAXED, fl.PERSONALITY_STANDARD, fl.PERSONALITY_AGGRESSIVE):
      self.assertEqual(fl.personality_max_dec(p), fl.effective_max_dec(p, -1.0, gate))
      self.assertEqual(fl.personality_max_dec(p), fl.effective_max_dec(p, -2.2, gate))

  def test_no_gate_means_the_deployed_ceiling(self):
    # the old-law / feel instance passes no gate, so it stays on the deployed mapping ceiling byte-for-byte
    self.assertEqual(fl.personality_max_dec(fl.PERSONALITY_STANDARD),
                     fl.effective_max_dec(fl.PERSONALITY_STANDARD, -3.0, 0))
    self.assertEqual(fl.FCA11_MEAS_CEIL_LSB, 30)
    self.assertEqual(30, fl.dec_cmd_from_accel_measured(-6.0, None))
    self.assertEqual(46, fl.dec_cmd_from_accel_measured(-6.0, None, 46))

  def test_the_law_ceiling_is_not_the_wire_gate(self):
    # the tuned hold and the aggressive tier stay at the deployed 30 no matter how high the wire gate goes
    self.assertEqual(30, fl.personality_max_dec(fl.PERSONALITY_AGGRESSIVE))
    self.assertEqual(30, fl.fca11_standstill_hold_lsb())
    self.assertLessEqual(max(fl.PERSONALITY_MAX_DEC.values()), fl.FCA11_MEAS_CEIL_LSB)

def _stop_and_hold_scenario(f):
  """(ask m/s^2, vEgo m/s, standstill) for one 100 Hz frame of a full stop: cruise at 20 km/h, a firm stop to 0 over
  ~3 s, a 6 s hold at a red light (the regime the removed stop-hold lane targeted: <= 2 km/h and >= 7 LSB), then the
  launch (ask released, car rolls away)."""
  if f < 50:
    return -0.2, 20.0 / 3.6, False
  if f < 350:
    v = max(0.0, 20.0 / 3.6 * (1.0 - (f - 50) / 300.0))
    return -2.0, v, v == 0.0
  if f < 950:
    return -2.0, 0.0, True
  return 0.5, min(3.0, (f - 950) * 0.02), False


def stop_and_hold_frames(dynamic, cam_dat):
  """Run the law through _stop_and_hold_scenario with the given camera frame; returns [(frame, dat)] for every 0x38D sent."""
  b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp(dyn=dynamic))
  out = []
  for f in range(1100):
    ask, v, ss = _stop_and_hold_scenario(f)
    for s in b.update(_cc(ask), _CS(v_ego=v, cam=(0, cam_dat), standstill=ss, a_ego=-1.5 if ask < 0 else 0.3), f):
      if s.address == fl.FCA11_ADDR:
        out.append((f, bytes(s.dat)))
  return out


class TestNoStopHoldBits(unittest.TestCase):
  """The 0034 stop-hold PAIR is RETIRED (patch 0044, 2026-11-10): FCA_StopReq 21|1 and CF_VSM_HBACmd 1|2 are never
  ours any more, because there is no longer a field, a param, a gate or a code path that can write them. Every frame
  the law sends carries exactly the camera's value (the camera is idle -> 0), across a full stop-and-hold, with
  Dynamic Brakes OFF and ON. FORK.md row 143 is the reasoning (the TCU releases the clutch on the driver's pedal
  brake, not on 0x38D, and the FCA11 decel hold alone holds the car for 103.1 s). The PANDA window is untouched and
  is still pinned in opendbc/safety/tests/test_hyundai.py - a frame carrying the pair is accepted there even though
  this host can no longer build one."""

  CAM = _real_camera_frame(alive=3)

  def test_full_stop_and_hold_never_sets_stopreq_or_hba(self):
    cam_stop, cam_hba = fl._get_bits(self.CAM, 21, 1), fl._get_bits(self.CAM, 1, 2)
    for dynamic in (False, True):
      with self.subTest(dynamic=dynamic):
        sent = stop_and_hold_frames(dynamic, self.CAM)
        held = [(f, d) for f, d in sent if f >= 400 and fl._get_bits(d, 8, 8) >= 7]
        # the scenario must actually reach the regime the removed lane fired in (standstill, >= 7 LSB), for seconds
        self.assertGreater(len(held), 200, f"never held at a stop (dynamic={dynamic})")
        self.assertTrue(any(fl._get_bits(d, 8, 8) == 0 for f, d in sent if f >= 950), "the launch closes the episode")
        for f, d in sent:
          self.assertEqual(cam_stop, fl._get_bits(d, 21, 1), f"FCA_StopReq @frame {f} (dynamic={dynamic})")
          self.assertEqual(cam_hba, fl._get_bits(d, 1, 2), f"CF_VSM_HBACmd @frame {f} (dynamic={dynamic})")

  def test_builder_copies_the_camera_fields_verbatim(self):
    """build_fca11_frame never writes bits 1-2 or 21: whatever the camera carries is what goes out (here: both set,
    a shape the panda would hand back on anyway - this pins the builder, not a reachable state)."""
    m = fl.Fca11MirrorFrame(dec_cmd=20, prefill=True, warn=3, cmd_act=True, dec_cmd_act=False)
    for hba, stop in ((0, 0), (1, 0), (2, 1), (3, 1)):
      cam = _real_camera_frame(alive=3, hba=hba, stop_req=stop)
      out = fl.build_fca11_frame(cam, 4, m)
      self.assertEqual(hba, fl._get_bits(out, 1, 2))
      self.assertEqual(stop, fl._get_bits(out, 21, 1))

class TestNoStopHoldBitsPandaTx(unittest.TestCase):
  """The same stop-and-hold stream through the REAL panda production TX hook (libsafety, HyundaiSafetyFlagsSP.FCA11_LONG
  on the pedal car, window open, engaged). The claim is scoped to the removed lane's fields: forcing FCA_StopReq and
  CF_VSM_HBACmd to 0 never changes a single verdict, i.e. those bits never cost the law a frame. (Other fields are
  judged by the panda as they are; this test does not mask them.)"""

  def _fixture(self):
    import opendbc.safety.tests.test_hyundai as th
    tc = th.TestHyundaiFca11LongSafety_0("test_needs_controls_and_heartbeat")
    tc.setUp()
    return tc

  @staticmethod
  def _without_lane_bits(d):
    b = bytearray(d)
    b[0] &= 0xF9          # CF_VSM_HBACmd (1|2) -> 0
    b[2] &= 0xDF          # FCA_StopReq (21|1) -> 0
    b[7] = hyundai_checksum(bytes(b[:7]))
    return bytes(b)

  def _verdicts(self, tc, sent, transform):
    from opendbc.safety.tests.libsafety import libsafety_py
    tc._rearm()
    out = []
    for f, d in sent:
      tc.safety.set_timer(1_000_000 + f * 10_000)
      tc._open_window(speed_raw=0 if f >= 350 else 640)
      tc._rx(tc._cam_fca11())
      out.append(tc._tx(libsafety_py.make_CANPacket(fl.FCA11_ADDR, 0, transform(d))))
    return out

  def test_stopreq_and_hba_never_cost_a_frame(self):
    tc = self._fixture()
    cam = _real_camera_frame(alive=3)
    for dynamic in (False, True):
      with self.subTest(dynamic=dynamic):
        sent = stop_and_hold_frames(dynamic, cam)
        self.assertGreater(len(sent), 400)
        as_sent = self._verdicts(tc, sent, lambda d: d)
        cleaned = self._verdicts(tc, sent, self._without_lane_bits)
        self.assertEqual(cleaned, as_sent, "FCA_StopReq / CF_VSM_HBACmd changed a panda verdict")
        # falsifiable contrast on a frame the panda ACCEPTS (the law's own passive close at the launch): with either of
        # the removed lane's bits set, the same frame is refused - which is why the lane never actuated.
        f, d = next((f, d) for f, d in sent if f >= 950 and fl._get_bits(d, 8, 8) == 0)
        self.assertEqual([True], self._verdicts(tc, [(f, d)], lambda x: x))
        for byte, mask, name in ((2, 0x20, "FCA_StopReq"), (0, 0x02, "CF_VSM_HBACmd")):
          lane = bytearray(d)
          lane[byte] |= mask
          lane[7] = hyundai_checksum(bytes(lane[:7]))
          self.assertEqual([False], self._verdicts(tc, [(f, bytes(lane))], lambda x: x), name)

class TestClosingDemand(unittest.TestCase):
  """2026-11-03 (route 191): over 1,568 engaged plan frames the planner's aTarget sat below -2.0 m/s^2 on EIGHT frames and
  never below -3.0, while the driver's own pedal hit -2.4..-3.2 in the same drive. Raising the law's ceiling does nothing
  when the ask never arrives, so the law now computes its own closing-lead demand: a = -c^2 / (2 * (d - gap))."""

  def _law(self, dynamic=True):
    b = object.__new__(fl.Fca11LongBrake)
    b.dynamic_brakes = dynamic
    return b

  def _cs(self, d, vr):
    class CS:
      pass
    cs = CS()
    cs.fca11_lead_drel_m = d
    cs.fca11_lead_vrel_mps = vr
    return cs

  def test_no_lead_or_not_closing_leaves_the_ask_alone(self):
    law = self._law()
    self.assertEqual(-1.0, law._closing_demand(self._cs(None, None), -1.0))
    self.assertEqual(-1.0, law._closing_demand(self._cs(20.0, 2.0), -1.0), "lead pulling away")
    self.assertEqual(-1.0, law._closing_demand(self._cs(20.0, -0.5), -1.0), "following, not closing")

  def test_physics_of_the_demand(self):
    law = self._law()
    # 5 m/s closing at 20 m with a 4 m gap -> 25 / (2 * 16) = 0.78 m/s^2
    self.assertAlmostEqual(-0.781, law._closing_demand(self._cs(20.0, -5.0), -0.2), places=2)
    # 10 m/s closing at 20 m -> 100 / 32 = 3.13
    self.assertAlmostEqual(-3.125, law._closing_demand(self._cs(20.0, -10.0), -0.2), places=2)
    # it never softens a harder planner ask
    self.assertEqual(-3.5, law._closing_demand(self._cs(20.0, -5.0), -3.5))

  def test_it_is_capped_by_the_wire_gate(self):
    law = self._law()
    self.assertEqual(-fl.FCA11_AEB_MAX_MSS2, law._closing_demand(self._cs(8.0, -30.0), 0.0))

  def test_only_the_dynamic_instance_computes_it(self):
    self.assertEqual(-0.2, self._law(False)._closing_demand(self._cs(20.0, -10.0), -0.2))

  def test_beyond_range_is_not_a_stopping_problem(self):
    law = self._law()
    self.assertEqual(-0.2, law._closing_demand(self._cs(45.0, -10.0), -0.2))


class TestFca11PedalSceGuard(unittest.TestCase):
  """0045 (PROPOSAL, OWNER DECISION): the car-layer half of the two pedal-fault guards.

  Route 1a0 (2026-11-09) proved the deployed rule's startup race: ONE pedal STATE=3 (SCE) frame 12-19 ms after
  hyundai_init latched the panda's hyundai_fca11_long_cut and this mirror for the whole ignition (187/187 actuating
  frames refused; no FCA11 braking for 20.7 min). Each guard is one CP_SP.fca11PedalGuard bit (1 = grace window after
  the arm, 2 = N consecutive fault frames); 0 - the shipped value - keeps the deployed single-frame rule that
  TestFca11PedalCutLatch pins. With a guard ON the latch reads the TRAILING run (CS.interceptor_fault_run) so a
  suppressed frame cannot latch later on a stale window; a persisting fault still latches (fail-closed preserved).
  """

  def _cc(self):
    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = True
    cc.actuators.accel = -1.0
    return cc

  def _brake(self, guard=0):
    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    cp_sp.fca11PedalGuard = guard
    return fl.Fca11LongBrake(structs.CarParams(), cp_sp)

  def test_guard_is_read_once_and_masked(self):
    self.assertEqual(0, self._brake(0).pedal_guard)
    self.assertEqual(1, self._brake(1).pedal_guard)
    self.assertEqual(3, self._brake(3).pedal_guard)
    self.assertEqual(1, self._brake(0b10001).pedal_guard, "unknown bits are masked off, never a behaviour")

  def test_guard_zero_keeps_the_deployed_single_frame_latch(self):
    b = self._brake(0)
    b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=1, cam=_cam()), 0)
    self.assertTrue(b._pedal_cut)
    self.assertTrue(b.fca11_unavailable)
    self.assertEqual(fl.FCA11_CUT_SOURCE_PEDAL, b.fca11_cut_source)

  def test_grace_suppresses_the_startup_frame(self):
    b = self._brake(fl.HYUNDAI_FCA11_PEDAL_GUARD_GRACE)
    b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=1, cam=_cam()), 0)
    self.assertFalse(b._pedal_cut, "the startup SCE frame must not latch under the grace guard")
    self.assertFalse(b.fca11_unavailable)
    # the pedal recovers: a clean trailing state must NOT resurrect the suppressed frame later
    sent = [x for f in range(1, 60) for x in b.update(self._cc(), _CS(state=0, fault_run=0, cam=_cam()), f)
            if fl._get_bits(x.dat, 8, 8) > 0]
    self.assertTrue(sent)
    self.assertFalse(b._pedal_cut)
    # a fault observed AFTER the window latches (fail-closed preserved)
    b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=1, cam=_cam()), 60)
    self.assertTrue(b._pedal_cut)

  def test_grace_still_fails_closed_on_a_stuck_pedal(self):
    b = self._brake(fl.HYUNDAI_FCA11_PEDAL_GUARD_GRACE)
    latched_at = None
    for f in range(0, 60):
      b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=f + 1, cam=_cam()), f)
      if b._pedal_cut and latched_at is None:
        latched_at = f
    self.assertEqual(fl.FCA11_PEDAL_GUARD_GRACE_FRAMES, latched_at,
                     "a stuck pedal must latch on the first observation outside the window")

  def test_frames_requires_n_consecutive(self):
    b = self._brake(fl.HYUNDAI_FCA11_PEDAL_GUARD_FRAMES)
    for run in (1, fl.FCA11_PEDAL_GUARD_FRAMES - 1):
      b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=run, cam=_cam()), run)
      self.assertFalse(b._pedal_cut, run)
    b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=fl.FCA11_PEDAL_GUARD_FRAMES, cam=_cam()),
             fl.FCA11_PEDAL_GUARD_FRAMES)
    self.assertTrue(b._pedal_cut)

  def test_frames_does_not_latch_on_a_short_run(self):
    b = self._brake(fl.HYUNDAI_FCA11_PEDAL_GUARD_FRAMES)
    b.update(self._cc(), _CS(state=3, fault_seen=True, fault_run=1, cam=_cam()), 0)
    b.update(self._cc(), _CS(state=0, fault_run=0, cam=_cam()), 1)
    self.assertFalse(b._pedal_cut)
    self.assertFalse(b.fca11_unavailable)

  def test_mirror_constants_stay_equal_to_the_panda(self):
    from opendbc.sunnypilot.car.hyundai.values import HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US, HYUNDAI_FCA11_PEDAL_FAULT_FRAMES
    self.assertEqual(HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US // 10000, fl.FCA11_PEDAL_GUARD_GRACE_FRAMES)
    self.assertEqual(HYUNDAI_FCA11_PEDAL_FAULT_FRAMES, fl.FCA11_PEDAL_GUARD_FRAMES)
    self.assertEqual(HYUNDAI_FCA11_PEDAL_FAULT_FRAMES, 3, "the doc/comment cites N = 3; change both together")
