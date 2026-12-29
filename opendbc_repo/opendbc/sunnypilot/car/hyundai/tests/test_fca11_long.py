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

  def test_constants_mirror_c(self):
    # 0040: the speed floors are DELETED (panda HYUNDAI_FCA11_LONG_MIN_SPEED and the car layer's
    # HYUNDAI_FCA11_LONG_MIN_SPEED_KPH / FCA11_BRAKE_MIN_KPH). There is no speed gate left at either layer.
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
    # the law's own ceiling (0.30 g) is not the panda's wire gate (0.46 g); only the 0057 strong hold uses the room between them
    self.assertEqual((30, 46), (fl.FCA11_CONT_CEIL_LSB, HYUNDAI_FCA11_LONG_MAX_DEC))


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

  def test_camera_braking(self):
    # 0053: the hand-back is ONLY the braking class
    for kw in (dict(dec=1), dict(cmd_act=1), dict(dec_cmd_act=1), dict(hba=1), dict(hba=2), dict(stop_req=1)):
      self.assertTrue(fl.camera_braking(_real_camera_frame(**kw)), kw)
    for kw in (dict(), dict(warn=1), dict(warn=2), dict(warn=3), dict(prefill=1), dict(warn=3, prefill=1)):
      self.assertFalse(fl.camera_braking(_real_camera_frame(**kw)), kw)


class _CS:
  """Minimal CarState double: the only attributes Fca11LongBrake reads."""
  def __init__(self, v_ego=20.0, gear=structs.CarState.GearShifter.drive, brake=False, gas=False,
               state=0, cam=None, now=0, lead_closing=False, a_ego=0.0, standstill=False, wheel_min_kph=None,
               fault_seen=False, lead_m=None, lead_vrel=None, fault_run=0):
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
    # the lead the car layer publishes every controller frame (carcontroller.py, from CC_SP.leadOne; None = no lead)
    self.fca11_lead_drel_m = lead_m
    self.fca11_lead_vrel_mps = lead_vrel
    self.fca11_echoes = []


def _cam(v=0.0):
  return (0, _real_camera_frame(alive=3))

def _open_episode(b, accel=-2.0, start=0, level=1, personality=fl.PERSONALITY_STANDARD, **cs):
  """Step a constant ask until a brake episode is open with at least `level` steps on the wire. Returns the next frame number, which is odd
  (the episode opens and climbs on the even 50 Hz send slots). The law climbs from 0 at 2 m/s^3: a hard ask opens within 0.1 s, never on
  its first frame."""
  for f in range(start, start + 600):
    b.update(_cc(accel), _CS(**{"cam": _cam(), **cs}), f, personality)
    if b.episode_open and b._dec_last_sent >= level:
      return f + 1
  raise AssertionError(f"no episode with {level} steps on the wire")


# a camera frame 0.2 s old: the mirror source is stale, so the frame is vetoed without any latch
STALE = dict(cam=(0, _real_camera_frame()), now=int(0.2 * 1e9))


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
      for f in range(60):
        self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f))
        self.assertFalse(b.episode_open)

  def test_off_inert_every_personality(self):
    # toggle OFF must be byte-for-byte inert for any personality value (incl. out-of-range) and the kwarg-omitted path
    for p in (fl.PERSONALITY_RELAXED, fl.PERSONALITY_STANDARD, fl.PERSONALITY_AGGRESSIVE, 255):
      b = self._brake(self._cp_sp(fca11=False))
      for f in range(60):
        self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f, p), p)
        self.assertFalse(b.episode_open, p)
        self.assertEqual(0, b._dec_last_sent, p)         # no state mutation
      self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), 60), p)  # kwarg omitted -> default standard, still inert

  def test_an_ask_opens_an_episode_and_its_end_walks_it_down_to_zero(self):
    b = self._brake(self._cp_sp())
    f = _open_episode(b, level=8)
    levels = []
    f0 = f
    for f in range(f0, f0 + 200):
      levels += _decs(b.update(self._cc(-0.2), _CS(cam=_cam()), f))   # engine braking alone covers -0.2
      if not b.episode_open:
        break
    self.assertFalse(b.episode_open)
    self.assertEqual(sorted(levels, reverse=True), levels, "a release only ever falls")
    self.assertGreater(len(levels), 2, "and it is a ramp, not a drop")
    self.assertEqual(0, levels[-1])

  def test_a_veto_ends_the_brake_but_a_crawl_does_not(self):
    # (a) driver brake -> the cut latch sets blocked_until_resume -> release on the SAME frame.
    b = self._brake(self._cp_sp())
    f = _open_episode(b)
    sends = b.update(self._cc(-2.0), _CS(cam=_cam(), brake=True), f)
    self.assertTrue(b.blocked_until_resume)
    self.assertFalse(b.episode_open)
    self.assertEqual([], sends)
    # (b) 0040: the speed floor is GONE - dropping to a crawl no longer releases; the brake holds DOWN THROUGH ZERO.
    b2 = self._brake(self._cp_sp())
    f = _open_episode(b2)
    f0 = f
    for f in range(f0, f0 + 100):
      b2.update(self._cc(-2.0), _CS(v_ego=fl.FCA11_STOP_KPH / 3.6, cam=_cam()), f)
      self.assertTrue(b2.episode_open, "0040: a crawl/standstill must KEEP braking (no floor)")
    # (c) a stale camera frame releases immediately.
    b3 = self._brake(self._cp_sp())
    f = _open_episode(b3)
    b3.update(self._cc(-2.0), _CS(**STALE), f)
    self.assertFalse(b3.episode_open)

  def test_every_immediate_release_condition_still_fires_mid_episode(self):
    """Full safety-path audit: each veto must release on the SAME frame, with and without a closing lead (the law's own closing demand is
    part of the ask, so it must not outvote a veto either)."""
    P, S, N = structs.CarState.GearShifter.park, structs.CarState.GearShifter.sport, structs.CarState.GearShifter.neutral
    cam_brk = (0, _real_camera_frame(dec=10))
    # (name, the frame, latched after it?)
    vetoes = [("gas", dict(gas=True), False),   # 0038: per-frame, no latch
              ("brake", dict(brake=True), True),
              *[(f"gear {g}", dict(gear=g), True) for g in (P, S, N)],
              *[(f"pedal {s}", dict(state=s), False) for s in (1, 2, 3, 6)],
              ("camera", dict(cam=cam_brk), False),   # 0053: cam_brake, releases on its own
              ("stale", STALE, False),
              ("no camera", dict(cam=None), False)]
    for lead in ({}, dict(lead_m=10.0, lead_vrel=-3.0)):
      for name, extra, latched in vetoes:
        for even in (0, 1):                      # a veto on a frame without and on one with a send slot
          with self.subTest(name=name, lead=bool(lead), even=even):
            b = self._brake(self._cp_sp())
            f = _open_episode(b, level=4, **lead)
            if even:
              b.update(self._cc(-2.0), _CS(cam=_cam(), **lead), f)
            self.assertTrue(b.episode_open)
            s = b.update(self._cc(-2.0), _CS(**{"cam": _cam(), **lead, **extra}), f + even)
            self.assertFalse(b.episode_open)
            self.assertFalse(any(_decs(s)), "no actuating frame on a veto")
            self.assertEqual(latched, b.blocked_until_resume)
            self.assertEqual(name == "camera", b.cam_brake)

    def opened():
      b = self._brake(self._cp_sp())
      return b, _open_episode(b, level=4)

    # the driver's gas hold-off: the pedal released on the previous frame -> 50 frames without a brake
    b, f = opened()
    b._gas_release_frame = f - 1
    self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f))
    self.assertFalse(b.episode_open)
    # the refusal-attribution hold
    b, f = opened()
    b._attrib_hold = 3
    self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f))
    self.assertFalse(b.episode_open)
    # longActive off
    b, f = opened()
    self.assertEqual([], b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), f))
    self.assertFalse(b.episode_open)
    self.assertTrue(b._release_pending, "and the close frame is owed")
    # disabled mid-episode
    b, f = opened()
    b.enabled = False
    self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f))
    self.assertFalse(b.episode_open)
    # control: none of these on the frame -> it brakes on. 0053: a camera WARNING is not a veto either
    for cam in (_cam(), (0, _real_camera_frame(warn=2))):
      b, f = opened()
      s = b.update(self._cc(-2.0), _CS(cam=cam), f) + b.update(self._cc(-2.0), _CS(cam=cam), f + 1)
      self.assertTrue(b.episode_open)
      self.assertGreaterEqual(min(_decs(s)), 4)

  def test_there_is_no_speed_floor(self):
    # 0040: a request at a standstill is SERVED like any other
    b = self._brake(self._cp_sp())
    _open_episode(b, v_ego=0.0)
    self.assertGreaterEqual(b._dec_last_sent, 1)

  def test_no_send_without_fresh_camera(self):
    for cs in (dict(cam=None), STALE):           # no camera frame at all; a frame older than 100 ms
      b = self._brake(self._cp_sp())
      for f in range(60):
        self.assertEqual([], b.update(self._cc(-2.0), _CS(**cs), f))
    b = self._brake(self._cp_sp())               # control: 100 ms old is still fresh
    _open_episode(b, now=int(0.1 * 1e9))

  def test_send_rate_every_other_frame(self):
    b = self._brake(self._cp_sp())
    f = _open_episode(b)
    s1 = b.update(self._cc(-2.0), _CS(cam=_cam()), f)
    s2 = b.update(self._cc(-2.0), _CS(cam=_cam()), f + 1)
    self.assertEqual((0, 1), (len(s1), len(s2)))
    self.assertEqual(0x38D, s2[0].address)
    self.assertEqual(0, s2[0].src)

  def test_rate_limit_growth(self):
    # growth is capped at RATE_STEP per camera period, and a hard ask lands on the one ceiling at every personality
    for p in (fl.PERSONALITY_AGGRESSIVE, fl.PERSONALITY_STANDARD, fl.PERSONALITY_RELAXED):
      b = self._brake(self._cp_sp())
      decs = []
      for f in range(400):
        decs += _decs(b.update(self._cc(-5.0), _CS(cam=_cam()), f, p))
      self.assertEqual(sorted(decs), decs, p)
      self.assertLessEqual(max(c - a for a, c in zip([0] + decs, decs, strict=False)), fl.HYUNDAI_FCA11_LONG_RATE_STEP, p)
      self.assertEqual(fl.FCA11_CONT_CEIL_LSB, decs[-1], p)

  def test_blocked_until_resume_latch_on_cut(self):
    b = self._brake(self._cp_sp())
    f = _open_episode(b)
    # driver brake -> latch; no more braking even after the pedal/window clear
    b.update(self._cc(-2.0), _CS(cam=_cam(), brake=True), f)
    self.assertTrue(b.blocked_until_resume)
    f0 = f
    for f in range(f0 + 1, f0 + 61):
      self.assertFalse(any(_decs(b.update(self._cc(-2.0), _CS(cam=_cam()), f))))
      self.assertFalse(b.episode_open)
    # disengage -> re-engage clears it
    b.update(self._cc(-2.0, engaged=False), _CS(cam=_cam()), f + 1)
    b.update(self._cc(-2.0, engaged=True), _CS(cam=_cam()), f + 2)
    self.assertFalse(b.blocked_until_resume)
    # 0035: the cut ENDED the episode with its passive frame; there is NO cooldown, so braking is back at once.
    self.assertLess(_open_episode(b, start=f + 3) - f, 20)

  def test_passive_release_frame_on_every_episode_end(self):
    """G7 (N1): every braking episode must end with exactly ONE passive 0x38D (the panda needs it to
    close its FCA11-long episode; camera frames do not pass the TX hook)."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b, level=4)
    # release: the ask goes away; the frame that ends the episode is the passive mirror frame (all brake fields 0, Warn 0)
    got = []
    f0 = f
    for f in range(f0, f0 + 200):
      got += [(b.episode_open, x) for x in b.update(self._cc(-0.2), _CS(cam=_cam()), f)]
    self.assertFalse(b.episode_open, "episode never released")
    passive = [(o, x) for o, x in got if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0]
    self.assertEqual(1, len(passive), "exactly one passive frame must close the episode")
    self.assertIs(passive[0][1], got[-1][1], "and nothing of ours follows it")
    p = passive[0][1].dat
    self.assertEqual(0, fl._get_bits(p, 0, 1), "Prefill")     # the camera's idle shape
    self.assertEqual(0, fl._get_bits(p, 3, 2), "Warn")
    self.assertEqual(0, fl._get_bits(p, 20, 1), "CmdAct")
    self.assertEqual(0, fl._get_bits(p, 31, 1), "DecCmdAct")
    self.assertEqual(hyundai_checksum(p[:7]), p[7])
    # and while engaged the stream is ONLY actuating frames (never a stray passive)
    b2 = self._brake(self._cp_sp())
    decs = [d for f in range(100) for d in _decs(b2.update(self._cc(-2.0), _CS(cam=_cam()), f))]
    self.assertGreater(len(decs), 30)
    self.assertGreaterEqual(min(decs), 1)

  # *** 0038: EXPLICIT ZERO on override (the load-bearing escape) ***

  def test_override_sends_an_explicit_zero_frame_not_omission(self):
    """0038 (criterion 4, load-bearing): when braking is suppressed by the driver's gas, the transmitted frame must
    carry EXPLICIT ZERO brake fields (DecCmd 0, Prefill 0, Warn 0, CmdAct 0, DecCmdAct 0) - never a stale value and
    never merely STOPPED (omission). The escape from a hold is not 'driver gas' by itself: it is OUR explicit zero
    reaching the ESC. The mirror is always sourced from a fresh camera frame and the zero is written into it, so the
    ESC sees the camera's idle shape with our fields cleared."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b, level=8)                              # a brake episode at a real level
    out = b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), f) + b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), f + 1)
    self.assertEqual(1, len(out), "one frame on the first 50 Hz slot of the gas override")
    dat = out[0].dat
    self.assertEqual(fl.FCA11_ADDR, out[0].address)
    self.assertEqual(0, fl._get_bits(dat, 8, 8), "CR_VSM_DecCmd must be an EXPLICIT 0")
    self.assertEqual(0, fl._get_bits(dat, 0, 1), "CF_VSM_Prefill 0")
    self.assertEqual(0, fl._get_bits(dat, 3, 2), "CF_VSM_Warn 0")
    self.assertEqual(0, fl._get_bits(dat, 20, 1), "FCA_CmdAct 0")
    self.assertEqual(0, fl._get_bits(dat, 31, 1), "CF_VSM_DecCmdAct 0")
    self.assertEqual(hyundai_checksum(dat[:7]), dat[7], "fresh CRC over the zeroed fields")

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
    withheld, sent = self._withheld(b, 3000, start=_open_episode(b))
    self.assertEqual(0, withheld)
    self.assertEqual(1500, sent)

  def test_f7_multi_episode_profiles_are_never_withheld(self):
    """F7: back-to-back episodes, each longer than the old budget, separated by gaps all SHORTER than the old 3 s
    cooldown: once open, every frame of every episode brakes (0 withheld), and every episode ends with exactly one passive
    close frame. RED on 0034 (the budget edge + cooldown)."""
    b = self._brake(self._cp_sp())
    f = 0
    total_withheld = 0
    for gap in (4, 50, 150, 298):
      f = _open_episode(b, start=f)
      withheld, _ = self._withheld(b, 400, start=f)
      total_withheld += withheld
      f += 400
      got = []
      while b.episode_open:                              # the ask ends: the level walks down to 0
        got += b.update(self._cc(0.0), _CS(cam=_cam()), f)
        f += 1
      for g in range(f, f + gap):
        got += b.update(self._cc(0.0), _CS(cam=_cam()), g)
        self.assertFalse(b.episode_open, g)
      self.assertEqual(1, len([x for x in got if fl._get_bits(x.dat, 8, 8) == 0]), f"close frame, gap {gap}")
      f += gap
    withheld, _ = self._withheld(b, 400, start=_open_episode(b, start=f))
    self.assertEqual(0, total_withheld + withheld)

  def test_f7_close_frame_ordering_holds_a_rebrake_at_most_one_slot(self):
    """F7: the ONE remaining car-layer hold-off is the close-frame ordering. The episode ends on an ODD frame (no send slot; one
    stale camera frame), the ask is still there on the next: the owed passive frame goes out first on the even slot and the re-brake
    starts on the slot after it - 20 ms, never a clock."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b, level=4)
    self.assertEqual([], b.update(self._cc(-2.0), _CS(**STALE), f))        # odd: nothing sent yet
    self.assertFalse(b.episode_open)
    out = b.update(self._cc(-2.0), _CS(cam=_cam()), f + 1)
    self.assertEqual([0], _decs(out), "the close frame goes out first")
    withheld, _ = self._withheld(b, 200, start=f + 3)
    self.assertEqual(0, withheld, "and the re-brake is never withheld after it")

  def test_f7_no_budget_or_cooldown_reference_remains(self):
    """F7: the mirror is gone, not just bypassed: no constant, no state, no published mirror."""
    for name in ("FCA11_BUDGET_FRAMES", "FCA11_COOLDOWN_FRAMES", "FCA11_COOLDOWN_MARGIN_FRAMES"):
      self.assertFalse(hasattr(fl, name), name)
    b = self._brake(self._cp_sp())
    for attr in ("_in_budget", "_budget_start", "_budget_end"):
      self.assertFalse(hasattr(b, attr), attr)
    with open(fl.__file__) as f:
      src = f.read()
    for token in ("FCA11_BUDGET_FRAMES", "FCA11_COOLDOWN_FRAMES", "_in_budget", "_budget_end", "set_budget_mirror",
                  "budget_can_arm", "_fca11_budget_predicate"):
      self.assertNotIn(token, src, token)

  def test_off_path_emits_no_passive_frame(self):
    """G7: the OFF path (fca11Brake False -> enabled False) is inert: no mirror frame of any kind."""
    b = self._brake(self._cp_sp(fca11=False))
    for f in range(200):
      self.assertEqual([], b.update(self._cc(-2.0 if f < 100 else 0.5), _CS(cam=_cam()), f), f)
      self.assertFalse(b.episode_open, f)

  def test_camera_braking_hands_back_but_warning_does_not(self):
    """0053 (was test_camera_request_latches): a braking-class camera frame withholds every 0x38D; a warning does not."""
    b = self._brake(self._cp_sp())
    for f in range(60):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=(0, _real_camera_frame(dec=5))), f))
    self.assertTrue(b.cam_brake)
    self.assertFalse(b.blocked_until_resume)
    b = self._brake(self._cp_sp())
    _open_episode(b, cam=(0, _real_camera_frame(warn=2)))
    self.assertFalse(b.cam_brake)

  def test_gear_gate(self):
    b = self._brake(self._cp_sp())
    for f in range(60):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), f))
    self.assertTrue(b.blocked_until_resume)

  def test_pedal_fault_blocks(self):
    for st in (1, 2, 3, 6):
      b = self._brake(self._cp_sp())
      for f in range(60):
        self.assertEqual([], b.update(self._cc(-2.0), _CS(state=st, cam=_cam()), f), st)
    for st in (0, 4, 5):
      _open_episode(self._brake(self._cp_sp()), state=st)

  def test_alert_gate(self):
    # 0040: the old below-12 hand-over alert is REPLACED by "supervise stop": steady while we are braking below
    # FCA11_SUPERVISE_KPH (15 km/h). No lead gate any more (the floor it warned about is gone).
    b = self._brake(self._cp_sp())
    f = _open_episode(b, v_ego=13.0 / 3.6)   # opens an episode at 13 km/h
    self.assertTrue(b.supervise_stop)
    self.assertTrue(b.low_speed_alert)                              # retained alias
    b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam()), f)
    self.assertTrue(b.episode_open)
    self.assertFalse(b.supervise_stop)
    b.update(self._cc(-2.0), _CS(v_ego=13.0 / 3.6, cam=_cam()), f + 1)
    self.assertTrue(b.supervise_stop)
    # not braking -> no supervise alert even at a crawl (the alert is conditioned on a commanded brake)
    b2 = self._brake(self._cp_sp())
    for f in range(60):
      b2.update(self._cc(0.5), _CS(v_ego=5.0 / 3.6, cam=_cam()), f)
      self.assertFalse(b2.episode_open)
      self.assertFalse(b2.supervise_stop)

  # *** 0040: stop-to-zero, no hold cap, the three alerts, and the per-episode logger ***

  def test_commands_through_zero_and_holds_with_no_cap(self):
    """0040 REQUIREMENT: below ~0.5 km/h the car layer keeps commanding the hold; it never drops to a passive frame
    merely because the speed is low, and there is NO self-imposed hold cap. At a full stop the command keeps flowing
    and stop_complete (the hand-off alert) is up."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b, v_ego=0.0, standstill=True)     # a standstill request must still emit an actuating frame
    self.assertTrue(b.stop_complete)
    # 30 s of a standstill hold: the car layer withholds NOTHING (no hold cap)
    withheld, sent = self._withheld(b, 3000, accel=-2.0, start=f,
                                    cs=_CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=-2.0))
    self.assertEqual(0, withheld, "no self-imposed hold cap: not one frame withheld in 30 s at a stop")
    self.assertGreater(sent, 1000)
    self.assertEqual(fl.fca11_standstill_hold_lsb(), b._dec_last_sent)

  def test_stop_complete_only_at_a_stop_and_only_while_holding(self):
    b = self._brake(self._cp_sp())
    f = _open_episode(b, v_ego=10.0 / 3.6)                           # moving
    self.assertFalse(b.stop_complete)
    b.update(self._cc(-2.0), _CS(v_ego=0.2 / 3.6, cam=_cam()), f)    # at a stop (<= 0.5 km/h)
    self.assertTrue(b.episode_open)
    self.assertTrue(b.stop_complete)
    # standstill flag alone also counts (all wheels <= 0.375 km/h)
    b2 = self._brake(self._cp_sp())
    _open_episode(b2, v_ego=0.8 / 3.6, standstill=True)
    self.assertTrue(b2.stop_complete)
    # and at a stop without a brake it stays down
    b3 = self._brake(self._cp_sp())
    for f in range(60):
      b3.update(self._cc(0.5), _CS(v_ego=0.0, cam=_cam(), standstill=True), f)
      self.assertFalse(b3.stop_complete)

  def test_brake_now_on_esc_non_response(self):
    """0040: RED persistent BRAKE NOW when the MEASURED decel is < 0.4x expected for 500 ms while commanding >= 8 LSB;
    clears ONLY on driver brake; a genuinely delivered decel never trips it. 0041: no_response is additionally gated
    on MOVING > 5 km/h and a command SUSTAINED for the ESC lag (0.62 s), so the test pre-seeds BOTH the measurement
    timer and the command-stable gate."""
    import time as _t
    v = 20.0 / 3.6
    # (a) a real delivered decel does NOT trip it, even after > 500 ms
    b = self._brake(self._cp_sp())
    f = _open_episode(b, level=fl.FCA11_NORESPONSE_MIN_LSB, v_ego=v, a_ego=-1.0)
    b._noresp_since = _t.monotonic() - 1.0
    b._noresp_cmd_since = _t.monotonic() - 1.0
    b.update(self._cc(-2.0), _CS(v_ego=v, cam=_cam(), a_ego=-5.0), f)   # measured decel >> expected
    self.assertFalse(b.brake_now, "responding ESC: no alert")
    # (b) non-response for > 500 ms while commanding >= 8 LSB -> RED
    b2 = self._brake(self._cp_sp())
    f = _open_episode(b2, level=fl.FCA11_NORESPONSE_MIN_LSB, v_ego=v, a_ego=0.0)
    self.assertFalse(b2.brake_now, "under 500 ms of non-response: not yet")
    b2._noresp_since = _t.monotonic() - 1.0
    b2._noresp_cmd_since = _t.monotonic() - 1.0
    b2.update(self._cc(-2.0), _CS(v_ego=v, cam=_cam(), a_ego=0.0), f)
    self.assertTrue(b2.brake_now)
    self.assertEqual("no_response", b2.brake_now_reason)
    # persistent: a good frame alone does NOT clear it (within the 2 s self-heal window)
    b2.update(self._cc(-2.0), _CS(v_ego=v, cam=_cam(), a_ego=-5.0), f + 1)
    self.assertTrue(b2.brake_now, "persistent: a good frame alone does not clear it")
    # clears on driver brake
    b2.update(self._cc(-2.0), _CS(v_ego=v, cam=_cam(), brake=True), f + 2)
    self.assertFalse(b2.brake_now)

  def test_brake_now_on_hold_lost(self):
    """0040: RED persistent BRAKE NOW when the car moves (v > 2 km/h) with no gas while we are holding a stop."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b, level=fl.FCA11_NORESPONSE_MIN_LSB, v_ego=0.0, standstill=True, a_ego=-2.0)   # establish the hold
    self.assertFalse(b.brake_now)
    b.update(self._cc(-2.0), _CS(v_ego=3.0 / 3.6, cam=_cam(), a_ego=-2.0), f)               # crept to 3 km/h, no gas
    self.assertTrue(b.brake_now)
    self.assertEqual("hold_lost", b.brake_now_reason)
    b.update(self._cc(-2.0), _CS(v_ego=3.0 / 3.6, cam=_cam(), brake=True), f + 1)          # clears on driver brake
    self.assertFalse(b.brake_now)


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
    """R7-A: at 100 Hz the ramp the panda's rule allows must step by <= RATE_STEP per SENT frame.

    Before G8 the reference advanced on the odd (unsent) frames too, so the sent ramp stepped +2*RATE_STEP
    and the panda (which allows +RATE_STEP over the last ACCEPTED frame) refused every frame after the first. The law's own
    slew is slower than the panda's rule, so the rule only shows after a veto: the level the law had reached (30) is still wanted, and
    the wire has to climb back to it.
    """
    b = self._brake()
    f = _open_episode(b, accel=-5.0, level=30)
    b.update(self._cc(-5.0), _CS(**STALE), f)            # one stale camera frame ends the episode
    self.assertFalse(b.episode_open)
    decs = []
    f0 = f
    for f in range(f0 + 1, f0 + 41):
      decs += _decs(b.update(self._cc(-5.0), _CS(cam=_cam()), f))
    self.assertEqual(4, fl.HYUNDAI_FCA11_LONG_RATE_STEP)
    self.assertEqual([0, 4, 8, 12, 16, 20, 24, 28, 30, 30], decs[:10], "the close frame, then +RATE_STEP per sent frame")

  def test_r7c_passive_on_next_slot_then_immediate_rebrake(self):
    """R7-C (0035): an episode that ends on an odd frame -> the passive goes out one frame later on the 50 Hz slot; the very next
    send slot may brake again (no cooldown, no margin)."""
    b = self._brake()
    f_rel = _open_episode(b, level=8)                    # odd: not a 50 Hz send slot
    s_rel = b.update(self._cc(-2.0), _CS(**STALE), f_rel)
    self.assertFalse(b.episode_open)
    self.assertEqual([], s_rel, "odd release frame emits nothing (passive is on the 50 Hz slot)")
    s_pas = b.update(self._cc(-2.0), _CS(cam=_cam()), f_rel + 1)
    self.assertEqual([0], _decs(s_pas), "passive on the next send slot")
    b.update(self._cc(-2.0), _CS(cam=_cam()), f_rel + 2)
    s_new = b.update(self._cc(-2.0), _CS(cam=_cam()), f_rel + 3)
    self.assertTrue(b.episode_open, "re-brake on the next send slot is commanded (0035: no cooldown)")
    self.assertEqual([fl.HYUNDAI_FCA11_LONG_RATE_STEP], _decs(s_new),
                     "and restarts at the onset step, exactly what the panda's onset rule allows")

  def test_r7d_longactive_off_owes_and_emits_the_passive_frame(self):
    """R7-D: a mid-episode longActive drop must still close the episode with a passive frame."""
    b = self._brake()
    f = _open_episode(b)
    # longActive drops mid-episode: no frame may go out, but a passive frame is OWED
    f0 = f
    for f in range(f0, f0 + 3):                            # further longActive-off frames keep owing (no re-arm)
      self.assertEqual([], b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), f))
      self.assertFalse(b.episode_open)
      self.assertTrue(b._release_pending, "the longActive-off exit owes the passive frame")
    # the first frame back with longActive emits the passive frame before any new actuation
    got = []
    f0 = f
    for f in range(f0 + 1, f0 + 41):
      for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f):
        got.append((f, fl._get_bits(x.dat, 8, 8), fl._get_bits(x.dat, 3, 2)))
    passive = [g for g in got if g[1] == 0]
    self.assertEqual(1, len(passive), f"exactly one passive frame must close the dropped episode: {got}")
    self.assertEqual(0, passive[0][2], "Warn 0 on the passive frame")
    self.assertFalse(b._release_pending)
    self.assertEqual(passive[0], got[0], "passive first, actuation after")
    self.assertGreater(len(got), 1, "and braking comes back")

  def test_invariant_every_opened_episode_ends_with_one_passive_frame(self):
    """Invariant: any episode that OPENS must end with exactly one passive 0x38D on every exit path where
    the panda's episode state persists (brake / gas / gear / camera-owns / staleness / longActive-off).
    The only path that sends none is the DISABLED path, where the panda re-arms on hyundai_init - checked
    separately at the end."""
    # 0053: the CAMERA-BRAKING exit is the one path that sends NOTHING while it holds (the panda refuses every host
    # 0x38D then, and the camera's frame is what the ESC must see); its owed close frame is checked just below.
    exits = {"brake": dict(brake=True), "gas": dict(gas=True), "gear": dict(gear=structs.CarState.GearShifter.sport), "stale": STALE}

    # 0053 camera-braking exit: zero 0x38D while the camera brakes, then EXACTLY one passive close frame - the first
    # host frame after the hand-back releases - and only then can a new episode actuate.
    b = self._brake()
    f = _open_episode(b)
    got = []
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
    for _ in range(40):
      got += [(f, fl._get_bits(x.dat, 8, 8)) for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f)]
      f += 1
    self.assertEqual(0, got[0][1], f"first frame after the release is the owed passive close: {got}")
    self.assertEqual(1, len([g for g in got if g[1] == 0]), got)
    self.assertGreater(len(got), 1, "and braking comes back")

    for name, extra in exits.items():
      for even in (0, 1):  # odd and even exit frames: the passive must appear either way
        b = self._brake()
        f = _open_episode(b)
        if even:
          b.update(self._cc(-2.0), _CS(cam=_cam()), f)
        self.assertTrue(b.episode_open, name)
        got = []
        f0 = f
        for f in range(f0 + even, f0 + even + 40):
          for x in b.update(self._cc(-2.0), _CS(**{"cam": _cam(), **extra}), f):
            got.append((f, fl._get_bits(x.dat, 8, 8)))
        self.assertEqual([0], [g[1] for g in got], f"{name}, even={even}: exactly one frame, the passive one: {got}")

    # longActive-off: same invariant, delivered on the first frame back
    for even in (0, 1):
      b = self._brake()
      f = _open_episode(b)
      if even:
        b.update(self._cc(-2.0), _CS(cam=_cam()), f)
      f += even
      b.update(self._cc(-2.0, long_active=False), _CS(cam=_cam()), f)
      self.assertTrue(b._release_pending)
      got = []
      f0 = f
      for f in range(f0 + 1, f0 + 41):
        for x in b.update(self._cc(-2.0), _CS(cam=_cam()), f):
          got.append((f, fl._get_bits(x.dat, 8, 8)))
      self.assertEqual(1, len([g for g in got if g[1] == 0]),
                       f"longActive-off, even={even}: exactly one passive frame, got {got}")
      self.assertEqual(0, got[0][1])

    # the DISABLED path is the one exception: inert, no passive frame (the panda re-arms on hyundai_init)
    b = self._brake()
    f = _open_episode(b)
    b.enabled = False
    f0 = f
    for f in range(f0, f0 + 40):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(cam=_cam()), f), f)
      self.assertFalse(b.episode_open, f)

  def test_random_drives_keep_the_panda_contract(self):
    """Seeded fuzz of the whole law with the car's own holds on (standstill clamp, strong hold, engage-at-standstill floor): random asks,
    speeds, standstill, driver pedals, camera loss, engagement and refused echoes. Every ACTUATING frame grows by <= +RATE_STEP over the
    last frame the panda accepted (0 after a passive or a refusal), never passes the panda's cap, never carries more than the law's
    ceiling while the car moves, and never goes out on a vetoed frame."""
    import random
    speeds = [0.0, 0.0, 0.0, 0.3, 0.9, 1.4, 3.3, 14.0, 30.0]
    asks = [0.8, 0.0, -0.1, -0.35, -0.5, -0.73, -1.0, -1.5, -2.0, -2.0, -3.0, -5.0]
    seen = 0
    for seed in range(8):
      rng = random.Random(seed)
      cp_sp = structs.CarParamsSP(fca11Brake=True, enableGasInterceptor=True, fca11StandstillClamp=True, fca11StrongHold=1)
      b = self._brake(cp_sp)
      last = 0
      kw, active, echo, accel = dict(v_ego=14.0), True, [], -2.0
      for f in range(4000):
        if f % 40 == 0:
          v = rng.choice(speeds)
          kw = dict(v_ego=v, standstill=v == 0.0, a_ego=rng.uniform(-3.0, 0.5))
          veto = rng.random()
          kw.update(dict(gas=True) if veto < .05 else dict(brake=True) if veto < .1 else STALE if veto < .15 else {})
          if rng.random() < .1:
            active = not active
        if f % 15 == 0:
          accel = rng.choice(asks)
        cs = _CS(**{"cam": _cam(), **kw})
        cs.fca11_esc_ack = True
        b.observe_echo(echo)
        echo = []
        for x in b.update(self._cc(accel, engaged=active, long_active=active), cs, f, seed % 3):
          d = fl._get_bits(x.dat, 8, 8)
          ctx = (seed, f, accel, kw, last, d)
          self.assertLessEqual(d - last, fl.HYUNDAI_FCA11_LONG_RATE_STEP, ctx)
          self.assertLessEqual(d, HYUNDAI_FCA11_LONG_MAX_DEC, ctx)
          if d:
            seen += 1
            self.assertFalse(kw.get("gas") or kw.get("brake") or "now" in kw or not active, ctx)
            if not kw["standstill"] and kw["v_ego"] >= .5 and last <= fl.FCA11_CONT_CEIL_LSB:
              self.assertLessEqual(d, fl.FCA11_CONT_CEIL_LSB, ctx)
          refused = d > 0 and rng.random() < .01
          echo.append((192 if refused else 128, bytes(x.dat)))
          last = 0 if refused else d
    self.assertGreater(seen, 4000, "activity: the drives must really brake")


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
    _open_episode fails."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b)                                       # brake episode opens (hard ask)
    b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), f)     # driver escapes with the gas: per-frame release
    self.assertFalse(b.episode_open)
    self.assertFalse(b.blocked_until_resume, "gas never latches on the car layer either")
    # the pedal releases and the driver cruises for a while (well past the 0.5 s hold-off = 50 frames)
    f0 = f
    for f in range(f0 + 1, f0 + 200):
      b.update(self._cc(-0.2), _CS(gas=False, cam=_cam()), f)  # release edge stamped on the first of these
    self.assertFalse(b.blocked_until_resume)
    self.assertFalse(b.episode_open)
    # a NEW brake request arrives, still the SAME engagement, no new resume edge: served as fast as the first
    self.assertLess(_open_episode(b, start=f + 1) - f, 20)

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
    for f in range(3, 100):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gas=True, cam=_cam()), f), f)
    # released: hold-off then served
    for f in range(100, 100 + fl.GAS_HOLDOFF_FRAMES):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), f), f)
    self.assertLess(_open_episode(b, start=f + 1) - f, 20)

  def test_gear_override_rearms_on_resume(self):
    """Gear out of D latched before the engage clears on the first clean frame after the resume (G9 T1 parity)."""
    b = self._brake(self._cp_sp())
    b.update(self._cc(engaged=False), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 0)
    self.assertTrue(b._driver_cut)
    b.update(self._cc(engaged=True), _CS(gear=structs.CarState.GearShifter.sport, cam=_cam()), 2)
    self.assertTrue(b._driver_cut)                                   # grant frame still out of D
    b.update(self._cc(accel=-2.0), _CS(gear=structs.CarState.GearShifter.drive, cam=_cam()), 4)
    self.assertFalse(b.blocked_until_resume)
    self.assertLess(_open_episode(b, start=5), 25)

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
    releases and the hold-off elapses (no disengage/re-engage, no resume edge), the request still standing is served."""
    b = self._brake(self._cp_sp())
    f = _open_episode(b)
    sends = b.update(self._cc(), _CS(gas=True, cam=_cam()), f) + b.update(self._cc(), _CS(gas=True, cam=_cam()), f + 1)
    self.assertEqual([0], _decs(sends), "the close frame")
    self.assertFalse(b.blocked_until_resume)
    # the release is stamped on the next frame; hold off for 50 frames, then serve the request
    f0 = f
    for f in range(f0 + 2, f0 + 2 + fl.GAS_HOLDOFF_FRAMES):
      self.assertEqual([], b.update(self._cc(-2.0), _CS(gas=False, cam=_cam()), f), f)
    self.assertLess(_open_episode(b, start=f + 1) - f, 20)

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
    """Open an episode, then let the ask go so it releases; return (frame, passive_dat) of the single passive close frame."""
    f = _open_episode(b, level=4)
    f0 = f
    for f in range(f0, f0 + 400):
      for x in b.update(self._cc(-0.2), _CS(cam=_cam()), f):
        if int(x.address) == fl.FCA11_ADDR and fl._get_bits(x.dat, 8, 8) == 0:
          self.assertFalse(b.episode_open)
          return f, bytes(x.dat)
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
    """0035: an accepted close needs nothing more, and the next brake is served at once and stays on."""
    b = self._brake()
    b.observe_echo([])
    f_emit, dat = self._emit_close(b)
    b.observe_echo([(128, dat)])                          # accepted by the panda TX hook
    self.assertFalse(b._release_pending)
    self.assertIsNone(b._pending_echo)
    f_open = _open_episode(b, start=f_emit + 1)
    self.assertLess(f_open - f_emit, 20)
    for f in range(f_open, f_open + 400):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
      self.assertTrue(b.episode_open, f)

  def test_refused_close_echo_arriving_after_a_rebrake_never_cuts_it(self):
    """0035: a REFUSED-close echo that lands after the next brake has already started must NOT re-owe the close
    frame (that would force the live brake off for a slot - a silent truncation)."""
    b = self._brake()
    b.observe_echo([])
    f_emit, dat = self._emit_close(b)
    f_open = _open_episode(b, start=f_emit + 1)
    b.observe_echo([(192, dat)])                           # late refusal of the OLD close frame
    self.assertFalse(b._release_pending)
    for f in range(f_open, f_open + 200):
      b.update(self._cc(-2.0), _CS(cam=_cam()), f)
      self.assertTrue(b.episode_open, f)

  def test_refused_actuating_echo_restarts_the_ramp(self):
    """0035: if the panda REFUSES an actuating frame mid-brake (e.g. its onset rule after a >100 ms stream gap), the
    next frame restarts at RATE_STEP instead of repeating the refused level forever (which would keep the stream
    stale and lose the rest of the brake). Passive/accepted echoes do not touch the ramp."""
    b = self._brake()
    b.observe_echo([])
    f = _open_episode(b, accel=-5.0, level=30)
    s = b.update(self._cc(-5.0), _CS(cam=_cam()), f) + b.update(self._cc(-5.0), _CS(cam=_cam()), f + 1)
    b.observe_echo([(128, bytes(s[-1].dat))])             # accepted: no change
    s = b.update(self._cc(-5.0), _CS(cam=_cam()), f + 2) + b.update(self._cc(-5.0), _CS(cam=_cam()), f + 3)
    self.assertEqual([30], _decs(s))
    b.observe_echo([(192, bytes(s[0].dat))])              # refused actuating frame
    decs = []
    f0 = f
    for f in range(f0 + 4, f0 + 24):
      decs += _decs(b.update(self._cc(-5.0), _CS(cam=_cam()), f))
    self.assertEqual([4, 8, 12, 16, 20, 24, 28, 30, 30, 30], decs, "restarts at the onset step and climbs back to the ask")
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
    lag. A command below 8 never opens it."""
    b = self._brake()
    f = _open_episode(b, accel=-0.8, v_ego=20.0 / 3.6, a_ego=0.0)
    self.assertLess(b._dec_last_sent, fl.FCA11_NORESPONSE_MIN_LSB)
    self.assertIsNone(b._noresp_cmd_since, "a sub-8-LSB command must not open the command-stable gate")
    self.assertFalse(b.brake_now)
    f = _open_episode(b, accel=-2.0, start=f, level=fl.FCA11_NORESPONSE_MIN_LSB, v_ego=20.0 / 3.6, a_ego=0.0)
    self.assertIsNotNone(b._noresp_cmd_since, "control: from 8 LSB the clock runs")
    self.assertFalse(b.brake_now, "but one frame of it is not an alert")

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
      f = _open_episode(b, state=st)
      self.assertFalse(b._pedal_cut, st)
      self.assertFalse(b.fca11_unavailable, st)
      self.assertNotEqual([], b.update(self._cc(-2.0), _CS(state=st, cam=_cam()), f + 1), st)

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
      _open_episode(b, state=st, fault_seen=False)
      self.assertFalse(b._pedal_cut, st)
      self.assertFalse(b.fca11_unavailable, st)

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
    f = _open_episode(b, start=1)
    sends = b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), f + 1)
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
    b.update(self._cc(-2.0), _CS(state=0, cam=_cam()), f + 2)  # recompute fca11_unavailable
    self.assertFalse(b.fca11_unavailable, "healed -> no longer unavailable")
    # a NEW fault frame re-latches (the heal only cleared the stale over-latch)
    b.update(self._cc(-2.0), _CS(state=3, cam=_cam()), f + 3)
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
      for f in range(start, start + 60):
        b.update(self._cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True, a_ego=0.0), f)
        sv = sv or b.supervise_stop
        sc = sc or b.stop_complete
      self.assertGreaterEqual(b._dec_last_sent, fl.FCA11_NORESPONSE_MIN_LSB)
      b._noresp_since = _t.monotonic() - 1.0
      b._noresp_cmd_since = _t.monotonic() - 1.0
      b.update(self._cc(-2.0), _CS(v_ego=20.0 / 3.6, cam=_cam(), a_ego=0.0), start + 60)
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
    f = _open_episode(b)
    self.assertFalse(b._refused_cut)
    b.observe_echo([(192, self._act())])                  # streak 1
    self.assertFalse(b._refused_cut)
    b.observe_echo([(192, self._act())])                  # streak 2 -> still under the cut
    self.assertFalse(b._refused_cut)
    b.observe_echo([(192, self._act())])                  # streak 3 -> TRIP
    self.assertTrue(b._refused_cut)
    b.update(self._cc(-2.0), _CS(cam=_cam()), f)          # recompute fca11_unavailable
    self.assertTrue(b.fca11_unavailable)
    # ... and the flag does NOT suppress sends (ground truth stays live)
    self.assertTrue(b.episode_open)

  def test_does_not_trip_at_two_refusals(self):
    b = self._brake()
    f = _open_episode(b)
    b.observe_echo([(192, self._act())])
    b.observe_echo([(192, self._act())])
    self.assertEqual(2, b._refused_streak)
    self.assertFalse(b._refused_cut)
    b.update(self._cc(-2.0), _CS(cam=_cam()), f)
    self.assertFalse(b.fca11_unavailable)

  def test_accepted_echo_resets_and_self_heals(self):
    b = self._brake()
    f = _open_episode(b)
    sends = b.update(self._cc(-2.0), _CS(cam=_cam()), f + 1)
    ours = [bytes(s.dat) for s in sends if s.address == fl.FCA11_ADDR and s.dat[1] != 0]
    self.assertTrue(ours, "control: an actuating frame of ours is on the wire")
    for _ in range(3):
      b.observe_echo([(192, self._act())])
    self.assertTrue(b._refused_cut)
    b.observe_echo([(128, ours[-1])])                     # the panda accepts OUR actuating frame again (L5 E)
    self.assertFalse(b._refused_cut)
    self.assertEqual(0, b._refused_streak)
    b.update(self._cc(-2.0), _CS(cam=_cam()), f + 2)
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
    _open_episode(b)
    for _ in range(6):
      b.observe_echo([(192, bytes([0] * 8))])            # passive (DecCmd 0)
      b.observe_echo([(192, b"\x00\x09")])               # short
    self.assertEqual(0, b._refused_streak)
    self.assertFalse(b._refused_cut)

  def test_burst_counts_each_refused_frame(self):
    # a burst of refused actuating frames in one tick counts each one toward the streak
    b = self._brake()
    _open_episode(b)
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
    f = _open_episode(b)
    for _ in range(3):
      b.observe_echo([(192, self._act())])
    self.assertTrue(b._refused_cut)
    b.enabled = False
    b.update(self._cc(-2.0), _CS(cam=_cam()), f)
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

  def _on(self, b, start=0, level=1):
    """Step camera periods of a hard ask on an idle camera until `level` steps are on the wire; returns the next frame."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    for f in range(start, start + 400, 2):
      if any(d >= level for d in _decs(self._step(b, cv.frame(), f))):
        return f + 2
    raise AssertionError("no brake")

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
        sends = self._step(b, dat, self._on(b))                       # braking on an idle camera, then this frame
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
    f = self._on(b)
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
    """A hard ask until n frames of ours went out; the echo of the i-th of them is decided by verdict(i) (True = accepted)."""
    from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cv
    echoes, i, end = [], 0, f + 2000
    while i < n:
      sends = self._step(b, cv.frame(), f, echoes=echoes)
      f += 2
      self.assertLess(f, end, "the stream stopped braking")
      echoes = [(128 if verdict(i) else 192, bytes(x.dat)) for x in sends]
      i += bool(sends)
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
  """17c (route 17c, owner: "need higher hold to prevent creep"): at a real standstill the law holds FCA11_STANDSTILL_HOLD_LSB (30) at every
  personality. This is the law alone; the 0056 / 0057 / 0070 layers on top of it have their own files."""

  STANDSTILL_MS = 12 * 0.03125 / 3.6     # opendbc carstate.py STANDSTILL_THRESHOLD (km/h) -> m/s

  def _run(self, b, rows, personality):
    """rows = [(ask, v_mps)], one per 100 Hz frame. Returns [(frame, dec, warn)] of every sent frame."""
    sent = []
    for f, (ask, v) in enumerate(rows):
      for s in b.update(_cc(ask), _CS(v_ego=v, cam=_cam(), standstill=v < self.STANDSTILL_MS, a_ego=0.0), f, personality):
        sent.append((f, fl._get_bits(s.dat, 8, 8), fl._get_bits(s.dat, 3, 2)))
    return sent

  @staticmethod
  def _stop_rows(hold_frames=600):
    """A 17c-shaped stop: braking at 20 km/h, decel to rest through the band, then LongControl's stopping ramp (-0.85 ->
    -2.0 at -1 m/s^3, the measured 17c shape) at standstill, then a long hold at -2.0."""
    rows = [(-1.0, 20.0 / 3.6)] * 100
    v = 20.0 / 3.6
    while v > 0.0:
      rows.append((-0.9, v))
      v = max(0.0, v - 0.9 * 0.01)
    ask = -0.85
    while ask > -2.0:
      rows.append((ask, 0.0))
      ask = max(-2.0, ask - 0.01)
    return rows + [(-2.0, 0.0)] * hold_frames

  def test_the_level_is_30_and_never_above_the_law_ceiling(self):
    self.assertEqual(30, fl.FCA11_STANDSTILL_HOLD_LSB)
    self.assertEqual(30, fl.fca11_standstill_hold_lsb())
    # an out-of-range edit can never become unsendable: the accessor clamps to the law's ceiling, which is below the panda gate
    prev = fl.FCA11_STANDSTILL_HOLD_LSB
    try:
      fl.FCA11_STANDSTILL_HOLD_LSB = 99
      self.assertEqual(30, fl.fca11_standstill_hold_lsb())
    finally:
      fl.FCA11_STANDSTILL_HOLD_LSB = prev

  def test_a_stop_ends_in_the_hold_at_every_personality(self):
    for p in (fl.PERSONALITY_RELAXED, fl.PERSONALITY_STANDARD, fl.PERSONALITY_AGGRESSIVE):
      for rows in (self._stop_rows(), [(-2.0, 0.0)] * 400):                 # a real stop; a cold ask at a standstill
        sent = self._run(fl.Fca11LongBrake(structs.CarParams(), _cp_sp()), rows, p)
        decs = [d for _, d, _ in sent]
        self.assertEqual({30}, set(decs[-100:]), p)
        self.assertTrue(all(w == 3 for _, _, w in sent), "every actuating frame keeps Warn 3")
        self.assertEqual(30, max(decs), p)
        self.assertLessEqual(max(c - a for a, c in zip([0] + decs, decs, strict=False)), fl.HYUNDAI_FCA11_LONG_RATE_STEP, p)

  def test_refused_frame_at_the_hold_restarts_the_ramp_and_climbs_back(self):
    """A panda refusal while holding at 30 drops our reference to 0 (0035): the next frame is RATE_STEP (accepted), and
    the ramp climbs back to the hold at +RATE_STEP - the higher hold adds no new desync mode."""
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    f = _open_episode(b, level=30, v_ego=0.0, standstill=True)
    b.observe_echo([(192, bytes([0, 30, 0, 0, 0, 0, 0, 0]))])
    decs = []
    f0 = f
    for f in range(f0, f0 + 20):
      decs += _decs(b.update(_cc(-2.0), _CS(v_ego=0.0, cam=_cam(), standstill=True), f))
    self.assertEqual([4, 8, 12, 16, 20, 24, 28, 30, 30, 30], decs)


def _cp_sp(fca11=True, pedal=True):
  """CarParamsSP double: gas interceptor + FCA11 braking, everything else at its default."""
  cp_sp = structs.CarParamsSP()
  cp_sp.fca11Brake = fca11
  cp_sp.enableGasInterceptor = pedal
  return cp_sp


def _cc(accel=0.0, engaged=True, long_active=True):
  cc = structs.CarControl()
  cc.enabled = engaged
  cc.longActive = long_active
  cc.actuators.accel = accel
  return cc


def _decs(sends):
  return [fl._get_bits(s.dat, 8, 8) for s in sends]


class Test18xGasWindow(unittest.TestCase):
  """100 ms of gas = 0 after the last actuating frame (the panda refuses gas inside BRAKE_THROTTLE_EXCL_US anyway, and the
  car layer used to hand it a non-zero frame that got stripped: 44/45 and 49/55 releases on 181/182)."""

  def _release_episode(self):
    """A hard ask, then none: [(frame, levels sent, episode open, pedal held)] and the first frame of the closed episode."""
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    seq = []
    for f in range(240):
      s = b.update(_cc(-2.0 if f < 80 else -0.1), _CS(v_ego=20.0, cam=_cam()), f)
      seq.append((f, _decs(s), b.episode_open, b.braking))
    return b, seq, next(f for f, _, eo, _ in seq if f > 80 and not eo)

  def test_constants_match_the_panda_window(self):
    self.assertAlmostEqual(fl.FCA11_GAS_WINDOW_HOLD_S, 0.10)
    self.assertEqual(fl.FCA11_GAS_WINDOW_HOLD_FRAMES, int(round(fl.FCA11_GAS_WINDOW_HOLD_S * 100)))
    self.assertEqual(fl.FCA11_GAS_WINDOW_HOLD_FRAMES, 10)

  def test_pedal_is_held_at_zero_for_exactly_100ms_after_the_last_actuating_frame(self):
    b, seq, rel = self._release_episode()
    by_frame = {f: br for f, _, _, br in seq}
    self.assertTrue(by_frame[rel - 1], "the frame before the release is the last actuating one")
    # ... and `braking` stays True through 10 frames = 100 ms, then drops.
    # The loop bound is the LITERAL 10, not FCA11_GAS_WINDOW_HOLD_FRAMES: looping over the constant is vacuous at 0
    # (gate review M3: `FCA11_GAS_WINDOW_HOLD_FRAMES = 0` left this test green).
    for k in range(10):
      self.assertTrue(by_frame[rel + k], f"gas must be 0 at frame {rel + k} (100 Hz: 10 frames = 100 ms)")
    self.assertFalse(by_frame[rel + 10], "the window must END after 100 ms (no stuck pedal inhibit)")
    self.assertFalse(b.braking)

  def test_the_gas_window_adds_no_brake_frame(self):
    """The whole point of doing it in `braking` rather than in the frame: the 0x38D stream is untouched. The passive close
    frame lands on the release frame itself and nothing of ours goes out during the window."""
    _, seq, rel = self._release_episode()
    self.assertEqual([0], seq[rel][1], "one passive hand-back on the release frame")
    self.assertEqual([], [d for f, d, _, _ in seq if f > rel and d], "no 0x38D of ours may follow the close frame")

  def test_a_rebrake_clears_the_window(self):
    """A new actuating frame re-arms the panda's window from that frame, so the guard restarts at the next release and can
    never hold the pedal through a live brake."""
    b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    f = _open_episode(b, level=8)
    b.update(_cc(-2.0), _CS(v_ego=20.0, **STALE), f)                       # one stale camera frame: the episode ends
    self.assertFalse(b.episode_open)
    self.assertEqual(10, b._gas_guard_left)
    f = _open_episode(b, start=f + 1)                                      # and the ask is still there
    self.assertEqual(0, b._gas_guard_left)
    self.assertTrue(b.braking)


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


def stop_and_hold_frames(cam_dat):
  """Run the law through _stop_and_hold_scenario with the given camera frame; returns [(frame, dat)] for every 0x38D sent."""
  b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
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
  the law sends carries exactly the camera's value (the camera is idle -> 0), across a full stop-and-hold.
  FORK.md row 143 is the reasoning (the TCU releases the clutch on the driver's pedal
  brake, not on 0x38D, and the FCA11 decel hold alone holds the car for 103.1 s). The PANDA window is untouched and
  is still pinned in opendbc/safety/tests/test_hyundai.py - a frame carrying the pair is accepted there even though
  this host can no longer build one."""

  CAM = _real_camera_frame(alive=3)

  def test_full_stop_and_hold_never_sets_stopreq_or_hba(self):
    cam_stop, cam_hba = fl._get_bits(self.CAM, 21, 1), fl._get_bits(self.CAM, 1, 2)
    sent = stop_and_hold_frames(self.CAM)
    held = [(f, d) for f, d in sent if f >= 400 and fl._get_bits(d, 8, 8) >= 7]
    # the scenario must actually reach the regime the removed lane fired in (standstill, >= 7 LSB), for seconds
    self.assertGreater(len(held), 200, "never held at a stop")
    self.assertTrue(any(fl._get_bits(d, 8, 8) == 0 for f, d in sent if f >= 950), "the launch closes the episode")
    for f, d in sent:
      self.assertEqual(cam_stop, fl._get_bits(d, 21, 1), f"FCA_StopReq @frame {f}")
      self.assertEqual(cam_hba, fl._get_bits(d, 1, 2), f"CF_VSM_HBACmd @frame {f}")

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
    sent = stop_and_hold_frames(_real_camera_frame(alive=3))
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

  def _law(self):
    return fl.Fca11LongBrake(structs.CarParams(), _cp_sp())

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
