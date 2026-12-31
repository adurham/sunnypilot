# Fork settings — one table, one model (2026-11-10)

## Ten-line summary

1. The Hyundai page now has **one master choice**: Stock, Comma pedal, or Pedal + FCA11.
2. Everything else is a modifier on that choice, grouped under Longitudinal, Following and stopping,
   FCA11 braking, and Pedal.
3. The old pedal and FCA11-braking switches are gone from the page; the car still reads the same
   internal keys, so nothing about the wire changes.
4. Pedal + FCA11 has **one brake law** (2026-12-29, opendbc patch 0090, FORK.md row 216). The two rows that used to
   pick one, "Smooth FCA11 Braking" and "Smooth Brake Release", are gone.
5. Migration is one write: your stored pedal=1 / brake=1 becomes mode 2, so the first ignition after
   the update behaves exactly as before.
6. No default changed. The two rail switches `AdaptiveFollowDistance` and `NoCloseOnLead` were
   already default **ON**; the brief's "all fork keys default OFF" was wrong.
7. Every row now says in one plain sentence what it does to the car; no patch numbers, no LSB or
   capnp jargon.
8. A row whose path is not selected is greyed, not silently live; every car-value row is offroad
   only.
9. There is no experimental section any more: the stop-hold clutch was retired 2026-11-10 and the
   Shadow diagnostic 2026-12-21 (its V3 law is the law the car runs; FORK.md row 72).
10. All 184 params on build `744a2de4` are registered, and every fork key has a reader; there are
    no dead keys and no orphan device keys. Tests, reachability and capnp parity are green; the
    same 8 environment failures as base.

This is the place to look up a fork key. The header keeps the registration
(type/default/flags) and a pointer here; its inline comments are local notes, not the reference.

sunnylink's `saveParams` refuses every fork key that changes how the car drives (`BLOCKED_PARAMS` in `sunnylinkd.py`, FORK.md row 217).
A new one has to be added there; `test_sunnylinkd.py` fails until it is, if it is named `Hyundai*` or `Jetlink*` or is a fork module's
`PARAM`. Restoring a sunnylink backup still writes them, parked only.

Scope: every fork-owned key the Hyundai vehicle page can show or the car stores, plus the three
longitudinal rail switches that share that page, and `SpeedLimitSoftCap` (Cruise > Speed Limit). (`OffloadMode` is gone: the Mac offload path was dropped 2026-12-21,
FORK.md row 56.)

## The model

`HyundaiLongitudinalMode` (INT, default **0**) owns the two master switches that used to be eleven
peer booleans' prerequisites:

| mode | label | pedal (`HyundaiGasInterceptor`) | FCA11 braking (`HyundaiFca11Brake`) |
|---|---|---|---|
| 0 | Stock | 0 | 0 |
| 1 | Comma pedal | 1 | 0 |
| 2 | Pedal + FCA11 | 1 | 1 |

Everything else is a **modifier** on the selected path. `HyundaiGasInterceptorIDSet` stays a safety
selector with **no row**: it is what refuses to command a pedal the car cannot hear.

### Mapping from today's keys

| today | after 2026-11-10 | why |
|---|---|---|
| `HyundaiGasInterceptor` | folded into `HyundaiLongitudinalMode` (modes 1/2); legacy key still fed to the car layer | one master selector instead of a hidden prerequisite |
| `HyundaiFca11Brake` | folded into `HyundaiLongitudinalMode` (mode 2); legacy key still fed | same |
| `HyundaiFca11Shaping` (before: `HyundaiFca11AffineGain`), `HyundaiFca11DynamicBrakes` | removed 2026-12-29 (patch 0090): no row, no reader; a stored value is inert | there is one brake law, nothing left to pick |
| `HyundaiFca11Shadow` | removed 2026-12-21 (patch 0077); a stored value is inert | V3 became the law the car runs, nothing left to compare |
| `HyundaiFca11StopHoldClutch` | removed 2026-11-10 (patch 0046): no key, no row; a stored value is inert | never proven on the car |
| `HyundaiPedalDeliveryLaw` | Pedal group switch | genuine pedal modifier |
| `HyundaiGasRiseLag` | Pedal group switch | genuine pedal modifier |
| `DriveModePersonality` | Longitudinal group switch (live, no restart) | genuine live modifier |
| `HyundaiLongitudinalTuning` | "Stock Acceleration Tuning", listed only in Stock mode | inert while the pedal is on; dead as configured on this car |
| `AdaptiveFollowDistance` | "Following and stopping" group switch | longitudinal rail, not Hyundai-specific |
| `NoCloseOnLead` | "Following and stopping" group switch | same |
| `StopApproachCommit` | "Following and stopping" group switch | same |

### Upstream settings that carry a fork behaviour (2026-12-29, FORK.md rows 225 and 226)

These have no fork key and no row on the Hyundai page. Each is a setting openpilot or sunnypilot already has; the fork adds what it does on
this car.

| setting | this car | what the fork adds to it | to be without it |
|---|---|---|---|
| `LongitudinalPersonality` (the drive mode picks it, `DriveModePersonality`) | standard in NORMAL | the launch: ramp, brake release, take-off curve, pedal ceiling (rows 65, 158, 173, 203). Relaxed and aggressive have the same ramp and release, and upstream's take-off | any other personality or drive mode |
| `CustomAccIncrementsEnabled` + `CustomAccShortPressIncrement` | on, 5 mph | with a short press above 1 the car eases into the set speed: a gentle climb to it (after a press, an engage or a car ahead leaving), a coast down one step (rows 29, 182) | short press 1, or the increments off |
| `SpeedLimitOffsetType` + `SpeedLimitValueOffset`, `SpeedLimitPolicy` | fixed, 5 mph, to be 10 with the soft speed cap; the car's sign first, then the map | the soft speed cap is the limit they give (`SpeedLimitSoftCap`, row 230). After a settings reset: fixed, 10 (the fork's default since 2026-12-30, upstream none) | `SpeedLimitSoftCap` off |
| `LaneTurnDesire` + `LaneTurnValue` | on, 20 mph | the turn request waits until the car drives and plans no stop (row 168) | `LaneTurnDesire` off: no turn request at all |
| Models > Big Model (`ModelManager_ActiveBundleChestnut`) | "On the phone", taken over from `JetlinkLink` = 2 at the first start | that entry: the large model runs on an iPhone on the AUX port, the small one drives until it takes over (rows 148, 226). `JetlinkLink` follows the pick; a value set by hand lasts a second | any other big model, or Default |
| none: upstream's `StopHold` | always on | a held stop is released on a real launch only, and with a blinker on only on the driver's gas (rows 133, 160, 167) | - |

### Switch files on `/data`

A file that is there or not, read at start. No page shows them, `sunnylink` cannot write them, and a settings reset leaves them alone.

| file | this car | what it does |
|---|---|---|
| `nolead_stop_hold_on` | present | no-lead stop hold (row 212); goes into the standstill hold or out of the tree after 3 more scored drives |
| `lateral_own_pid_on` | present | the jerk-aware steering controller runs on upstream's fixed gains (row 209) |
| `fca11_stop_firmup` | `16` | stop firm-up level (row 210) |
| `fca11_engage_hold_off` | absent | turns the engage hold floor OFF (row 196) |
| `jetlink_fallback_gate_off` | absent | turns the fallback gate OFF (row 231): after a hand-back the phone's model waits for 25 s, then 60, without one late answer, and tries are up to a minute apart, as before 2026-12-31 |
| `lead_forecast_on` | absent | lead forecast (row 180) |
| `launch_style_on`, `gas_trim_off` | present | nothing any more; can be deleted |
| `launch_lag_bypass_on`, `rollin_hold_off`, `blinker_hold_off`, `turn_gate_off` | absent | nothing any more (gone 2026-12-29, row 225) |
| `jetlink_bumpless_on`, `jetlink_ethernet_drive_on`, `jetlink_shadow_engaged_on` | absent | nothing any more (gone 2026-12-29, row 226) |

### Migration (nothing silently changes a default)

`openpilot/sunnypilot/fork/hyundai_settings.py` is the shim and the single source of truth behind
`initialize_params()`.

* `HyundaiLongitudinalMode` is written **once** when it is absent and either legacy key exists:
  `(pedal, brake)` → `(0,0)=Stock`, `(1,0)=Pedal`, `(1,1)=Pedal+FCA11`. The owner's car
  (`pedal=1, brake=1`) migrates to mode 2, so the first ignition after the deploy behaves exactly
  as before. A fresh device has neither legacy key and keeps mode 0, which is the old default pair
  `(0,0)`. `(0,1)` is the old inert combination (braking without the pedal never actuated
  anything) and maps to Stock, with the legacy brake value left untouched and readable.
* The mode is never overwritten once present. Once it exists it is **authoritative**;
  this is the one deliberate semantic change, named here rather than hidden: a later external write
  of a legacy key (an old backup restore, an SSH set) no longer re-enables a path the owner did not
  select. The legacy keys stay registered and readable for at least one release, so a rollback to a
  pre-0046 build still finds the values it wrote.
* The car layer still receives `HyundaiGasInterceptor` and `HyundaiFca11Brake` in `params_list`;
  the values are the resolved model. That is why this
  consolidation needs **no opendbc, panda, capnp, or firmware change**, and why the wire is
  byte-identical for the same resolved state.

## Inventory (every key accounted for)

Read sites are the deployed build `744a2de4` (`dev`, 2026-11-07) for `opendbc/...` paths; superproject line numbers are this branch (the model moved in 2026-11-10). The superproject feed is `openpilot/sunnypilot/selfdrive/car/interfaces.py::initialize_params`;
`opendbc/...` means `opendbc_repo/opendbc/...` in the prebuilt tree.

| key | type / default | new UI | production reader(s) | what it changes on the car | takes effect | inert when | status |
|---|---|---|---|---|---|---|---|
| `HyundaiLongitudinalMode` | INT `"0"` | Longitudinal Mode (Stock / Comma pedal / Pedal + FCA11) | `fork/hyundai_settings.py:101` (`resolve_mode`) → `initialize_params:115` | selects the pedal/FCA11 pair below; no direct car-layer reader | next ignition | never | **new master** |
| `HyundaiGasInterceptor` | BOOL `"0"` | no row (legacy, still fed) | `initialize_params:149`; `opendbc/sunnypilot/car/interfaces.py:133` | arms the whole comma-pedal stack: `enableGasInterceptor`, op long, `pcmCruise=False`, `minEnableSpeed=-1`, `GAS_INTERCEPTOR` safety bit | next ignition | mode 0 (fed value); a stale libparams leaves it off | legacy of mode 1/2 |
| `HyundaiGasInterceptorIDSet` | STRING `"auto"` | no row | `initialize_params:154`; `opendbc/sunnypilot/car/interfaces.py:136` | pedal CAN dialect: `auto` / `standard` (0x200/0x201) / `remapped` (0x700/0x701); a forced dialect not seen leaves the feature off | next ignition | pedal not armed | safety selector; on this car the only live value is `auto`→remapped |
| `HyundaiFca11Brake` | BOOL `"0"` | no row (legacy, still fed) | `initialize_params:160`; `opendbc/sunnypilot/car/interfaces.py:167` | arms the FCA11 brake stack: `CP_SP.fca11Brake`, `FCA11_LONG` safety bit 256 | next ignition | mode ≠ 2 (fed value) | legacy of mode 2 |
| `HyundaiFca11Shaping`, `HyundaiFca11AffineGain`, `HyundaiFca11DynamicBrakes` | BOOL `"0"` | no row | none (retired 2026-12-29, patch 0090; the logs keep `CarParamsSP.fca11AffineGain @7` and `fca11DynamicBrakes @10` as unused fields) | was: picked the FCA11 brake law | never | always | retired; registered for ONE more release so a rollback still finds the stored 1, then delete |
| `HyundaiFca11StandstillClamp` | BOOL `"0"` | Firm Hold At Stops (test setting) | `initialize_params:196`; `opendbc/sunnypilot/car/interfaces.py:232`; `fca11_long.py::_ss_watch` / `_ss_clamp_step` (patch 0056) | at a stop (CarState.standstill and vEgo <= 0.08 m/s) the stopped-car hold reaches its 30 steps at the panda's +4 per sent frame (~0.12 s) instead of the 2 m/s³ slew (~0.7 s); a floor on the wire only, it never lowers today's level, never exceeds 30, never acts while moving, under a driver pedal or once the planner asks to move; OFF = today's law byte for byte | next ignition | mode ≠ 2 | test setting for the on-car A/B (FORK row 154); not validated |
| `HyundaiFca11StrongHold` | INT `"0"` | Stronger Hold At Stops (test setting): Off / On / Parked test | `initialize_params` (after the clamp feed); `opendbc/sunnypilot/car/interfaces.py` (after the clamp writer); `fca11_long.py::_sh_watch` / `_sh_step` (patch 0057) | 1 On: at a REAL standstill (CarState.standstill and vEgo <= 0.08 m/s), once the law itself holds its 30 steps, the planner still asks to stay stopped (ask <= -1.0 m/s²), no pedal, gear D and the ESC acknowledges (FCA_ACK), the request rises 30 -> 32 -> 34 -> 36 -> 38 -> 40 at +2 per sent frame (half the panda's +4, so one lost frame cannot get the next one refused) and holds 40; a floor on the wire only, it never lowers today's level, never rises while moving; once raised it steps aside on a launch request, an eased ask (> -1.0 m/s²), a pedal, a veto or >= 0.5 m/s (before it has risen, an eased ask only holds it off while it lasts: a one-frame eased ask does not stop it rising on the next frame), and an FCA_ACK drop while raised turns it off for the rest of the ignition. 2 Parked test: one staircase 32/36/40/44/46 (8 s each, climbed at the same +2) per ignition, parked, aborted on any motion > 0.05 m/s, ESC standstill / FCA_ACK loss or an FCA11 alert, never after the car was driven > 2 m/s that ignition. 0 = today's law byte for byte | next ignition | mode ≠ 2 | test setting (FORK row 155); the ESC's response above 30 is UNMEASURED - run the parked test first |
| `HyundaiFca11StopHoldClutch` | not registered | no row | none (retired 2026-11-10, patch 0046; the logs keep `CarParamsSP.fca11StopHoldClutch @11` as an unused field) | was: `CF_VSM_HBACmd=1 + FCA_StopReq=1` on the 0x38D frame during a standstill hold | never | always | retired; it had 0 candidate frames on the 2026-11-09 drives |
| `HyundaiPedalDeliveryLaw` | BOOL `"0"` | Light Braking Response | `initialize_params:197`; `opendbc/sunnypilot/car/interfaces.py:204`; `gas_interceptor.py:735` | measured-inverse pedal law for light negative asks + one-sided ask filter; NORMAL drive mode only | next ignition | pedal not armed | genuine modifier |
| `HyundaiGasRiseLag` | BOOL `"0"` | Smooth Gas Application | `initialize_params:203`; `opendbc/sunnypilot/car/interfaces.py:214`; `gas_interceptor.py:738` | rise-only first-order lag (τ 0.45 s) on the accel ask; falls pass through | next ignition | pedal not armed | genuine modifier |
| `DriveModePersonality` | BOOL `"0"` | Drive Mode Personality | `fork/drive_mode_personality.py:37`; `selfdrived.py:150,292,676` | ECO→relaxed, NORMAL→standard, SPORT→aggressive; N/N-Custom blocks openpilot longitudinal; lateral untouched | **live** (selfdrived params thread, 0.1 s) | never | genuine live switch |
| `HyundaiLongitudinalTuning` | INT `"0"` | Stock Acceleration Tuning (Stock only) | `initialize_params:121` → `opendbc/sunnypilot/car/interfaces.py:253` | `CP.longitudinalActuatorDelay` via the tuning config; the tuned accel is published but never sent on a pedal car | next ignition | pedal armed (`scc_long` False; this car's DEFAULT delay is already 0.50 s) | **dead as configured** on this car; not dead code |
| `AdaptiveFollowDistance` | BOOL **`"1"`** | Single Follow Gap | `fork/adaptive_follow.py:38,143`; planner `:38` | one continuous follow gap for every personality (1.45 s town → ~1.19 s at 72 mph) | next ignition / planner start | never | genuine rail switch; **default is 1, not 0** |
| `NoCloseOnLead` | BOOL **`"1"`** | Don't Speed Up To A Lead | `fork/no_close.py`; planner `:181,422` | no throttle toward a lead at or inside a 1.5 s gap, at most a gentle 0.4 m/s² further back (FORK.md row 229); only removes acceleration | next ignition / planner start | never | genuine rail switch; **default is 1, not 0** |
| `SpeedLimitSoftCap` | BOOL **`"1"`** | Cruise > Speed Limit: Soft Speed Cap | `fork/soft_speed_cap.py`; `LongitudinalPlannerSP.update_targets` and the end of `LongitudinalPlanner.update` | nothing in the drive goes for more than the set speed or the posted limit plus the Speed Limit Offset, whichever is lower (FORK.md row 230); only ever lowers | **live**, within 3 s | no limit posted. Not with Speed Limit set to Off: it has no other switch | owner feature 2026-12-30; needs a `libparams_c.so` that knows the key |
| `StopApproachCommit` | BOOL `"0"` | Commit To The Stop | `fork/stop_commit.py:64,205`; planner `:135` | deepens the final e2e candidate toward the model's own stop point; only ever deepens | next ignition / planner start | never | genuine rail switch; ON on the car |

### Does anything actually read it? Any dead keys?

**No fork key is dead by accident.** Every row above has at least one production reader and every reader is
wired to a registered key, except the three retired brake-law switches, which wait out one release. The nuances:

* `HyundaiLongitudinalTuning` is **dead as configured on this car**: the CAN wire is byte-identical
  for 0/1/2 (the tuned accel is published, not sent, because `scc_long` is False with the pedal),
  and this car's DEFAULT tuning delay is already the 0.50 s the interceptor sets. It is not dead
  code and stays for other Hyundai cars; the new page lists it only in Stock mode.
* `HyundaiGasInterceptorIDSet` has exactly one live value on this car (`auto` → remapped); forcing
  `standard` is a kill switch, because 0x201 was never in the fingerprint. It is a safety guard,
  not a feature, so it keeps no row.
* `HyundaiFca11StopHoldClutch` (retired 2026-11-10) was implemented and wired but unreachable on the two recorded drives:
  the lane needs a standstill where the camera is not braking **and** a negative ask at v≈0; the
  census found 152 / 45 such ticks and all had a positive ask.

### Device vs. build (`744a2de4`)

`GATE-C-2026-11-10-INITDATA-PARAMS.txt` (both 2026-11-09 routes) reports
`gitCommit=744a2de46c5e6bb025ad021deaa5ed1c3edc8bee`, `gitBranch=dev`:
**all 184 initData keys are registered in that build's `params_keys.h`; 0 device keys are
unregistered, and 0 fork keys are absent from the device.** `HyundaiGasRiseLag=1` is present (it
was absent from the 2026-11-06 snapshot). The 2026-11-06 "`HyundaiFca11DynamicBrakes` does not
resolve" note was a **stale local checkout**, not a device orphan: the source checkout's
`opendbc` submodule at `f95f996f` does not contain the fork's FCA11 modules; the deployed prebuilt
tree does. `AdaptiveFollowDistance` and `NoCloseOnLead` are both **1** on the car; the task brief's
"all fork keys default OFF" is wrong for those two.

## UI

The page is grouped, top to bottom:

1. **Longitudinal** — mode selector; Drive Mode Personality; Stock Acceleration Tuning (Stock only).
2. **Following and stopping** — Single Follow Gap; Don't Speed Up To A Lead; Commit To The Stop.
3. **FCA11 braking** — Firm Hold At Stops; Stronger Hold At Stops.
4. **Pedal** — Light Braking Response; Smooth Gas Application.

Each row has one plain-English sentence (no patch numbers, no LSB/capnp/`scc_long` jargon). Rows
whose path is not selected stay listed but **greyed** (`set_enabled(False)`) with a sentence saying
what they need; every row that writes a car value is offroad-only. The owner's test — read the page and know what each switch does to
the car — is the acceptance test for this section.

## Verification

| check | result |
|---|---|
| `check_param_reachability.py --tree . --opendbc <patched opendbc>` | rc=0; 14 fork-owned keys used, 0 unregistered; 13 `CarParamsSP` fields read, 0 unwritten; 0 feed gaps |
| `check_capnp_parity.py` against the patched opendbc (`structs.py` with 13/22/7 fields) | rc=0; all fields present in `custom.capnp` |
| compiled `libparams_c.so` rebuilt from the new `params_keys.h` | `Params().check_key("HyundaiLongitudinalMode")` and `...("HyundaiFca11Shaping")` accept, defaults 0/False |
| `test_hyundai_settings.py` + `test_fca11_settings.py` | 33 passed (migration, precedence, feed parity, row rules, wiring) |
| remaining fork suites (acados-dependent files excluded: no `acados_ocp_solver_pyx` in the source checkout) | 8 failed / 548 passed — **the same 8 failing names as the base run** (base: 8 failed / 556 passed; the −8 passed is the retired pre-0046 page suite, replaced by 33 new tests). All 8 are `ModuleNotFoundError: acados_ocp_solver_pyx`: `test_cruise_prefs.py::TestConsumersInert` (2), `test_no_close.py::TestWiring::test_applied_after_candidate_min` (1), `test_scc.py` `TestUpstreamHooks::test_planner_uses_fork_scc` + `TestEndToEndPlanner` (4) (5). |

No deploy, no flash, no param write on the car, no default change, no driving decision.
