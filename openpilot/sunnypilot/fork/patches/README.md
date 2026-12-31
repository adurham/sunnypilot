# opendbc fork patch series (`openpilot/sunnypilot/fork/patches/`)

Applied in `LC_ALL=C` filename order on the pinned opendbc checkout (`git ls-tree HEAD opendbc_repo`, currently
`9f06a39973`) by the build / CI. Every file applies with plain `git apply` and with `patch -p1 --fuzz=0`, without offsets.
Numeric prefixes are unique across this directory and `panda/`; a letter suffix (`0058a`, `0060a`, `0061a`, `0065a`) is legal and
sorts after its parent number. `check_patch_numbers.py` is the guard.

The gitlink stays on upstream's commit. Never pin a branch that already carries the series: the build would apply it twice.

## Numbering map (code tags in the source -> files)

| number | file | content / code tag |
|---|---|---|
| 0001-0057, 0059 | `0001-fork-hyundai-shared-file-edits.patch` ... `0059-fork-hyundai-launch-ceiling-opening.patch` | the fork's original opendbc series (0059 = launch ceiling opening, SHIPPED OFF; **not** main's `0059-fork-hyundai-optional-telemetry-ignore-alive.patch`, which is a different patch) |
| 0004 | `panda/0004-panda-safety-rx-hook-before-fwd.patch` | panda safety RX-before-forward hook (panda submodule) |
| 0058 | `0058-fork-hyundai-fca11-fast-launch-release.patch` | fast FCA11 launch release; code tag 0058 (FORK row 158's code) |
| 0058a | `0058a-fork-hyundai-fast-launch-release-tests.patch` | tests only: 0058's own tests run again, and the launch scenarios recorded before 0058 are checked frame by frame |
| 0060 | `0060-fork-hyundai-pedal-map.patch` | measured positive-ask pedal map, switch `PEDAL_MAP_FIT_ENABLED`, shipped OFF |
| 0060a | `0060a-fork-hyundai-pedal-map-runtime-enable.patch` | runtime enable for 0060 via `/data/pedal_map_on`; `PedalMapRuntimeEnable` is the base class 0075 subclasses |
| 0060b | `0060b-fork-hyundai-pedal-map-hold-clamp-below-blend.patch` | keep the fitted-hold clamp below the blend when 0060 is ON |
| 0061a | `0061a-fork-hyundai-fca11-l5-latch.patch` | L5 latch (rows 192/193/195): braking-unavailable engagement interlock, reason code, proof-heal; the code tag **L5** names this file. Suffix only: 0061 was December's |
| 0063 | `0063-fork-hyundai-cruise-delivery-map.patch` | cruise delivery map (row 197); switch file `/data/cruise_delivery_map`; code tag 0063 = file number |
| 0064 | `0064-fork-hyundai-safety-dual-computation-port.patch` | row 187: the fork's safety state inside upstream's engine, which computes every safety decision twice and compares |
| 0065, 0065a | `0065-fork-hyundai-fault-reaction-2star.patch`, `0065a-fork-hyundai-2star-copies-tx-frozen-while-latched.patch` | row 187: what the panda does when the two copies disagree (stop at once, back to the stock car). Work only together with `panda/0067` |
| 0066 | `0066-fork-hyundai-safety-tests-s2b4-dispositions.patch` | row 187: safety tests only |
| 0068, 0069 | `0068-fork-hyundai-mads-backstop-b6-semantics.patch`, `0069-fork-hyundai-mads-e6t-lag-only-b6-semantics.patch` | row 187: the car's old rules for when the panda drops steering permission. **Undone by 0094** |
| 0067 | `panda/0067-panda-safety-fault-silent-and-take-pending.patch` | row 187: panda half of 0065 (panda submodule) |
| 0070 | `0070-fork-hyundai-fca11-engage-standstill-floor.patch` | engage-at-standstill hold floor (row 196); code tag 0070 = file number |
| 0074 | `0074-fork-hyundai-fca11-f3v2-driver-throttle.patch` | F3 v2 driver-throttle overlap + A1 (row 202); switch file `/data/fca11_driver_throttle`; code tag 0074 = file number |
| 0075 | `0075-fork-hyundai-launch-lag-bypass.patch` | launch rise-lag bypass (row 173; its switch file went with 0100) |
| 0076 | `0076-fork-hyundai-launch-style.patch` | launch style car half (row 203; its switch file went with 0100) |
| 0077 | `0077-fork-hyundai-retire-fca11-shadow-mode.patch` | RETIRE patch: removes the FCA11 Shadow mode (row 72, code tag 0045) and the idle records only it wrote (row 90); lands with its superproject half |
| 0078 | `0078-fork-hyundai-retire-launch-ceiling-and-pedal-map.patch` | RETIRE patch: removes 0059, 0060, 0060a, 0060b (row 206) |
| 0082 | `0082-fork-hyundai-fca11-stop-firmup.patch` | stop firm-up: a firm level before the wheels stop (row 210); switch file `/data/fca11_stop_firmup`; code tag 0082 = file number |
| 0083 | `0083-fork-hyundai-fca11-no-throttle-without-brakes.patch` | the pedal is at 0 while the lever (driver cut) or the divergence latch holds the brakes off (row 214); lands with its superproject half; code tag 0083 = file number |
| 0085 | `0085-fork-hyundai-retire-driver-throttle-brake.patch` | RETIRE patch: removes 0074 (row 202) |
| 0086 | `0086-fork-hyundai-retire-cruise-delivery-map.patch` | RETIRE patch: removes 0063 (row 197) |
| 0087 | `0087-fork-hyundai-retire-fca11-calibration-mode.patch` | RETIRE patch: removes the calibration mode and wheel consent (rows 55, 58, 59, 61, 77) |
| 0088 | `0088-fork-hyundai-retire-driver-marks.patch` | RETIRE patch: removes the driver marks (rows 98, 115) |
| 0089 | `0089-fork-hyundai-retire-fca11-jsonl-logs.patch` | RETIRE patch: removes the FCA11 jsonl logs and the clutch channel (rows 72, 80, 90, 128) |
| 0090 | `0090-fork-hyundai-retire-dead-brake-laws.patch` | RETIRE patch: one brake law, the continuous one; removes the laws before it and the two CarParamsSP switches (row 216); lands with its superproject half |
| 0091 | `0091-fork-hyundai-fca11-safety-tests-on-remapped-pedal.patch` | tests only: the FCA11-long safety class also runs on the car's pedal ids 0x700/0x701 (row 217) |
| 0092 | `0092-fork-hyundai-retire-panda-test-modes.patch` | SAFETY C, RETIRE patch: removes the bench test modes, safety-param bits 64 / 128 / 512 (rows 13, 19, 25, 28, 35, 38, 218) |
| 0093 | `0093-fork-hyundai-retire-fca11-stop-hold-window.patch` | SAFETY C, RETIRE patch: removes the stop-hold window of 0033 / 0036; HBACmd, StopReq and BeltCmd are always refused (rows 129, 146, 218) |
| 0094 | `0094-fork-hyundai-mads-upstream-semantics.patch` | SAFETY C: undoes 0068 and 0069, the steering permission follows upstream's text again (row 218) |
| 0095 | `0095-fork-hyundai-panda-pedal-sensor-freshness.patch` | SAFETY C: braking needs a fresh pedal-sensor frame, not only EMS16 (row 218); code tag 0095 = file number |
| 0096 | `0096-fork-hyundai-panda-off-press-stays-off.patch` | SAFETY C: a pause press made while engaged stays off until the next resume (row 218); code tag 0096 = file number |
| 0097 | `0097-fork-hyundai-panda-boot-steering-ramp-clock-gas-tracks.patch` | SAFETY C: no steering permission at boot, a clock on the brake ramp, both gas tracks gated (row 218); code tag 0097 = file number |
| 0098 | `0098-fork-hyundai-panda-followup.patch` | SAFETY C + car layer follow-up to 0095-0097: ramp debt cleared on rx, pause tracker resets off_frames on a resume grant (row 218); code tag 0098 = file number |
| 0100 | `0100-fork-hyundai-launch-by-personality.patch` | FOLD patch: the launch ramp (0039), fast release (0058), lag bypass (0075) and launch ceiling (0076) are one table by personality; no switch files, no code switch (row 225); lands with its superproject half |
| 0101 | `0101-fork-hyundai-panda-no-throttle-without-brakes.patch` | SAFETY C: panda refuses non-zero GAS_COMMAND while the FCA11 driver cut or pedal-fault cut holds our brakes off (review H1 panda backstop); row 218 |
| 0102 | `0102-fork-hyundai-safety-baseline-flag-16384-coverage.patch` | SAFETY C: move the remapped-pedal safety flag 32→16384 (upstream owns 32; 64 is next), fix the test_hyundai abstract import and cover the 55 missing branches to 100% line+branch; keeps fail-closed TX mismatch; **firmware build + reflash** |
| 0103 | `0103-fork-hyundai-hu-link-lca11-tx-allowlist.patch` | SAFETY C: add `{0x58b, 0, 8, .check_relay = false}` (LCA11 bus 0, head-unit link carrier, 3 spare bits byte7[7:5]; ESC-safe) to `HYUNDAI_FCA11_LONG_REMAPPED_TX_MSGS` in `opendbc/safety/modes/hyundai.h` and `[0x58b, 0]` to the remapped safety test's `TX_MSGS` (row 149); **firmware build + reflash** |

**0092-0098 change the panda's safety code: one firmware build, one reflash.** They were cut in this order and tested as a set, so take all
seven or none.

## Never reuse (taken elsewhere / retired / reserved)

- **0061**, **0062**: December's series only (`wsSTOP/upstream-sync-2026-12-07/s4/series-r6`). 0061 = creep no-drop floor, not
  carried; 0062's text is 0075 here.
- 0084: the optional panda half of 0083, not landed (`fork-review-opus56/OPTIONAL-0084-*.patch`). It was cut before 0092-0097: to land it,
  re-cut it on top of them under a new number.
- 0079, 0081: the RETIRE patches for the StrongHold writer and for row 173's own switch file. They wait
  on `lane/sync-cons-s2-d3` until the launch-style drives are scored.
- 0080: main's `0059-fork-hyundai-optional-telemetry-ignore-alive.patch`. **Not carried:** with it the car layer no longer
  notices when one of five messages disappears from the bus.
- Numbers are scanned on every ref and worktree on the box before a new file is added (`LC_ALL=C` order matters).

## Moving to a new opendbc pin

Merge each patch against its own exact pre-image, in order, and regenerate only the files whose context moved. Then:
apply all files to a fresh copy of the pin, compare the result with the merge, build libsafety, run every
`opendbc/safety/tests` file and the car tests, and check fork code for names upstream renamed (a clean text merge cannot
show those).
