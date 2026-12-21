# opendbc fork patch series (`openpilot/sunnypilot/fork/patches/`)

Applied in `LC_ALL=C` filename order on the pinned opendbc checkout by the build / CI. Numeric prefixes are
unique across this directory and `panda/`; a letter suffix (`0060a`, `0061a`, `0065a`) is legal and sorts after
its parent number. `check_patch_numbers.py` is the guard.

## Numbering map (code tags in the source -> files)

| number | file | content / code tag |
|---|---|---|
| 0001-0057, 0059 | `0001-fork-hyundai-shared-file-edits.patch` ... `0059-fork-hyundai-launch-ceiling-opening.patch` | the fork's original opendbc series on `c0e74738` (0059 = launch ceiling opening, SHIPPED OFF; **not** main's `0059-fork-hyundai-optional-telemetry-ignore-alive.patch`, which is a different patch) |
| 0004 | `panda/0004-panda-safety-rx-hook-before-fwd.patch` | panda safety RX-before-forward hook (panda submodule) |
| 0058 | `0058-fork-hyundai-fca11-fast-launch-release.patch` | fast FCA11 launch release; code tag 0058 (FORK row 158's code); = B8's 0058 |
| 0060 | `0060-fork-hyundai-pedal-map.patch` | measured positive-ask pedal map, switch `PEDAL_MAP_FIT_ENABLED`, shipped OFF; = B8's 0060 |
| 0060a | `0060a-fork-hyundai-pedal-map-runtime-enable.patch` | runtime enable for 0060 via `/data/pedal_map_on`; = B8's 0060a; `PedalMapRuntimeEnable` is the base class 0075 subclasses |
| 0060b | `0060b-fork-hyundai-pedal-map-hold-clamp-below-blend.patch` | keep the fitted-hold clamp below the blend when 0060 is ON; = B8's 0060b |
| 0061a | `0061a-fork-hyundai-fca11-l5-latch.patch` | L5 latch (rows 192/193/195): braking-unavailable engagement interlock, reason code, proof-heal; the code tag **L5** names this file. Suffix only: 0061 is B8-only |
| 0063 | `0063-fork-hyundai-cruise-delivery-map.patch` | cruise delivery map (row 197); switch file `/data/cruise_delivery_map`; code tag 0063 = file number |
| 0070 | `0070-fork-hyundai-fca11-engage-standstill-floor.patch` | engage-at-standstill hold floor (row 196); code tag 0070 = file number |
| 0074 | `0074-fork-hyundai-fca11-f3v2-driver-throttle.patch` | F3 v2 driver-throttle overlap + A1 (row 202); switch file `/data/fca11_driver_throttle`; code tag 0074 = file number |
| 0075 | `0075-fork-hyundai-launch-lag-bypass.patch` | launch rise-lag bypass (row 173; `/data/launch_lag_bypass_on`); 919 added lines equal B8's 0062 |
| 0076 | `0076-fork-hyundai-launch-style.patch` | launch style car half (row 203; `/data/launch_style_on`) |
| 0077 | `0077-fork-hyundai-retire-fca11-shadow-mode.patch` | RETIRE patch: removes the FCA11 Shadow mode (row 72, code tag 0045) and the idle records only it wrote (row 90); lands with its superproject half |

## Never reuse (B8-only / retired / reserved)

- **0061**, **0062**, 0064, 0065, 0065a, 0066, 0068, 0069: B8 (`sync1-2026-12-07` series) only. 0064-0069 are the
  reviewed safety port set (S4); 0061/0062 are never reused (0062's text = 0075).
- 0078, 0079: reserved for the D3-gated RETIRE patches (0059+0060*, StrongHold writer); 0081: the row-173 standalone
  file input folded into launch style. All three are prepared on `lane/sync-cons-s2-d3`, not in this series.
- 0080: reserved for main's `0059-fork-hyundai-optional-telemetry-ignore-alive.patch` if D6 carries it.
- Numbers are scanned on every ref and worktree on the box before a new file is added (`LC_ALL=C` order matters).
