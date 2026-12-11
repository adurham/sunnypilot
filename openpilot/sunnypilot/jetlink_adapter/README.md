# Jetlink on this fork

Runs the comma large driving model on an iPhone (or Mac/Jetson) over the comma's AUX USB-C port, with the small
model as the always-on fallback. Phase 1 wiring: manager (`jetlinkd` owner), modeld + modeld_v2 (join/attach),
selfdrived (swap events), hardwared (power-off + alert). No UI and no model-manager integration yet: the iPhone app
picks the model.

**Default off.** `JetlinkLink` (INT, default 0) is the setting: 0 off, 1 USB host (Jetson/PC/Mac), 2 iOS. With it
at 0 every hook answers as if jetlink did not exist (`tests/test_default_off.py`). Two things still run with the
link off, by jetlink's design: hardwared binds the shutdown/alert hooks (fail-open: a jetlink failure never blocks
a power-off), and the launch script's boot hook is skipped unless the param file is non-zero.

Pins: `jetlink_repo` (adurham/jetlink, fork of zoompilot/jetlink) vendored at `befc4f1`
(`jetlink/ethernet-on-car-2026-12-10`, jetlink/ tree `ba07463c`: `8e1baf8` + `8114c04` the iPhone's cable on a USB
Ethernet adapter + `0b41c38` Ethernet R0, the phone's big model in SHADOW over Ethernet unless
`/data/jetlink_ethernet_drive_on` exists (`FORK.md` row 188) + `befc4f1` tests only); `8e1baf8` is
(`lane/handback-2026-12-04`: `6745da6` + `aff4780` the bumpless hand-back, off unless `/data/jetlink_bumpless_on`
exists, + `8e1baf8` the link-timeout diagnostics, logging only); `6745da6` is
(`lane/marks-car-2026-12-02`: Jetlink `809da38`, the car's warm hand-back lineage, + the thumbs-marks
port + the Opus delta-sign-off fixes K1–K4), API 4. The warm hand-back (`FORK.md` row 156) is kept: the
vendored interface still declares
the optional `warm_handback`, and the adapter still answers True. Adapter derived from zoompilot's
(MIT, Zeph Leggett).

## Test (nothing here touches the car until it is deployed and the param is written)

Offline, on the workstation (stdlib + the repo venv): `pytest openpilot/sunnypilot/jetlink_adapter`.

On the car (needs the owner's go-ahead for the deploy and the param write), iPhone on iOS 26.1+ running the
Jetlink app built from jetlink v0.9.0, a USB 3 cable in the **AUX** port (never OBD-C), the comma on its own
power port:

1. Offroad: set `JetlinkLink` to 2 (`params.put("JetlinkLink", 2)` or the file `/data/params/d/JetlinkLink`),
   reboot so manager and modeld read it.
2. Open the app, allow Local Network, keep it on screen: wait for "Connected over USB 3".
3. Offroad bench first (Benchmark -> 1 Minute / 10 Minutes in the app), then a parked onroad cycle watching
   `modelV2.big`, then a short drive with the small model as fallback.
4. Roll back: `JetlinkLink` = 0 and reboot.

Over a USB Ethernet adapter on the comma's port instead of the cable (`FORK.md` row 188): no gadget, the same
192.168.60.1 network on the adapter, nothing to change in the app. The big model runs there in SHADOW only (every
frame sent and answered, never published, never in control; the small model drives) unless
`/data/jetlink_ethernet_drive_on` exists: `touch` it parked to let it drive over Ethernet, `rm` it to go back to
shadow; read once per link, no rebuild, no Params key.
