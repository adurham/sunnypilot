# Jetlink on this fork

Runs the comma large driving model on an iPhone over the comma's AUX USB-C port, with the small model as the always-on
fallback. (A Mac, PC or Jetson works over the same link.) `FORK.md` rows 148, 156, 188, 204, 226 and 227.

## The setting: Models > Big Model > "On the phone"

One pick, in upstream's own list (`pick.py`). It is stored where upstream stores a big model,
`ModelManager_ActiveBundleChestnut`, as a bundle with the runner `jetlink` and no files. The iPhone app says which model.

`JetlinkLink` (INT, default 0) follows the pick: 0 off, 1 a computer, 2 the phone. The page writes it at the pick, the model
manager on every tick, and nothing else should: a value set by hand lasts until the next tick. It is still a param of its own
because `launch_chffrplus.sh`, `jetlink-root.sh`, `jetlinkd` and `link_on()` read it as a file. At manager's start a link that
is on without such a pick becomes the pick (`pick.adopt`), so a car that had it set by hand keeps its phone. No reboot: manager
starts `jetlinkd` at its next loop, and modeld reads the link when a drive starts.

- **Default off.** With `JetlinkLink` 0 every hook answers as if jetlink did not exist (`tests/test_default_off.py`). By
  jetlink's design hardwared's shutdown and alert hooks are bound even then, fail-open: a jetlink failure never blocks a
  power-off.
- **What is on the cable.** With the phone picked nothing on the USB-C port is a chestnut; without it, neither is a cable that
  anything else has enumerated on, or one with a USB host on it (`chestnut_fitted`). Unplug a phone that is no longer the pick:
  with the link off nothing here may answer it, and then its cable looks like a chestnut on its way (upstream's guess), which
  modeld waits for at every start.
- **A computer** (`JetlinkLink` 1) is not offered on the page. Set by hand before a start it becomes the pick "On a computer".
- **sunnylink** cannot pick the phone (`sunnylinkd.picks_the_phone`). Its Default button turns it off, as for any big model.

## What the page says

`pick.state()` over jetlink's snapshot; `model_info.big_model_state()` hands the first two to upstream's own text.

| state | means |
|---|---|
| failed | the load failed, or the link cannot run: the small model drives until the next drive |
| loading | modeld or the link is starting |
| absent | nothing is connected |
| ready, waiting | it takes over at a stop while you hold the brake, or once openpilot and MADS are both off |
| driving | the phone's model drives |
| shadow | a USB Ethernet adapter is on the port whose peer MAC is not the pinned phone |
| driving | the phone's model drives (gadget cable, or the pinned phone on a USB Ethernet adapter) |

**Over a USB Ethernet adapter the phone drives once its MAC is pinned** (`FORK.md` row 188). The first dial over the adapter
writes the peer's MAC to `/data/jetlink_phone_mac` (trust on first use); a later dial must match it, otherwise its frames only
run in shadow. An adapter is an ordinary network and no phone app can prove who it is, so the MAC pin is the identity check.
For the gadget cable the phone goes straight into the comma's AUX port. Until 2026-12-29 the file `/data/jetlink_ethernet_drive_on`
could open that; it and the two other switch files (`jetlink_bumpless_on`, `jetlink_shadow_engaged_on`) do nothing any more.
On either cable the comma takes a phone's dial only from the cable's own network (`lending.over_the_cable`).

## Coming back during a drive

A phone that handed back is usually ready again a second later. It takes over again at a stop you hold with the brake, openpilot
off, MADS on or off (`Adapter.mid_drive_window`). It first runs beside the small model, unpublished, and drives only once 20 of
its answers in a row planned what the small model planned: a car that stays where it is (`joining.REJOIN_*`). A stop openpilot
holds by itself does not count, because its plan decides when the car goes: press the brake there. One try every 30 s, and none after it has
fallen behind or dropped out three times in a drive: then it waits for openpilot and MADS off.

## The vendored library

`jetlink_repo` is adurham/jetlink (fork of zoompilot/jetlink) at `ca02c05` (`jetlink/ethernet-join-2026-12-11`, jetlink/ tree
`996d68dc`), edited in place since: the shadow's rests and the why-is-it-waiting lines (row 204), and row 226 (the warp's
memory on the pinned tinygrad, the hand-back reset, the cable check, the retired switches, `Status.shadow`), and row 227 (the
mid-drive window). A re-vendor has to carry these; `tests/` fails without them. API 4. Adapter derived from zoompilot's (MIT, Zeph Leggett).

## Test

Offline, on the workstation: `pytest openpilot/sunnypilot/jetlink_adapter openpilot/selfdrive/ui/sunnypilot/tests/test_big_model_on_the_phone.py`.
`tests/test_warp_on_tinygrad.py` runs what jetlink calls of tinygrad against the pinned one: read it first after a tinygrad bump.

On the car, iPhone on iOS 26.1+ with the Jetlink app, a USB 3 cable in the **AUX** port (never OBD-C, no adapter), the comma on
its own power port:

1. Parked: Models > Big Model > "On the phone". Open the app, allow Local Network, keep it on screen until it says connected.
2. The page should say the big model takes over during the drive.
3. Drive with openpilot and MADS off for a moment, so it can take over. It drives from there, engaged or not. If it hands back
   later, MADS can stay on: at the next stop hold the brake for three to five seconds and it comes back.
4. Afterwards, the minutes it drove are the ones with `modelV2.big` set.
5. Back: Models > Big Model > Default, and unplug the phone.
