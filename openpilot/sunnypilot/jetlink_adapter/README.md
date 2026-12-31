# Jetlink on this fork

Runs the comma large driving model on an iPhone over the comma's AUX USB-C port, with the small model as the always-on
fallback. (A Mac, PC or Jetson works over the same link.) `FORK.md` rows 148, 156, 188, 204, 226, 228 and 231.

## The setting: Models > Big Model > "On the phone"

One pick, in upstream's own list (`pick.py`). It is stored where upstream stores a big model,
`ModelManager_ActiveBundleChestnut`, as a bundle with the runner `jetlink` and no files. It says two things: where the model runs
(`target` in its overrides) and which model that is (its ref, with the hash and size of its ONNX).

`JetlinkLink` (INT, default 0) follows the first, whichever model the pick names: 0 off, 1 a computer, 2 the phone. The page
writes it at the pick, the model manager on every tick, and nothing else should: a value set by hand lasts until the next tick. It
is still a param of its own because `launch_chffrplus.sh`, `jetlink-root.sh`, `jetlinkd` and `link_on()` read it as a file. At
manager's start a link that is on without such a pick becomes the pick (`pick.adopt`), so a car that had it set by hand keeps its
phone. No reboot: manager starts `jetlinkd` at its next loop, and modeld reads the link when a drive starts.

- **Default off.** With `JetlinkLink` 0 every hook answers as if jetlink did not exist (`tests/test_default_off.py`). By
  jetlink's design hardwared's shutdown and alert hooks are bound even then, fail-open: a jetlink failure never blocks a
  power-off.
- **What is on the cable.** A big model's file on disk says nothing of it (`chestnut_fitted`; every pick on every cable is in
  `tests/test_chestnut_gate.py`). With the phone picked nothing on the USB-C port is a chestnut. Otherwise a chestnut's USB id is
  one, and a cable with nothing enumerated on it is one on its way only for a model that was picked to run on a chestnut, which is
  one downloaded from the list with the phone not picked. A chestnut's model from before 2026-12-31 does not say so: pick it again
  (its file is kept), or a drive that starts before the chestnut has enumerated is the small model's.
- **A computer** (`JetlinkLink` 1) is not offered on the page. Set by hand before a start it becomes the pick "On a computer".
- **sunnylink** cannot pick the phone (`sunnylinkd.picks_the_phone`). Its Default button turns it off, as for any big model.

## Which model, and where it comes from

This device's model store is the one the phone is supplied from (row 232, `Adapter.owns_models`). The pick names the model; the
provisioning run fetches its ONNX here, parked, to `model_root()/jetlink/<hash>.onnx`, whether or not a phone is there or has it; a
phone that lacks it is sent that copy over the cable and prepares it. The page says how far either is.

- **Picking.** With the phone picked the page lists the big models of upstream's that were published as ONNX (jetlink's model
  index, which the model manager keeps as fresh as upstream's list), and choosing one keeps the phone. One that was not (ADM, today)
  is not listed, and is refused when something asks for it by its ref. For a chestnut's model pick Default first.
- **A model picked in the phone's app** is asked of the model manager (`ModelManager_DownloadRef`), which picks it here
  (`pick.take`). This device hears of it at a hello: parked, when the app dials in, or at the start of a drive, for the next one. A
  file imported in the app is not asked for: this device has nowhere to get it from.
- **A phone that dropped its copy** is sent it again when it dials in, parked.
- **A pick that names no model** (from before 2026-12-31, a link set by hand, "On the phone" picked with the phone away) gets the
  one the phone says it runs (`pick.name_model`). Until then the phone runs what its app has, as before.
- **Upstream's own file** of that model is not downloaded for the phone: it runs on a chestnut only.
- **Room.** 0.7 to 1.8 GB a model. Nothing removes one when another is picked, and Clear Model Cache neither counts nor deletes
  them: by hand, parked, in `model_root()/jetlink`.

**The phone's side.** No new message and no new app is needed. The app of today still downloads for itself in two cases, and these
are what it has to change for this to be the only store:

| this device | the app of today | one store |
|---|---|---|
| its hello's pick has `"store": "comma"` beside `ref`, `sha256`, `nbytes`, `name`, `age_s` and `at` | ignores the key | answers `"fetches": false`, and lists no catalog of its own |
| asks for a model the app lacks (`ENGINE_REQ`, no `fetch`) | `need_upload`, and takes the upload | the same |
| could not get a model itself, and the app's hello said `"fetches": true`: asks again with `"fetch": true` | downloads it | is never asked |
| takes a newer `pick` in the hello's answer for a request, and sends the model | Use Model downloads it as well | Use Model only makes the pick, and dials again for it to be heard |

Onroad nothing is fetched here, and nothing else has changed: with the picked model not on the phone the one it has loaded stands
in, and with none the join sends the copy from here, or without one asks the phone to download it, the small model driving.

## What the page says

`pick.state()` over jetlink's snapshot; `model_info.big_model_state()` hands the first two to upstream's own text.

| state | means |
|---|---|
| failed | the load failed, or the link cannot run: the small model drives until the next drive |
| loading | modeld or the link is starting |
| absent | nothing is connected |
| ready, waiting | it takes over by itself once the two models agree |
| driving | the phone's model drives |
| shadow | a USB Ethernet adapter is on the port whose peer MAC is not the pinned phone |
| driving | the phone's model drives (gadget cable, or the pinned phone on a USB Ethernet adapter) |

**Over a USB Ethernet adapter the phone drives once its MAC is pinned** (`FORK.md` row 188). The first dial over the adapter
writes the peer's MAC to `/data/jetlink_phone_mac` (trust on first use); a later dial must match it, otherwise its frames only
run in shadow. An adapter is an ordinary network and no phone app can prove who it is, so the MAC pin is the identity check.
For the gadget cable the phone goes straight into the comma's AUX port. Until 2026-12-29 the file `/data/jetlink_ethernet_drive_on`
could open that; it and the two other switch files (`jetlink_bumpless_on`, `jetlink_shadow_engaged_on`) do nothing any more.
On either cable the comma takes a phone's dial only from the cable's own network (`lending.over_the_cable`).

## Changing models during a drive

While the phone is there both models run on every frame and one of them drives (`Adapter.warm_handback`, jetlink's
`joining.BESIDE`). So the drive moves between them at any speed, engaged or not, with nothing asked of the driver.

- **To the phone:** once its last 100 answers (5 s) were all in time and, for a second running, the two models asked for the same
  thing: steering within 0.25 m/s2, acceleration within 0.3, both stopping or neither, and the same road ahead (`PROOF_*`,
  `AGREE_*`). Not in a lane change or a turn. Once it has fallen behind or been lost, 95 % of its last 25 s in time is what it
  takes, however often that was.
- **To the comma:** on the frame the phone falls behind or is lost. The small model has run every frame, so it is not reset.
- **The rest of the difference** in the steering fades out over half a second (`FADE_*`). The acceleration is not held: each
  model's own 0.3 s of smoothing carries it over, so a brake is no later than on any other frame.

If the small model cannot keep up beside the phone's it rests for 10 s; a hand-back in that time starts it cold, faded.

A phone let go of for late answers is tried again after 1 s three times, then after 5, then every 10 (`REJOIN_DELAY_UP`). After
anything else the wait goes on to a minute: the comma too slow for it, dropped camera frames, an answer that is no number, a
frame or a load that failed, a lost link, a phone that may not drive.

**The fallback gate's switch.** Those two, the 95 % and the 10 s, are the fallback gate. It is on by default. On the comma,
`touch /data/jetlink_fallback_gate_off` turns it off and `rm /data/jetlink_fallback_gate_off` on again, both from the next drive.
Off, it is as before 2026-12-31: after a hand-back 25 s without one late answer, then 60, and tries up to a minute apart. Late
answers then count as the comma's own time too, so the phone's log may call them `car cost`, with `the frame with its wait`. The
drive's log says which it was: `jetlink: the fallback gate is on`.

**Whose fault it was** is in the phone's own log, as the comma tells it (`joining.leaving`): `late answers`, `car cost` (the
comma's own part of a frame, without its wait for the phone, or camera frames modeld dropped) or `lost link` (said over the next
one, with how long ago), then `while driving` or `while not driving`, then the rule. Only `while driving` is a hand-back.

## The vendored library

`jetlink_repo` is adurham/jetlink (fork of zoompilot/jetlink) at `ca02c05` (`jetlink/ethernet-join-2026-12-11`, jetlink/ tree
`996d68dc`), edited in place since: the shadow's rests and the why-is-it-waiting lines (row 204), and row 226 (the warp's
memory on the pinned tinygrad, the hand-back reset, the cable check, the retired switches, `Status.shadow`), row 228 (both
models on every frame) and row 231 (when it may drive again, and why it was let go). A re-vendor has to carry these; `tests/`
fails without them. API 4. Adapter derived from zoompilot's (MIT, Zeph Leggett).

Row 232 (one model store) is edited in too, all of it behind the adapter's `owns_models`: `models.py` (whose pick runs, what is asked
of the model manager), `provision.py` (the copy here, who fetches, another pick during a run), `interface.py`, `hooks.py`,
`__init__.py` and `testing.py` (the member and two hooks, `onnx_model` and `server_model`). `tests/test_model_store.py` fails without.

## Test

Offline, on the workstation: `pytest openpilot/sunnypilot/jetlink_adapter openpilot/selfdrive/ui/sunnypilot/tests/test_big_model_on_the_phone.py`.
`tests/test_warp_on_tinygrad.py` runs what jetlink calls of tinygrad against the pinned one: read it first after a tinygrad bump.

On the car, iPhone on iOS 26.1+ with the Jetlink app, a USB 3 cable in the **AUX** port (never OBD-C, no adapter), the comma on
its own power port:

1. Parked: Models > Big Model > "On the phone". Open the app, allow Local Network, keep it on screen until it says connected.
2. The page should say the big model takes over during the drive, and which one. Another one from the list: the page says how much of
   it has arrived here, then on the phone.
3. Drive. Nothing to do: it takes over by itself, engaged or not, and hands back and returns by itself. In the log, under modeld,
   `the two agreed on N of the last M frames` (every 10 s) says how far apart the models are, `the large model takes over` and
   `hand-back record` each switch, and `at the handover the steering was ... off` what was faded out.
4. Afterwards, the minutes it drove are the ones with `modelV2.big` set.
5. Back: Models > Big Model > Default, and unplug the phone.
