# QuestLHSync

Lighthouse trackers, controllers and base stations aligned to a Quest's or a
Steam Frame's own tracking, with nothing mounted on the headset. The headset's
tracking cameras see the laser flashes of SteamVR base stations, and
QuestLHSync uses them to keep the lighthouse space lined up with the
headset's while you play. No SpaceCalibrator, no tracker strapped to your head.

It has two parts: a **headset part**, which serves what the cameras see on your
local network (a Magisk module on a Quest, a user service and a small SteamVR
driver on a Steam Frame), and a **SteamVR driver** for the PC, which solves the
alignment, applies it to every lighthouse device and adds a page to the SteamVR
dashboard.

Steam Frame support is by [@NotZoeyDev](https://github.com/NotZoeyDev).

Galaxy XR support is by [@stearnsbq](https://github.com/stearnsbq), with the
[questlhsync-galaxy-xr](https://github.com/stearnsbq/questlhsync-galaxy-xr)
headset module.

![The QuestLHSync dashboard page](docs/dashboard.png)

## Requirements

- A **Quest Pro, Quest 3 or Quest 3S**, rooted with
  [Magisk](https://github.com/topjohnwu/Magisk).
- Or a **Steam Frame**. No root, no developer password: everything installs as
  your user.
- **SteamVR base stations**, 1.0 or 2.0.
- **Windows with SteamVR**, with the headset streamed by anything: Steam Link,
  Link, Air Link, Virtual Desktop, ALVR, CreoleCast...
- The PC and the headset on the **same local network**.
- At least **one lighthouse device switched on** (a tracker or an Index
  controller). SteamVR only shows base stations while one is on.

## Install

Each device has its own file in
[Releases](https://github.com/CreoleVR/QuestLHSync/releases).

1. **Headset:**
   - **Quest:** install `QuestLHSync-quest-module-<version>.zip` in the Magisk
     app (**Modules > Install from storage**) and reboot. Or over adb:

     ```
     adb push QuestLHSync-quest-module-<version>.zip /sdcard/Download/
     adb shell su -c "magisk --install-module /sdcard/Download/QuestLHSync-quest-module-<version>.zip"
     adb reboot
     ```

   - **Steam Frame:** in Desktop Mode, open `QuestLHSync-frame-installer.flatpak`
     in Discover, then start **QuestLHSync Installer** and click **Install**. Or
     copy `QuestLHSync-frame-module-<version>.tar.gz` to the Frame and, in a
     terminal on it or over ssh:

     ```
     tar xzf QuestLHSync-frame-module-<version>.tar.gz
     QuestLHSync-frame/install.sh
     ```

     Either way, SteamVR on the headset restarts once to load its driver.

2. **PC:** run `QuestLHSync-steamvr-installer.exe`. It downloads the latest
   release, installs the driver to `%LOCALAPPDATA%\QuestLHSync\questlhsync`,
   registers it with SteamVR (in place of a copy you registered by hand) and
   offers an update whenever a newer release is out. It closes SteamVR if it's
   running.

   Or by hand: extract the `questlhsync` folder from
   `QuestLHSync-steamvr-<version>.zip` somewhere permanent and, with SteamVR
   closed, register it:

   ```
   "C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" adddriver "C:\path\to\questlhsync"
   ```

3. Turn off SpaceCalibrator, OpenVR-SpaceSync or anything else that moves
   lighthouse devices. Two tools correcting the same devices fight each other.

## Use

Start SteamVR as usual. QuestLHSync finds the headset by itself. Its page is in
the SteamVR dashboard, with a copy on the desktop.

Move around so the cameras see each base station from several positions.
QuestLHSync triangulates stationary lights in headset space, then matches
SteamVR's rigid station layout to them using position, facing direction and
the quality of each light's fit. It needs at least two matches. Seeing a third
station helps distinguish similar layouts. The Steam Frame uses its two upper
cameras. The next session can start from the saved alignment while it rebuilds
the light map.

By default both spaces are taken as level (`sharedUp`), so the match applies
yaw and translation. With `sharedUp` off, QuestLHSync can also use the saved
reference frame and gravity readings from lighthouse devices.

- **Pause corrections** holds lighthouse devices where they are.
- **3D light map** replaces the cards and log with a live view. The green headset
  points forward, blue rays show recent sightings, cyan hemispheres show lights,
  and orange squares show estimated stations. Dim squares are projections.
  Drag to rotate; use the desktop scroll wheel to zoom. Toggle again to return.
- **Record session** saves what the driver receives, and what it makes of it, to a file in
  `%LOCALAPPDATA%\QuestLHSync\recordings` (the newest ten are kept), for bug reports and for checking a change of
  behaviour. While recording, buttons mark what you do (room lights, a base station switched off or on, alignment
  checked) in the file. See [Recordings](#recordings).
- **Force recalibrate** drops everything learned about the alignment and starts
  over, for when it sits stuck on a wrong fit. It clears the sightings, the fit,
  the headset's saved alignment and pose timing, and an automatic reference frame
  (`stations.json` when tilt correction is enabled). Lighthouse devices go back to SteamVR's own places until the cameras
  have found the base stations again. A reference frame you measured yourself
  stays. It also drops a manual calibration.
- **Calibrate manually** pins the base stations by a lighthouse device held on a headset-native controller, as
  OpenVR-SpaceCalibrator does with its devices. Strap a tracker to a controller (or hold a lighthouse wand and a
  controller together), press the button, pick the two devices (click a device to cycle through them) and press
  Start. Move them about the room, turning them, until the bar fills (300 poses that differ from each other by
  2 cm or 5°). The yaw and shift that keep the tracker closest to its place on the controller are then worked out
  (if the poses don't spread enough to pin the yaw, the 50 least useful are dropped and 50 more collected, for up to
  5 minutes). Each station's manual position and offset from the automatic station estimate are saved by serial in the
  headset's `state.json.manual.json`. While all light assignments stay the same, manual positions follow the
  fitted stations with fixed offsets. If any station gains, loses or switches lights, the driver preserves all
  manual positions and recalculates every matched station's offset within that tracking space.
  On restart, the driver restores only previously anchored offsets. Manual calibration stays inactive until
  the new light map matches two saved stations (three if at least three were anchored). Each recovered
  target is the current fitted station position plus its saved offset.
  With at least two calibrated stations present, their corrected positions determine the tracker transform.
  Missing optical estimates hold their previous targets. When a headset pose break forces a full map rebuild,
  the saved offsets follow the new station estimates. If at least three stations were matched before the break,
  recovery waits for three matches to avoid accepting a mirrored pair. Corrections use the same exponential smoothing
  around the headset (about 95% in three seconds). **Clear pinned stations** removes the saved offsets and returns
  to optical alignment. **Force recalibrate** also clears the light map.

What a headset's cameras have seen is kept per headset, in
`%LOCALAPPDATA%\QuestLHSync\headsets\<model>-<id>\state.json` (the id is a hash
of its serial number), so switching between headsets doesn't seed one with the
other's alignment or pose timing. The `state.json` of earlier versions moves to
the first headset that connects. `stations.json`, the reference frame of your
base stations, is shared by all headsets.

## Recordings

A recording is a text file, one record per line: the PC clock in nanoseconds, a letter, the rest.

| Record | Holds |
|---|---|
| `F`, `T`, `Q` | What the headset sends: camera spots, its own notes, clock round trips |
| `P`, `S`, `B`, `W` | SteamVR's: the headset's pose, the base stations (reference frame), worn and held devices, their accelerometers |
| `A`, `I` | The alignment about once a second (applied, solved), and notes |
| `M "text"` | A bookmark from the dashboard |
| `J key "text"` | Facts and files, JSON-escaped: the camera calibration, `stations.json`, `state.json`, `gravity.json`, `relations.json` as the recording began, the driver's settings and version, the headset's hello, every message of the log (`event`) |
| `D name key=value ...` | Diagnostics, never read back by the driver: see below |

The `D` records:

- `observation`: every camera spot with its camera, frame and blob (`id`), size, brightness, the pose it was matched to,
  the ray in the world, and why it was not given to the solver (`fast_head`,
  `invalid_unprojection`, `missing_pose`, `unmapped_clock`, `missing_calibration`; `solver_added`: it was). `frame`:
  the clock mapping, pose timing and waiting frames behind it.
- `raw_station`, `body_pose`, `station_health`, `device_pose`: SteamVR's base stations and devices as it gives them (before
  any frame), what it says of each base station (connected, valid, tracking result), and every device's pose as it came
  in and as it left (`device_pose`, 100 Hz at most per device: the world part, the driver's own part, and the
  transform applied).
- `lock_quality`, `lock_station`, `transform`, `timing`: mapping score, matched light IDs and supporting rays,
  applied transform and timing estimates.
- `manual_cal_*`: a manual calibration's every accepted sample, its result, and once a second each pinned station
  (optical estimate, manual target and saved offset) and the transform it gives.
- `light_map`, `light_source`, `light_ray`, `light_view`, `light_distinct`, `light_raw`, `light_station`, `light_fit`,
  `light_pin`: existing sources, supporting observations, visibility, station layout, assignments and manual offsets
  at recording start. Both the native replay and the browser light map read these records.
- `history_*`, `clock*`, `camera_calibration`, `initial`, `config`, `reference_initial`, `state_snapshot`: initial
  pose history, timing and configuration.
- `record_loss` (the writer fell behind and dropped records, and how many) and `record_end` (the recording ended
  cleanly) are the last lines.

The records go to the file from a thread of their own. Recordings hold base station and device serial numbers
and the headset's, and the camera images' bright spots, not the images.

Open [lightmap.html](src/tools/lightmap.html) locally with `lightmap.js` beside it and drop a recording onto the
page to reconstruct lights from its `D observation` world rays and `P` headset poses. The viewer opens at the last
frame with a pose. Scrub or press Play to watch the map develop. Click a light to inspect its fit; brightness shows
confidence, and blue lines mark sightings in the latest frame from each camera. The floor is an adjustable estimate.
The driver and viewer track candidates privately until matching blobs span at least five seconds. Only then
does a light appear and become eligible for station matching. A gap without another sighting cannot confirm it.
Light confidence averages the fit confidence at each hit over all hits and expected misses since discovery.
Each expected miss contributes zero. Frames without a hit or evidence of visibility are skipped. Replacing old
rays in the geometry fit keeps this history intact. For older recordings without a cumulative score, replay
estimates the initial sum from the snapshot's fit confidence and hit count.

The **Stations** overlay tests up to four light pairs per camera frame against SteamVR's raw station layout.
The dashed line joins the initial pair. The solver matches additional stations to nearby lights and refits the
rigid layout. Solid orange squares have a matched light; dashed squares are predictions. Orange arrows show
the stations' forward directions. The panel shows each station's angle to the light's normal, distance across
the light's axis and signed depth along its normal at the winning frame. Fitting and
scoring treat 3 cm along the axis like 1 cm across it. **Manual** shows recomputed anchors as green crosses,
their distance (Δ) to each estimate and the rigid target before smoothing. Like `--cal-results`, the viewer
starts from any initial pins and uses each successful controller fit once. It follows fitted station positions and
recalculates offsets on reassignment, ignoring the driver's subsequent per-station and transform diagnostics.
New lights must be at least 1 m from the headset at discovery. Each matching pass rescores the saved station pose
using current light positions, directions and confidence. Distinct reconstructed lights can compete even
when close together. A 12 cm error across the light axis or 36 cm along it halves that station's support.
The score discounts incomplete layouts and rejects matches whose station and light face opposite hemispheres.
For established assignments (at least 50 hits each), a challenger with no additional matches still needs
a 1% gain per centimetre of maximum station movement, capped at 10%.

`python src/tools/recording.py SESSION.txt` summarises one; `--extract DIR` writes its calibration and saved files to
`DIR`. To run it again through the driver's solver, and record that run to compare with:

```
build_replay.bat
python src\tools\recording.py SESSION.txt --extract replay
out\qlhs_replay.exe SESSION.txt --calib replay\calibration.json --dir replay --pings --record replay\run.txt
```

Replay restores the initial map and timing unless you pass `--cold`. Older recordings start with an empty light map.
The discovery buffer of unassigned rays and the exact scheduling of camera packets can differ from the live session.
Use `--cal` to repeat manual calibrations from recorded device poses, or `--cal-results` to apply the recorded
successful fits at their original times and test how the reconstructed lights affect tracking afterwards.

`src/tools/viewer.html` opens in any browser (no server, nothing to install): load a recording, pick a
headset-native device and a lighthouse device, and it draws their trajectories in 3D with a time slider and the
bookmarks. The tracker is drawn twice, in lighthouse coordinates and as the driver returns it, and the base stations
are drawn where the driver put them at the selected moment. It also draws the tracker and the base stations under the
"ideal" alignment: the yaw and shift (scale 1, tilt untouched) that put the tracker closest to its fixed place on the
native device over the time after the first `alignment_checked` bookmark, with how far off the applied alignment was
by comparison.

## Settings

Optional, in `steamvr.vrsettings` under `"driver_questlhsync"`:

| Key | Default | |
|---|---|---|
| `enable` | `true` | `false` turns QuestLHSync off |
| `host` | `""` | The headset's IP address(es), comma-separated, for networks that drop broadcasts |
| `headset` | `""` | A headset serial to prefer when several answer |
| `anyHmd` | `false` | Use SteamVR's headset even when it isn't named a Quest Pro, 3, 3S or Steam Frame |
| `record` | `false` | Record every session (same as the button) |
| `sharedUp` | `true` | Align by yaw and translation; `false` also uses the tilt reference and optional gravity correction |
| `gravity` | `true` | `false` turns levelling by the lighthouse devices' accelerometers off (only with `sharedUp` off) |
| `steadyStations` | `true` | `false` lets SteamVR move base stations by each new measurement instead of their average |

With a wired headset (SteamVR's headset is a lighthouse one, or tracked by a driver that isn't a streamer's: Index, Vive, Windows Mixed Reality, ...), QuestLHSync switches itself off: no corrections, no levelling, no base station averaging, and the dashboard closes. `anyHmd` keeps it on for a headset it wouldn't otherwise accept (never a lighthouse one).

## Troubleshooting

- **"Looking for the headset":** the headset must be awake and on the same
  network. If your router drops broadcasts, set `host`.
- **"No camera frames":** the cameras only run while the headset tracks. Put it
  on. If it stays there, check `%LOCALAPPDATA%\QuestLHSync\questlhsync.log`:
  a `no camera buffers found` line means the headset part doesn't know this
  headset or OS build yet. Please open an issue with that line. On the Frame, a
  "questlhsync_frame SteamVR driver isn't running" line means SteamVR on the
  headset hasn't restarted since the install:
  `systemctl --user restart steamvr.service`.
- **"Waiting for base stations":** switch on a tracker or controller.
- **"Finding the base stations" for a long time:** take a few steps sideways while looking toward each station.

## Privacy and security

The PC side writes only to `%LOCALAPPDATA%\QuestLHSync` and only talks to the
headset. The headset part answers anyone on the local network without
authentication. It sends bright-spot positions (never images), the camera
calibration, and the headset's serial number, model and firmware. Use it on a
network you trust. It only reads the cameras while a PC is connected, and
patches nothing on disk. On the Frame, `lhsyncd` logs to the user journal
(`journalctl --user -u questlhsync`).

## Uninstall

- **Quest:** remove the module in the Magisk app and reboot.
- **Steam Frame:** click **Uninstall** in QuestLHSync Installer, or run
  `QuestLHSync-frame/uninstall.sh` on the headset.
- **PC:** with SteamVR closed, click **Uninstall** in the installer, or run
  `vrpathreg removedriver "C:\path\to\questlhsync"` and delete
  `%LOCALAPPDATA%\QuestLHSync`.

## Building

Visual Studio 2022 with C++, the Android NDK, [Zig](https://ziglang.org) and
Python 3:

```
build.bat                        SteamVR driver + dashboard app (SteamVR closed) + out\QuestLHSync-Installer.exe
build.bat installer              only the installer
python magisk\build_module.py    Quest module (Magisk), into out\
python frame\build.py            Steam Frame package, into out\
python release.py                the release files, into out\release-<version>\
python install.py                register driver\questlhsync with SteamVR
python install.py headset        install the module over adb, no reboot
```

Zig cross-compiles the Steam Frame package (`zig` on PATH, or `ZIG` set to it).
On the Frame itself or any arm64 Linux, `frame/build.py` uses `cc` and `c++`
instead.

The Steam Frame's installer app is a Flatpak, built on Linux for the machine's
own architecture (so on the Frame, or any arm64 Linux) with
`python3 frame/installer/build.py`, into
`out/QuestLHSync-frame-installer-<version>.flatpak`. It needs flatpak-builder
and the GNOME SDK:
`flatpak install --user flathub org.flatpak.Builder org.gnome.Sdk//50`.
`release.py` adds it to the release files as `QuestLHSync-frame-installer.flatpak`
when it's in `out/`.

`lhsyncd`'s core (`src/headset/lhsyncd.c`) is shared by both headsets; each adds
its own side behind `src/headset/headset.h` (`magisk/src/quest.c`,
`frame/src/frame.c`).

## License

MIT, see [LICENSE](LICENSE). Third-party code is listed in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

QuestLHSync is not affiliated with Meta or Valve. Meta Quest is a trademark of
Meta Platforms, Inc.; Steam Frame and SteamVR are trademarks of Valve
Corporation. Rooting a headset and running code inside its system services is
at your own risk.
