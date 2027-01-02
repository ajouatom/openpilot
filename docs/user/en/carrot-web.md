# Carrot Web User Guide

For Android device discovery and the ChatGPT voice setting assistant, see the [CarrotAssist guide](carrot-assist.md). Live setting reads and changes require both local device permission and ChatGPT connection authorization.

[한국어](../ko/carrot-web.md)

Carrot Web is a local web interface for viewing and managing carrotpilot from a phone, tablet, or PC connected to the same network as the device. It provides driving status, settings, logs, updates, and diagnostic tools.

> [!WARNING]
> Do not operate Carrot Web while driving. Change settings, select logs, enter terminal commands, and run tools only after parking safely.

## Connecting

1. Connect the carrotpilot device and your browser device to the same Wi-Fi network or hotspot.
2. Find the carrotpilot device IP address.
3. Open `http://device-IP:7000` in the browser.

Example: `http://192.168.0.25:7000`

Select the white carrot icon on the device to show a large QR code for its current address. On C3, use the bottom-left button; on C4, use the bottom status-icon row. Scan it with a phone on the same network to connect. If the device IP changes while the QR screen is open, both the QR code and displayed address update automatically. Long addresses scale to fit instead of being shortened. The last QR refresh time appears below the address as numeric `HH:MM:SS`, with the 30-second auto-close countdown on the right. Tap the QR screen to close it, or leave it open and it closes when the countdown reaches zero.

Carrot Web is a local device-management interface. Do not expose it directly to the internet or give its address, a remote-support link, or terminal access to an untrusted person.

<a id="web-version"></a>
## Choosing and recovering Carrot Web

The current web is the default. For Modern, select `1` in Settings → System → Network & Map → Carrot Web Version, then reboot while parked. Both versions use port 7000 on the device IP. Modern prefers the Wi-Fi address and also supports wired connections.

Use **Drive** for live video and the HUD, **Logs** for playback, analysis and transfers, and **Settings** to change preferences. **System** includes updates, models, backup and restore, diagnostics and device settings. **Terminal** is for local access.

- **Vision display mode:** the button on the Drive page selects `Fit`, `Default` or `Fill`. It resizes only the camera picture and the drawing on the road. Speed and other text stay the same.

If Modern cannot start, Legacy opens at the same address by itself. If Modern hangs without answering, this takes about five minutes. Legacy then stays until the next reboot, which tries Modern again. Driving and the device display keep working even when Carrot Web does not open.

For AR overlays or external remote terminal support, select `0` and reboot. Check the current device address and network if you cannot connect. The recovery address on port 6999 remains available.

The following sections describe the current web, which is the default.

## Pages at a glance

Navigation may appear as a left rail on a wide display or a bottom bar on a portrait phone.

| Page | Main purpose |
|---|---|
| Drive | Live road video, HUD and driving data, screen-recording control, and recorded-log replay |
| Settings | carrotpilot and device settings, search, favorites, profiles, and change history |
| Tools | Vehicle and language selection, web layout, Git management, backup/restore, and system actions |
| Logs | Dashcam routes, playback, analysis and upload, plus screen-recording playback and download |
| Terminal | Device terminal and time-limited remote-support sessions |

Some controls or content may be absent depending on device type, driving state, branch, and browser capabilities.

## Drive page

The Drive page displays live video and driving state. Its usual layout contains road video and an auxiliary information area. Use `Tools > Web Settings` to adjust split direction, visible areas, and content.

### Live video and HUD

With `CarrotVisionEnabled` on, you can start the web camera view while the external HUD is enabled. Simultaneous video use may increase device load; if video stutters, stop the web camera view and compare.

- Select `Start Drive Vision` to begin connecting to the camera stream.
- The HUD may show vehicle speed, set speed, speed limit, following gap, lead vehicle, and driving alerts.
- Enable or disable AR in `Tools > Web Settings`.
- If another browser owns the video stream, the page may say that it is in use elsewhere. Select `Use here` only when you intend to move the stream to the current browser.
- A parked device or unavailable camera/driving data produces a waiting state instead of live video.

The web video and HUD are reference displays. Always prioritize the vehicle's actual warnings and the road ahead.

The following-distance bar and its 25 m label show the current dynamically adjusted following target. This differs from measured lead distance and is hidden without a valid lead. See [following-gap settings](cruise-gap.md#following-gap).

### AR display and diagnostics

- Enabling **Show AR** in `Tools > Web Settings` overlays Carrot Navi driving guidance on the Carrot Vision video and requests additional real-time pose and position data only while it is enabled.
- **AR debug** shows sign, anchor, and draw counts plus the current blocking reason, and can copy or save its diagnostic history.
- The replay event timeline distinguishes recorded Carrot Navi connection changes, current and next maneuvers, lane guidance, road-safety alerts, average-speed zones, traffic signals, and intersection guidance.

### Layout

`Tools > Web Settings > Layout` controls:

- horizontal or vertical split;
- split view, Area 1 full screen, or Area 2 full screen;
- road video or another supported content type in each area; and
- swapping the two areas.

Select **Mapbox Map** in Area 2 of the live Drive page to see the same route map or waiting message as USB HUD mode 7.

A fresh install starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**, so the Drive page shows Carrot Vision full screen. Switching to Split divides landscape 70% / 30% and portrait 50% / 50%.

**Default** restores both orientations to **Area 1 full screen** with Area 1 Carrot Vision and Area 2 Carrot Navi.

Unavailable content reports waiting, recovering, unavailable, or unsupported. Changing the web layout does not change vehicle-control behavior.

### 3D driving view

The `3D` button at the lower right of Carrot Vision replaces the camera picture with the road, its lines, the cars around you and your own car drawn in 3D. `Camera` returns to Carrot Vision. The choice is kept in that browser only; Carrot Vision is always what it starts with.

- Drag with one finger to look around, spread two fingers to zoom, and select `Auto view` to go back.
- The radar does not know what kind of vehicle it sees, so all other cars look the same. People, crosswalks, and stop lines are not shown.
- Drive data is received from the comma only while this view is visible.

### Starting and stopping a screen recording

The `Record` button on the Drive page toggles the device `ScreenRecord` state.

1. Select `Record` to start.
2. Confirm that a `REC` badge appears on the Drive navigation button.
3. Select `Record` again after capturing the required behavior.
4. Open `Logs > Screen Record` to play or download the saved file.

A screen recording helps explain what was visible, but it does not replace the raw driving log required for vehicle-control analysis. Use [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for abnormal driving behavior.

### Replaying a recorded drive

From `Logs > Dashcam`, open a segment menu and select `Replay` to display the saved road video with recorded driving data on the Drive page. Previous/next segment navigation, playback speed, HUD, events, graphs, sensor views, and raw-log analysis depend on the data stored in that segment and browser support.

Recorded replay may stop automatically when real driving begins.

## Settings page

The Settings page is divided into `Device` and `carrotpilot` tabs.

- Select a group, then an item, to change its value.
- Search by setting name or description.
- Long-press a setting to add or remove it from Favorites.
- Profiles save a group of values and allow selected values to be applied later.
- A setting detail page can show popular values, recent change history, and a verified Wiki guide.
- Risky settings display a warning, and some settings take effect only after reboot.
- Resetting defaults changes many values; make a backup first.

See [Understanding Settings](settings.md) for ranges, units, and a safe tuning order.

## Tools page

Tools contains management actions that can immediately change device or repository state.
Manage `ONNX Lane and BSD Detection` in **Settings → Driving → Steering → ONNX Lane & BSD**, not through a Tools shortcut.

### Jetson connection, IP and temperature

After Jetson integration, the **Tools → eGPU status card** in `carrot-wip` also
shows a connected Jetson's IP, temperature and current connection/error state,
even without a previous eGPU connection. Open Carrot Web using the comma IP;
the Jetson IP displayed inside the card is its management address. Expired
temperature/address readings are not presented as current values.

A healthy idle installation using the internal model without Jetson is distinct
from active inference losing its connection, a real error or excessive heat.
Do not suppress real faults to clear a warning. The eGPU model compilation button
is unavailable for a Jetson-only installation.

Use the [short Korean installation guide](https://github.com/ajouatom/carrot-jetson/blob/main/docs/INSTALL-WINDOWS-KO.md):
extract the installer ZIP and run 01, then 02. Image preparation and the USB-C fix are automatic. Wi-Fi settings come from the connected
comma, so changing its SSID/password does not require removing the SD card.
The existing P-gear summary display remains intentional. See the guide's preview
notice for physical validation limits of each installation path.

### Quick actions

- `Car Select`: choose the vehicle maker and model.
- For the 2026 electric Staria, select `Hyundai Staria EV 2026`. Its accelerator and gear decoding differs from `Hyundai Staria 2023`; an existing selection is not migrated automatically. Reboot after selecting it, then check gear/pedal indications and CAN errors while parked.
- `Language`: change the Carrot Web language.
- `Web Settings`: configure the Drive layout, video, HUD, AR, and other web-only display options.
- `Info`: view and copy the device type, branch, commit, identifiers, and network information.

### Bluetooth connections and the OBD2 dongle

In **Tools → Bluetooth** (Bluetooth connections) choose a use for each device: a Bluetooth remote or the OBD2 dongle. Scanning, pairing, connecting and button setup work at any speed, in any gear, with cruise on or off. On the road, leave it to a passenger.
While a remote is being tested or learned, its buttons do not control the car. The test ends after 120 seconds, and from then on the buttons work again.

- Plug a Bluetooth ELM327 dongle into the OBD port and close the phone app. The dongle accepts one device at a time.
- Turn on `Joongyu Lab > Device > OBD dongle (BLE) logging & tire display`.
- Scan and press `Use as OBD2 dongle`. A BLE dongle needs no pairing.
  A dongle that asked your phone for a PIN uses `Use as OBD2 dongle (PIN pairing)`.
- `Not used` clears the chosen dongle, releases it at once if connected, and keeps its pairing and remote mapping. `Delete` removes the pairing as well.
- It connects only while driving. With the ignition off it releases the dongle so the phone app can connect again.
- Values are logged as `obdData` and only displayed. They are never used for vehicle control.

<a id="virtual-shift"></a>
### Virtual gear shift (testing)

**Tools → Virtual gear shift (testing)** switches the mode on and chooses the engine sound and where it plays. How it shifts and slows is described in [Understanding Settings](settings.md#virtual-shift).

- `Engine sound`: one of six, or `No sound`. `▶ Listen` plays a test run of about 11 seconds and does not change the choice. It works only while stationary with cruise off and stops when the car moves.
- `comma speaker`: plays while the engine mode is on. It is always quieter than the alerts and off while an alert sounds.
- `Car speaker`: first choose the car under `Connect the car`. On the car screen open Bluetooth and add a new device, scan here and press `Use as car speaker` for your car. When the car and the page show the same number, confirm on both, then switch the car audio to Bluetooth.
- `Phone (Carrot Web)`: the engine sound plays in the browser of the phone on which this is pressed, and in the car when that phone is on the car's Bluetooth. It goes on when this window is closed, but the Carrot Web page has to stay open, and it can stop when the phone puts the page to sleep. After the page is opened again, touch the screen once to start the sound. The window shows the present delay as the phone reckons it, which can differ from the real one; over Bluetooth it is later than the comma speaker. The volume follows the phone and the Web volume under `Sound` on the driving screen. The comma then plays only its alerts. To move to another phone, press `Listen here` on that phone.
- While the car is being looked for (at most 2 minutes) and while the car speaker is in use, the OBD2 dongle rests. It connects again by itself afterwards. Phone music may stop.
- `Not used` clears the chosen car, brings the sound back to the comma speaker and keeps the pairing. `Delete` removes the pairing as well.

### Git Commands

- `git pull`: fetch and integrate new commits for the current branch.
- `git sync`: synchronize with the remote branch; local work may be cleaned up.
- `git reset`: move or reset code changes to a selected reference.
- `git log`: inspect commits and choose a commit or branch.
- `change branch`: choose a local or remote branch.
- `reset repo`: forcibly reset repository remotes and branch state.

> [!CAUTION]
> `git sync`, `git reset`, and `reset repo` can discard local code changes. If you do not understand the action, do not run it. For a support request, read the current branch and commit from `Info` instead.

### User / System

- `Reset Calib`: clear camera calibration and start calibration again.
- `capture tmux`: capture the current tmux log and download it through the browser.
- `send tmux`: request a server-log upload.

CAN diagnostics are uploaded automatically only when a currently received `carState` or `radarState` from the present onroad session reports a real CAN error. A timeout left over from the previous drive is not used, and capture is delayed for five seconds after detection so the log includes the immediate aftermath. In an automatic diagnostic log, `CarrotException can_error queued` means the upload was queued; the preceding `current onroad CAN error detected from ...` line identifies the source used for the decision.
- `install required`: check and install packages used by optional Carrot Web features.
- `delete all videos`: delete screen recordings.
- `delete all logs`: delete stored driving logs.
- `Rebuild All`: rebuild and restart the software.
- `reboot`: reboot the device.

After deleting logs or videos, Carrot Web cannot replay or upload them for analysis. Complete any support upload first.

### Storage

Below Settings on the Tools page, check free space and usage by drive logs, video, screen recordings, software, Carrot data and other files. Use **⇄ GB** or **⇄ GiB** to switch units. Capacity refreshes every ten seconds while Tools is visible. Category totals can be up to one minute old.

### Settings backup and restore

Both versions of Carrot Web omit the next route number, total onroad and offroad time, and the route count and onroad time recorded at the last update. Restoring an older file or QR code skips these five values. Existing route numbers and dates stay unchanged.

The page provides file backup/restore, QR backup/restore, setting-value copy, and a full value view. Compare current and backup values before restoring. A backup from another vehicle or an older branch can have different meaning or recommended ranges even when parameter names match.

### System command field

The command field at the bottom of Tools accepts only server-allowlisted Git management or inspection commands and diagnostics such as `df`, `free`, and `uptime`. Output appears in the panel below it. Prefer the prepared buttons for routine device operations.

## Logs page

Logs has `Dashcam` and `Screen Record` tabs.

### Dashcam

- View a card and time range for each drive.
- Expand a card to see segments of about one minute each.
- Select a segment to play its road video.
- The segment menu offers recorded-drive replay, log upload, and `qcamera`, `fcamera`, `ecamera`, `dcamera`, `rlog`, or `qlog` download. A file still being recorded cannot be downloaded.
- `Drive Report` summarizes assisted/manual driving time, distance, speed, hard acceleration/deceleration, interventions, and warnings.
- Check segments and use `Upload selected`, Select all, or range selection for a multi-segment upload.
- The top-right Logs menu provides sorting and quick upload of the newest 2, 5, or 10 completed logs.

#### Download dashcam range

Download the originals of a Korean-time range as one TAR file. Open it from the Logs menu, a drive's menu or a segment's menu.

1. Choose the start and end time and the files (`fcamera`, `ecamera`, `rlog`). Opening it with segments selected fills in the times.
2. `Check files` shows the ranges really included, uncovered times, unavailable files and the total size.
3. Press `Download TAR`.

- Whole originals of about one minute that overlap the range are included. They can contain extra footage and location data, so check them before sending them to anyone.
- Files still being recorded, or deleted during the download, are left out. `manifest.json` in the TAR lists what it really holds.
- An interrupted download cannot be resumed and starts over. Split a large range.
- `fcamera` and `ecamera` exist only for drives recorded with `Record RoadCam` at 1 (standard) or 2 (standard and wide).

See [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for the complete problem-selection and upload procedure.

### Screen Record

The newest files appear first with name, saved time, and size. Select a row to play it or use the download button on the right to save the original. This tab displays existing recordings; start and stop recording with `Record` on the Drive page.

## Terminal page

Terminal connects to the device's `carrot-terminal` tmux session. It provides reconnect, clear display, `Ctrl+C`, arrows, Tab, and other mobile-friendly helper keys.

Terminal commands run immediately on the device and can have a much wider impact than prepared Tools actions. Do not enter a command you do not understand. If disconnected, try `Reconnect` first. `Clear` only clears the visible terminal display; it does not delete device files.

### Remote support

`Support` creates a time-limited terminal session for an external helper.

1. Enter a short symptom note.
2. Choose only the required duration—normally 15 minutes, 30 minutes, or one hour.
3. Prefer `Approve each` for command permission.
4. The support link and PIN are not sent anywhere automatically. Pass what the screen shows to the designated helper only. They are also posted to Discord only if you set a webhook address yourself.
5. Read every command shown on the device and approve only what is required.
6. Select `Stop` as soon as support is complete.

Use `Allow all` or an unlimited session only if you understand the risk and will monitor the entire session. Never post the link or PIN in a public channel.

## Connection and display troubleshooting

1. Confirm that the browser and device are on the same network.
2. Check whether the device IP address changed.
3. Confirm the `http://device-IP:7000` address format.
4. Check whether a public Wi-Fi network blocks traffic between clients.
5. Refresh the page. If needed, reboot the device and wait for its services to start.
6. Include device type, vehicle, branch, commit, occurrence time, and exact error text in a support request.

If only video is missing, check whether another browser owns the stream, whether the device is ready to provide camera/driving data, and whether the browser supports the required video codec and WebRTC.

## Related guides

- [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md)
- [Understanding Settings](settings.md)
- [Buttons and Presets](buttons-presets.md)
- [Speed and Deceleration](speed-deceleration.md)
- [Cruise and Following Gap](cruise-gap.md)
- [Radar Tracks and Corner Radar](radar.md)

### External driving model selection (`carrot-wip`)

In Tools, choose N16 Nav, Flip Flop, Light speed, Light speed 2, Springbock or Springbock NOO v8 under **External driving model**. The choice saves automatically.
The choice applies to both eGPU and Jetson. "Internal model" in the same dialog picks the model the comma itself runs: CD210 (default), Cheddar, POPv2, North Dakota or DTR6. POPv2 combines CD210's vision with a different comma policy (sunnypilot "Pop Model v2"). North Dakota is comma's April 2024 model, run as the 2024 openpilot ran it: 20 Hz history and steering from the model's own desired curvature (acceleration still follows the plan). It is two years older than the other models and has not been driven on this port yet. DTR6 is comma's "Down To Ride" model of August 2025 (sunnypilot "Down to Ride v6"), run with the 2025 openpilot's history (20 Hz, every fourth entry) and steering from the plan; not driven on this port yet either. It changes at the next ignition. While a model other than CD210 drives, a white badge (`CHEDDAR`, `POPV2`, `ND`, `DTR6`) shows at the top right of the driving view. If the chosen model cannot be loaded, the drive runs on CD210, a red badge (for example `POPV2 ERROR`) shows, and this dialog reports "Last drive ran: CD210 · POPv2 could not be loaded" with the reason. A model not installed on the device is shown as "not installed" and cannot be chosen.
Saving does not switch a running model. With ignition off and internet available, reboot
both comma and Jetson to download, verify, and apply the choice. A new Jetson model also
needs engine preparation. The eGPU downloads the official precompiled PKL without
recompiling the driving model itself. At ignition the drive starts at once on the internal model
while the eGPU model loads in the background (yellow `eGPU` badge). Once it is ready, the eGPU
takes over when the car is stopped or the driver steers (green badge). If the load stops, the
**Tools → eGPU status card** and the eGPU page of the comma's settings show in one line at which step and why.
If an eGPU result takes longer than 0.15 seconds or the connection drops, the internal model drives right away.
If a temporary problem ended the reloads for this drive, the eGPU model is loaded once more at the next ignition.
After three loads that delayed the internal model, or when the model does not fit the connected GPU, it stays off until the comma reboots.

On an eGPU, Springbock and Springbock NOO v8 are the same standard Springbock (navigation and Parallax need a Jetson).
A Jetlink App also receives standard Springbock instead of NOO v8.

When either Springbock option is selected or in use, the model dialog displays [Parallax](cruise-gap.md#carrot-cruise)
cautions. Expand the version line to see what changed in V4.4.7. The model can drift on highways and may fail to stop
for pedestrians. The version shown comes from the software installed on comma. With standard Springbock, save Carrot
Cruise Mode 1, 2 or 3 and reboot to prepare Parallax.

**⚠ Caution · Springbock NOO v8** is experimental. It requires a Jetson Orin Nano Super with Carrot boot updates,
L4T 36.4.7 and TensorRT 10.3.0. Navigation inputs may change steering. Road performance is unverified. Cancel the
warning to keep your previous choice. The internal model stays in use when the Jetson runtime or model does not match:
park, switch off the ignition, connect to the internet and reboot both devices.

A Jetlink App (Android tablet or phone) takes the choice at its next connection, without a reboot.
The comma sends the choice while parked (ignition off) or with the ignition on in **P, stopped and not
engaged**, and uploads the model over the cable when the App lacks it. In cars whose comma is powered
from the harness and turns off with the ignition, choose in P. With the tablet already connected the
link rejoins once within a second of choosing in P. During the upload and the App's engine preparation
the comma drives on its internal model; while driving the App keeps the model it runs.

`NOO supported` identifies models accepting route images and navigation inputs. Currently
N16 and, on Jetson, Springbock NOO v8 support these inputs; Flip Flop, Light speed, Light speed 2 and standard Springbock do not. This label does not establish current
route validity or driving performance. MD v3 has been retired from the list. Flip Flop uses
the official ONNX replaced on 2026-10-24; its hash differs from the historical MD v3 ONNX.

Choose a model in the dropdown to save it for the next reboot. The list is maintained by
the developers; user hide, delete and restore controls are not available. Catalog updates
arrive through Git Pull. Retired choices disappear from the list and their unused files
are cleaned up automatically while offroad. A running retired model remains protected
until the next boot selects the default and delivery switches the installed active model.
Jetson cleanup waits for an offroad connection and preserves an ONNX used by any available
model. Only the selected model is loaded into GPU memory.

A USB-connected Jetson Orin follows the external model choice above too (applied after rebooting the
comma); the **Jetson Orin USB · reconnect after parking** choice in the same window is not used on this
branch. The comma tells the Jetson the signed Jetson runtime release of the chosen model (`99cb1af44` for N16
Nav) and the Jetson downloads and installs it itself; the comma never downloads a model to send it. While
driving only the engine already loaded on the Jetson is used; another model is prepared with the ignition off
(the driving screen shows `jetSON 시동 끄고 모델 준비 필요`). On the C3 and the comma four the driving screen badge
reads `jetSON 사용 중` (green) while the Jetson drives and `jetSON 모델 전환 대기` while it is ready and waits to
take over.
When a connection stops for a known reason the badge names the step (for example
`jetSON 버전 다름 · 콤마와 Jetson 재시작 필요`: another version on the Jetson, restart both).
Connection and preparation failures are also recorded in `/data/jetlink/jetlink.log` and tmux
diagnostic uploads.

### Navigation map and destination search (`/navigation`)

Open it with **Nav Map / 지도 검색** on the main page. With a Mapbox Public key saved under Settings → Network,
search for a destination and select it. The selected place is used only for the current drive and is cleared
when the drive ends or the device restarts; **Clear Mapbox destination** clears it at once.

External navigation (such as the Carrot navigation app) takes priority while it is connected. Without it, the
comma computes the route with Mapbox and publishes its guidance, which, with the route map, feeds a navigation
model such as N16 directly. NOO therefore works from a destination chosen on the web, without a phone app. The
position is the phone's while it is fresh, otherwise the freshest GPS fix, and the last position is kept while
the car stands in P.

While a navigation model drives, a `NOO` badge shows beside the model badge on the device's driving screen (C3 and
C4) and beside the temperature at the bottom left of Carrot Vision. **Green** means the route map reaches the model,
**white text** that it waits without a destination, and **orange text** that guidance is running but no route map
reaches the model. It stays hidden while the internal model drives and while Carrot Vision plays a replay.

The left panel shows the black-and-white route map the navigation model receives. It is rendered only while
this page is open, Cluster HUD mode is `7`, or a navigation model or eGPU uses it. Without a destination, a
position or guidance, the page shows why.

`MapCarHeading` `1` (the default is the original `0`) heads this map along the car's own heading; the position stays on the route as in
the original. The original (`0`) heads the map along the route 50 m behind and ahead, so the map turns toward a
turn up to 50 m before the car does and stops matching the road in the camera. On logged drives the car
heading cut N16's (without desire) position error 4 s into a turn from 3.61 m to 3.27 m. Below about 11 km/h or
without a GPS heading the original pose is used. A first version also placed the map at the car's GPS fix;
where the route ran 4-20 m beside the car, as over an overpass, the route line appeared off to the side and the
model tried to move lanes toward it (Seoul round-trip log).
