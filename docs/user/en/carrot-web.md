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

Modern is the default. To change versions, open Settings → Display → Brightness & View → Carrot Web Version. The first update that includes this change switches both Carrot Web and Onroad Graphics to Modern (`1`) once. Later updates preserve each selection. Reboot while parked after changing either setting. Reconnect on the same private network using the current device IP and port 7000. Modern prefers Wi-Fi and also supports wired connections. The on-device driving view has a separate setting.

Use **Drive** for live video and the HUD, **Logs** for playback, analysis and transfers, and **Settings** to change preferences. **System** includes updates, models, backup and restore, diagnostics and device settings. **Terminal** also has `Support` for an external helper.

For AR overlays, select `0` and reboot. If the new service fails to start, the device attempts to return to the previous interface. Check the current device address and network if you cannot connect.

- **Vision display mode:** the button on the Drive page selects `Fit`, `Default` or `Fill`. It resizes only the camera picture and the drawing on the road. Speed and other text stay the same.
- **Remote support:** starting `Support` in Terminal sends the address and PIN to the Carrot support channel. The first start downloads the connection program (about 38 MB). Five wrong PINs block access until support is started again. Commands of the helper do not run while every Carrot Web page is closed.
- **Recovery page:** port 6999 starts early in the boot, separately from 7000, and stays available when a build fails. With Modern selected it opens the new recovery page, or the existing one if that cannot start. It has a terminal, `Git`, tmux logs, rebuild, reboot, `CWP Push` and `Support`. Git actions that change files are refused during a build.

The following sections describe the Legacy interface available for recovery.

### Legacy recovery on port 6999

This page opens when you select Legacy Web or the modern recovery server repeatedly fails to start. Look for `git pull` and `restore official` in **Git**. Modern recovery has a different menu.

Park, connect over a trusted private network and open **Git** on port 6999. Back up edits before proceeding.

- **git pull** stops before resetting files if histories diverge or the comparison fails. A successful pull can discard edits.
- **git sync** removes unused local branches only after fetching successfully. Branches used by other worktrees stay in place. Unique tips remain under `refs/carrot/sync/`.
- **git reset** restores tracked files offline at the current commit. **restore official** resets to the confirmed branch and commit on `ajouatom/openpilot`. Select again if the target changes. Check the automatic update target after switching or recovering.

Official recovery replaces the remote and tracked files. Untracked files in the way may be lost. A tracking failure after checkout reports the previous configuration file. If the external model cannot be confirmed, check support in the new version before rebooting. Recovery leaves model preferences untouched.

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

A fresh install starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**, so the Drive page shows Carrot Vision full screen. Switching to Split divides landscape 70% / 30% and portrait 50% / 50%.

**Default** restores both orientations to **Area 1 full screen** with Area 1 Carrot Vision and Area 2 Carrot Navi.

Unavailable content reports waiting, recovering, unavailable, or unsupported. Changing the web layout does not change vehicle-control behavior.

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

Jetson runtimes with automatic power setup select the board's installed NVIDIA
`MAXN_SUPER` profile at startup and configure its clocks. Power-mode selection
is automatic. A missing-profile or firmware-clock-limit message on the status
card calls for checking image and board boot-firmware compatibility. If the
message requests a reboot, fully reboot Jetson while parked. Setup results and
available profiles are also recorded in the route log.
`Non-Super boot firmware` indicates that the board is running a regular-mode
boot configuration. Check the Super boot configuration. GitPull on existing
images updates power-mode selection. Initial model preparation also takes time
to build the recipient's TensorRT engine.

The `v0.6.0-super-auto-preview` checks the Orin Nano 8GB developer kit
on SD startup. When needed, it stages the included NVIDIA 36.4.7 Super capsule
and automatically reboots. The next boot verifies firmware status, Super identity
and GPU clocks before model preparation. Keep power connected throughout the
firmware update. The USB boot screen reports failures, and DATA retains installation progress.
Boards unable to boot a JetPack 6.x SD require NVIDIA's prerequisite firmware
upgrade. Physical firmware installation and boot remain unverified for this preview.
See the [automatic firmware SD download and validation scope](https://github.com/ajouatom/openpilot/releases/tag/jetson-super-auto-sd-20261112).

Download the installer ZIP from the release above, extract it fully, and run 01,
then 02. Image preparation and the USB-C fix are automatic. Wi-Fi settings come from the connected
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

In **Tools → Bluetooth** (Bluetooth connections) choose a use for each device: a Bluetooth remote or the OBD2 dongle.

- Plug a Bluetooth ELM327 dongle into the OBD port and close the phone app. The dongle accepts one device at a time.
- Stationary with cruise off, scan and press `Use as OBD2 dongle`. A BLE dongle needs no pairing.
  A dongle that asked your phone for a PIN uses `Use as OBD2 dongle (PIN pairing)`.
- Choosing the dongle turns OBD logging on; there is no separate setting. `Not used` or `Delete` turns it off.
- It connects only while driving. With the ignition off it releases the dongle so the phone app can connect again.
- Values are logged as `obdData` and only displayed. They are never used for vehicle control.
- C4 side column: on EVs pack voltage, power, BMS limit, battery temperature and the tires; on other cars the tires only.
  While connected, the first tap names each value for 5 seconds.
- The Carrot Web drive view tire badge prefers the dongle's values and falls back to the car's TPMS after 5 seconds without data.
- **Tools → OBD diagnostics (beta)** only **reads**: live values, cell voltages, ECU data, OBD standard values, trouble codes
  and module identification. It never clears trouble codes or sends write requests.

The EV values were checked on an Ioniq 5 PE. Other cars read the OBD standard (Mode 01) only, not yet verified on a car.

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
- The segment menu offers recorded-drive replay, log upload, and `qcamera`, `rlog`, or `qlog` download.
- `Drive Report` summarizes assisted/manual driving time, distance, speed, hard acceleration/deceleration, interventions, and warnings.
- Check segments and use `Upload selected`, Select all, or range selection for a multi-segment upload.
- The top-right Logs menu provides sorting and quick upload of the newest 2, 5, or 10 completed logs.

See [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for the complete problem-selection and upload procedure.

### Screen Record

The newest files appear first with name, saved time, and size. Select a row to play it or use the download button on the right to save the original. This tab displays existing recordings; start and stop recording with `Record` on the Drive page.

## Terminal page

Terminal connects to the device's `carrot-terminal` tmux session. It provides copy, paste, clear display, `Ctrl+C`, arrows, Tab, and other mobile-friendly helper keys. It connects again by itself after you visit another menu or app. After `Detach` or `End session`, it stays disconnected until you press `Reconnect`.

Terminal commands run immediately on the device and can have a much wider impact than prepared Tools actions. Do not enter a command you do not understand. `Clear` only clears the visible terminal display; it does not delete device files.

### Remote support

`Support` creates a time-limited terminal session for an external helper.

1. Enter a short symptom note.
2. Choose only the required duration—normally 15 minutes, 30 minutes, or one hour.
3. Prefer `Approve each` for command permission.
4. Send the support link and PIN only to the designated helper.
5. Read every command shown on the device and approve only what is required.
6. Select `Stop` as soon as support is complete.

Use `Allow all` or an unlimited session only if you understand the risk and will monitor the entire session. Never post the link or PIN in a public channel.

<a id="external-data"></a>

## Reading car data from another program

The new Carrot Web sends car data to other programs on the same network over WebSocket. It is read-only, and nothing is read while no program is connected. Programs written for the earlier Carrot Web keep their addresses and formats.

| Address | Content |
|---|---|
| `ws://device-IP:7000/api/v1/data?services=carState,deviceState` | For new programs. Sends each whole message as JSON. |
| `http://device-IP:7000/api/v1/data/services` | Available service names and their highest rate per second |
| `ws://device-IP:7000/ws/compact_state?services=…` | The earlier compact format (`carrot-state-v1`) |
| `ws://device-IP:7000/ws/raw/carState` | Original cereal messages of one service |
| `ws://device-IP:7000/ws/raw_multiplex?services=…` | Original cereal messages of several services |
| `ws://device-IP:7000/ws/camera/road` | H.264 video of the road camera while something already encodes it |

- On the new address, add `&format=raw` for the original cereal messages, or `&hz=5` for at most five messages a second from each service.
- In JSON, unknown numbers are `null` and 64-bit integers are strings. A slow program skips older values and gets the newest one.
- Services in every format: `carState`, `controlsState`, `deviceState`, `peripheralState`, `carrotMan`, `selfdriveState`, `gpsLocationExternal`, `longitudinalPlan`, `modelV2`, `liveCalibration`, `roadCameraState`, `lateralPlan`, `radarState`, `carControl`, `liveDelay`, `liveTorqueParameters`, `liveParameters`, `liveTracks`, `cameraOdometry`, `livePose`, `carrotNavi`, `obdData`
- Services in every format but the compact one: `navInstructionCarrot`, `wideRoadCameraState`, `accelerometer`, `gyroscope`, `gpsLocation`, `carOutput`, `onroadEvents`, `driverAssistance`, `driverMonitoringState`, `drivingModelData`, `navInstruction`, `navRoute`, `pandaStates`, `uiDebug`
- Up to 16 connections at a time. Identifiers such as the VIN, the cabin camera and sound are never sent.
- Web pages of other sites cannot connect. Only programs that send no `Origin`, `Cookie` or `Sec-Fetch-*` header can. The `WebSocket` built into Node.js sends one, so use the `ws` package there.
- The data includes location and driving state. Use it only on a network you trust.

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

### Driving model selection (`carrot-wip`)

In Tools, open **Change model**. Internal and external choices save separately.
Choose CD210 (default), Scarab or K-model Nav for use without external hardware or after a disconnect.
Park and restart comma for an internal change. Scarab and K-model Nav compile on first use. If preparation fails, CD210 runs for that boot.
The optional CD210 signal observer is unavailable on Scarab and K-model Nav.

The shared eGPU and Jetson choices are N16 Nav (default), Flip Flop, Light speed, Light speed 2, Springbock and Springbock NOO v8.

When either Springbock option is selected or in use, the model dialog displays [Parallax](cruise-gap.md) cautions. Expand the version line to review V4.4.7 training changes and map use. The model can drift on highways and may fail to stop for pedestrians. The version shown comes from the software installed on comma.

A USB connection alone does not guarantee a compatible Jetson runtime. The internal model stays in use if the profiles do not match. The new v8 runtime can serve standard Springbock + Parallax at the same version without running v8 route corrections. Switching from the standard runtime to v8 requires its dedicated files. Park, switch off the ignition, connect to the internet and update and restart both devices.

**⚠ Caution · Springbock NOO v8** is experimental. It requires a Jetson Orin Nano Super with Carrot boot updates, L4T 36.4.7 and TensorRT 10.3.0. Navigation inputs may change steering. Road performance is unverified. Cancel the warning to keep your previous choice. An eGPU runs standard Springbock with this selection.

Saving does not switch a running model. With ignition off and internet available, reboot
both comma and Jetson to download, verify, and apply the choice. A new Jetson model also
needs engine preparation. The eGPU downloads the official precompiled PKL without
recompiling the driving model itself.

`NOO supported` identifies models accepting route images and navigation inputs. Currently
external N16 Nav, Springbock NOO v8 on Jetson and internal K-model Nav support these inputs. This label does not establish current
route validity or driving performance. MD v3 has been retired from the list. Flip Flop uses
the official ONNX replaced on 2026-10-24; its hash differs from the historical MD v3 ONNX.

Choose a model in the dropdown to save it for the next reboot. The list is maintained by
the developers; user hide, delete and restore controls are not available. Catalog updates
arrive through Git Pull. Retired choices disappear from the list and their unused files
are cleaned up automatically while offroad. A running retired model remains protected
until the next boot selects the default and delivery switches the installed active model.
Jetson cleanup waits for an offroad connection and preserves an ONNX used by any available
model. Only the selected model is loaded into GPU memory.
