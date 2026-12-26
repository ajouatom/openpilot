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

Carrot Web is a local device-management interface. Do not expose it directly to the internet or give its address or terminal access to an untrusted person.

## Pages at a glance

Navigation may appear as a left rail on a wide display or a bottom bar on a portrait phone.

| Page | Main purpose |
|---|---|
| Drive | Live road video, HUD and driving data, screen layout, and screen-recording control |
| Logs | Dashcam routes, playback, analysis and upload, plus screen-recording playback and download |
| Settings | carrotpilot settings, search, favorites, profiles, and change history |
| System | Updates, models and eGPU, backup/restore, diagnostics and connections, power and reset, vehicle selection, and device settings |
| Terminal | Device terminal and time-limited support sessions |

Some controls or content may be absent depending on device type, driving state, branch, and browser capabilities.

## Drive page

The Drive page displays live video and driving state. Use `Layout` on the Drive page to adjust the split, visible areas, and content.

### Live video and HUD

With `CarrotVisionEnabled` on, the web shows the device's modern onroad screen over live road video. It can run alongside an external HUD, but this may increase device load; if video stutters, stop the web video and compare.

- Select `Start Vision` to connect and `Stop Vision` to disconnect. Once started, it reconnects by itself after an interruption.
- The screen keeps the C3 layout and adapts to its size. Small screens get larger text. When there is no room, the graph, tire pressure, connection states, device status, compute badge, and clock are hidden. Speed, set speed, following gap, gear, speed limit, alerts, turn guidance, lead vehicle, blind spot, and traffic light always stay.
- The `Display mode` button switches between `Fit to screen`, `Default`, and `Fill screen`. `Default` shows the 2:1 screen as large as it fits, without a margin, and `Fit to screen` is a little smaller. `Fill screen` uses the whole area and lays the driving information out inside it, so none of it is cut off.
- Turn off `Show HUD` in `Layout` to see only the road video.
- If there is no camera picture while driving, the driving information keeps moving on an empty background.
- With the ignition off, the page says so and connects automatically once the ignition is on.

The web video and HUD are reference displays. Always prioritize the vehicle's actual warnings and the road ahead.

The following-distance bar and its 25 m label show the current dynamically adjusted following target. This differs from measured lead distance and is hidden without a valid lead. See [following-gap settings](cruise-gap.md#following-gap).

### Layout

`Layout` on the Drive page controls:

- horizontal or vertical split;
- split view, Area 1 full screen, or Area 2 full screen;
- road video or another supported content type in each area; and
- swapping the two areas.

A fresh install starts with **Area 1 full screen** in both orientations: Area 1 is **Carrot Vision** and Area 2 is **Carrot Navi**, so the Drive page shows Carrot Vision full screen. Switching to Split divides landscape 70% / 30% and portrait 50% / 50%.

**Default** restores both orientations to **Area 1 full screen** with Area 1 Carrot Vision and Area 2 Carrot Navi.

Unavailable content reports waiting, recovering, unavailable, or unsupported. Changing the web layout does not change vehicle-control behavior.

### Starting and stopping a screen recording

The `Record` button on the Drive page toggles the device `ScreenRecord` state. Recording is unavailable while Onroad Graphics is set to Modern. To record, set [`CarrotUiRenderer`](settings.md#display) (Onroad Graphics) to `0` and reboot.

1. Select `Record` to start.
2. Confirm that `REC` appears at the top of the page.
3. Select the button again after capturing the required behavior.
4. Open `Logs > Screen Record` to play or download the saved file.

A screen recording helps explain what was visible, but it does not replace the raw driving log required for vehicle-control analysis. Use [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for abnormal driving behavior.

### Replaying a recorded drive

From `Logs > Dashcam`, select a segment, or open its menu and select `Analysis`, to display the onroad screen drawn over the saved road video. Turn off `HUD` to see only the video. Previous/next segment navigation, playback speed, HUD, events, graphs, sensor views, and raw-log analysis depend on the data stored in that segment and browser support.

## Settings page

Comma device settings are in `System > Device settings`.

- Select a group, then an item, to change its value.
- Search by setting name or description.
- Select the star (★) beside a setting to add or remove it from Favorites.
- Profiles save a group of values and allow selected values to be applied later.
- A setting detail page can show popular values, recent change history, and a verified Wiki guide.
- Risky settings display a warning, and some settings take effect only after reboot.
- `System > Power & reset > Reset all settings` changes every value; make a backup first.

See [Understanding Settings](settings.md) for ranges, units, and a safe tuning order.

## System page

System contains management actions that can change device or repository state.
Manage `ONNX Lane and BSD Detection` in **Settings → Driving → Steering → ONNX Lane & BSD**.

### Jetson connection and temperature

After Jetson integration, **System → Models · eGPU** in `carrot-wip` also
shows a connected Jetson's temperature and current connection/error state,
even without a previous eGPU connection. Open Carrot Web using the comma IP. Expired
temperature readings are not presented as current values.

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

### Vehicle, language and device info

- `System > Select vehicle`: choose the vehicle maker and model.
- For the 2026 electric Staria, select `Hyundai Staria EV 2026`. Its accelerator and gear decoding differs from `Hyundai Staria 2023`; an existing selection is not migrated automatically. Reboot after selecting it, then check gear/pedal indications and CAN errors while parked.
- `Language`: change the Carrot Web language from the common menu.
- `System > Navigation display`: change the map type and theme.
- `System > Diagnostics & connections > Device info`: view and copy the device type, branch, commit, identifiers, and network information.

### Bluetooth connections and the OBD2 dongle

In **System → Diagnostics & connections → Bluetooth remotes** choose a use for each device: a Bluetooth remote or the OBD2 dongle.

- Plug a Bluetooth ELM327 dongle into the OBD port and close the phone app. The dongle accepts one device at a time.
- Stationary with cruise off, scan and press `Use as OBD2 dongle`. A BLE dongle needs no pairing.
  A dongle that asked your phone for a PIN uses `Pair with PIN`.
- Choosing the dongle turns OBD logging on; there is no separate setting. `Stop using` or `Delete` turns it off.
- It connects only while driving. With the ignition off it releases the dongle so the phone app can connect again.
- Values are logged as `obdData` and only displayed. They are never used for vehicle control.
- C4 side column: on EVs pack voltage, power, BMS limit, battery temperature and the tires; on other cars the tires only.
  While connected, the first tap names each value for 5 seconds.
- The Carrot Web drive view tire badge prefers the dongle's values and falls back to the car's TPMS after 5 seconds without data.
- **System → Diagnostics & connections → OBD diagnostics** only **reads**: live values, cell voltages, ECU data, OBD standard values, trouble codes
  and module identification. It never clears trouble codes or sends write requests.

The EV values were checked on an Ioniq 5 PE. Other cars read the OBD standard (Mode 01) only, not yet verified on a car.

### Updates and Advanced Git

- `System > Update`: check for and install a new version. Restart to apply it.
- `Switch branch`: switch to a remote or device branch.
- `Commit history`: inspect commits and move to a selected commit.
- `Advanced Git`: change the repository, sync branches, reset changes, or reset the repository.

> [!NOTE]
> If the device has edited files or its own commits, the confirmation says so. They are saved before the selected version replaces them. If power is lost during an update, the next boot finishes it or returns to the previous version.

### Diagnostics, power and reset

- `Diagnostics & connections > tmux capture`: capture and save the current tmux log.
- `Diagnostics & connections > tmux send`: preview the log, then send it to the server.

CAN diagnostics are uploaded automatically only when a currently received `carState` or `radarState` from the present onroad session reports a real CAN error. A timeout left over from the previous drive is not used, and capture is delayed for five seconds after detection so the log includes the immediate aftermath. In an automatic diagnostic log, `CarrotException can_error queued` means the upload was queued; the preceding `current onroad CAN error detected from ...` line identifies the source used for the decision.
- `Power & reset > Reset camera calibration`: clear only camera calibration and restart.
- `Power & reset > Delete all screen recordings`: delete screen recordings.
- `Power & reset > Delete all drive logs and dashcam segments`: delete stored driving logs and dashcam segments.
- `Power & reset > Rebuild all`: run a full rebuild at the next boot.
- `Power & reset > Reboot`: reboot the device.

After deleting logs or videos, Carrot Web cannot replay or upload them for analysis. Complete any support upload first.

### Backup and restore

`System > Backup & restore` provides file backup/restore, QR backup/restore, setting-value copy, and a full value view. Compare current and backup values before restoring. A backup from another vehicle or an older branch can have different meaning or recommended ranges even when parameter names match.

### System console

`Diagnostics & connections > System console` runs only the listed Git inspection commands and diagnostics such as `df`, `free`, and `uptime`. Prefer the prepared buttons for routine device operations.

## Logs page

Logs has `Dashcam` and `Screen Record` tabs.

### Dashcam

- View a card and time range for each drive.
- Expand a card to see segments of about one minute each.
- Select a segment to play its road video.
- The segment menu offers playback, analysis, upload, and download.
- `Trip summary` summarizes assisted/manual driving time, distance, speed, hard acceleration/deceleration, interventions, and warnings.
- Select segments, then use `Send` for a multi-segment upload.
- The log actions menu provides sorting and quick upload of recent segments.

See [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for the complete problem-selection and upload procedure.

### Screen Record

The newest files appear first with name, saved time, and size. Select a row to play it or use the download button on the right to save the original. This tab displays existing recordings; start and stop recording with `Record` on the Drive page.

## Terminal page

Terminal connects to the device's `carrot-terminal` tmux session. It provides reconnect, clear display, `Ctrl+C`, arrows, Tab, and other mobile-friendly helper keys.

Terminal commands run immediately on the device and can have a much wider impact than prepared System actions. Do not enter a command you do not understand. If disconnected, try `Reconnect` first. `Clear` only clears the visible terminal display; it does not delete device files.

### Support

`Support` opens a time-limited session in which a helper can watch this terminal over the internet and send commands. The device needs internet access, and the first start downloads the connection program (about 38 MB). Starting shares the address and PIN with the Carrot support channel. Five wrong PINs lock the session until it is started again.

1. Choose only the required duration: 15, 30, or 60 minutes.
2. Prefer `Approve each` for command permissions. `Auto-approve` runs commands without asking, so use it only with someone you trust.
3. Support continues when you close its window. Guest commands do not run once Carrot Web is closed everywhere.
4. Select `End support` when finished.

## Recovery page (port 6999)

`http://device-IP:6999` is a recovery page that runs separately from the web on port 7000. It starts early in the boot, so it also answers during a build and after a failed build, when port 7000 does not. The build and error screens show its address.

- Terminal: a shell separate from the one on port 7000. It reconnects by itself.
- `Git`: update, switch branch, commit history, change repository, sync, and undo. Changes to the files are refused during a build. Try again when the build has ended or failed.
- `Tools`: save or send the tmux log, rebuild everything (`rebuild`), reboot (`reboot`), and `CWP Push`, which sends this address to your phone at each boot.
- `Support`: the same remote support as in the terminal.

## Connection and display troubleshooting

1. Confirm that the browser and device are on the same network.
2. Check whether the device IP address changed.
3. Confirm the `http://device-IP:7000` address format.
4. Check whether a public Wi-Fi network blocks traffic between clients.
5. Refresh the page. If that does not help, open the recovery page at `http://device-IP:6999`. If that does not open either, reboot the device.
6. Include device type, vehicle, branch, commit, occurrence time, and exact error text in a support request.

If only video is missing, check that `CarrotVisionEnabled` is on, the ignition is on, and the browser is up to date. Video needs no extra port or internet access.

## Related guides

- [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md)
- [Understanding Settings](settings.md)
- [Buttons and Presets](buttons-presets.md)
- [Speed and Deceleration](speed-deceleration.md)
- [Cruise and Following Gap](cruise-gap.md)
- [Radar Tracks and Corner Radar](radar.md)

### Driving model selection (`carrot-wip`)

Open **System → Models · eGPU**. Internal and external choices save separately.
Choose CD210 (default), Scarab or K-model Nav for use without external hardware or after a disconnect.
Park and restart comma for an internal change. Scarab and K-model Nav compile on first use. If preparation fails, CD210 runs for that boot.
The optional CD210 signal observer is unavailable on Scarab and K-model Nav.

The shared eGPU and Jetson choices are N16 Nav (default), Flip Flop, Light speed, Light speed 2, Springbock and Springbock NOO v8.

When either Springbock option is selected or in use, the model dialog displays [Parallax](cruise-gap.md) cautions. Expand the version line to review V4.2.14 camera processing and highway lane centering. The model can drift on highways and may fail to stop for pedestrians. The version shown comes from the software installed on comma.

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
