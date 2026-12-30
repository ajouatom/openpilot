# Rust port

The device runtime in this repository is carrotpilot ported to Rust. The original is `carrot-wip` of `ajouatom/openpilot`.
The Python that prepares models, the existing C/C++ libraries and the Panda firmware are used as they are.

## Current state

- Not every feature of the original has been ported. Missing features and places that behave differently from the original are listed in `docs/md-upstream-port-gaps.md`, `docs/md-current-state-review-20261111.md` and `docs/md-port-handoff.md` in the repository.
- Building and booting is not driving validation. A change is confirmed only by a real drive on that commit.
- There are two branches. `dev-md` includes driver monitoring; `dev` is a test branch where driver monitoring does not work. Changes are not mixed between them.

## Getting and building on the device

On `joongyu01/carrot-wip-optimized` the device looks for ARM64 executables matching the full commit and installed AGNOS version. It still prepares models, camera libraries, DBCs and Panda firmware. Missing or invalid packages fall back to local compilation. If the new manager fails to initialize, the next launch restores the previous executables and builds the current checkout locally. Set `OPENPILOT_PREBUILT=0` to select local compilation.

1. With the car stopped, update `/data/openpilot` on the device to the commit you want.
2. Restart openpilot to install or compile the executables. Progress is shown on screen and in `/data/openpilot-build/build.log`.
3. Look for `Build complete` and `prebuilt for` together in the log to confirm a prebuilt install. Local builds can take several minutes or longer on a first install.
4. Do not cut power or update again before compilation finishes. Running `sync` right after an update is the safe habit.

If the compiler is stopped for lack of memory, the build continues with fewer parallel jobs: 6, then 4, 3 and 2. `Compile stopped with 6 jobs` in the log is normal when `Build complete` follows. If every attempt fails, the screen shows the error with the end of the log and openpilot does not start. Read the same log; port 6999 and SSH stay reachable.

The CPU sampling tool (`cpu-sample`) described in earlier guides has been removed.

Only AGNOS `20.8-carrot-bt1` (C3X, C4) is supported. On another version nothing is installed and the device returns to the branch or version it ran before. Installing `carrot-wip` first updates it to 20.8.

### Private device trial

- The `Joongyu ARM64 prebuilt` workflow builds once per commit and packs the executables for 20.8. Only `JOONGYU_PREBUILT_PUBLISH=true` in repository variables enables prerelease publication.
- For a private trial, copy the matching ZIP with its original name into `/data/openpilot-prebuilt/`. With the car parked and the previous instance stopped, set `OPENPILOT_PREBUILT=local` and `OPENPILOT_PREBUILT_SHA256=<digest from the build summary>` in the launch environment. This mode skips GitHub requests.
- 20.8 has no `gcc` or `zstd`. A build on the device uses its `clang` with `libclang` and `cmake` from `device-inputs/arm64`.
- `rust/bin/openpilot-agnos --check-c4-kit <new-dir>` only reads the seven images and the manifest. The existing `--verify` option can switch boot slots on success. Installation and switching slots are separate operations.

## Phone and Jetson external model

How Jetlink runs the driving model on an external device is described in the [Jetlink guide](jetlink.md). There is no on/off setting and no Shadow mode: once ready it moves over by itself while stopped or while the wheel is held.

For a compatible host, the candidate forwards saved Wi-Fi profiles over the
private Jetlink connection and waits for host preparation before inference.
Wi-Fi passwords are excluded from status files and logs. A legacy host can
request the pinned model; its download is verified before transfer, and
preparation stops if the device goes onroad or the cable disconnects.
