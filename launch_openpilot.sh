#!/usr/bin/env bash
RUST_LAUNCH_ROOT=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
if [[ $(uname -m) == aarch64 ]]; then
  # This also protects the first upgrade, before a launcher with the native
  # boot helper has been installed. Match upstream cmd_boot and voter order.
  JETLINK_BOOT_MODE=$(cat /data/params/d/JetlinkMode 2>/dev/null)
  JETLINK_OBDC_MV=$(cat /sys/class/hwmon/hwmon1/in1_input 2>/dev/null | tr -d '[:space:]')
  if [[ -f /AGNOS ]] && {
    [[ -n "$JETLINK_BOOT_MODE" && "$JETLINK_BOOT_MODE" != 0 ]] ||
    [[ "$JETLINK_OBDC_MV" =~ ^[0-9]+$ && $((10#$JETLINK_OBDC_MV)) -ge 9000 ]]
  }; then
    if ! { printf '0\n' | sudo -n tee /sys/kernel/debug/pmic-votable/USB_ICL/force_val >/dev/null &&
           printf '1\n' | sudo -n tee /sys/kernel/debug/pmic-votable/USB_ICL/force_active >/dev/null; }; then
      echo 'Jetlink early USB power setup failed; the native launcher will retry after installation.' >&2
    fi
  fi
  # Before anything is built from half old and half new files. This launcher may
  # be one of them, so start the finished one, at most once per boot.
  if [[ -z ${CARROT_UPDATE_FINISHED:-} && -f $RUST_LAUNCH_ROOT/.git/carrot-update ]]; then
    export CARROT_UPDATE_FINISHED=1
    finished=0
    flock -w 60 "${CARROT_REPO_LOCK_PATH:-/tmp/carrot_repo_update.lock}" timeout -k 5 600 \
      bash "$RUST_LAUNCH_ROOT/scripts/finish_update.sh" "$RUST_LAUNCH_ROOT" || finished=$?
    if [[ $finished == 10 && -f $RUST_LAUNCH_ROOT/launch_openpilot.sh ]]; then
      cd "$RUST_LAUNCH_ROOT" && exec bash "$RUST_LAUNCH_ROOT/launch_openpilot.sh" "$@"
    fi
  fi
  bash "$RUST_LAUNCH_ROOT/rust/tools/device_build.sh" || exit $?
fi
export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" --root "$RUST_LAUNCH_ROOT" "$@"
