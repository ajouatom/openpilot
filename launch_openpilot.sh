#!/usr/bin/env bash
RUST_LAUNCH_ROOT=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
if [[ $(uname -m) == aarch64 ]]; then
  # This also protects the first upgrade, before a launcher with the native
  # boot helper has been installed. Match upstream cmd_boot and voter order.
  JETLINK_BOOT_MODE=$(cat /data/params/d/JetlinkMode 2>/dev/null)
  if [[ -f /AGNOS && -n "$JETLINK_BOOT_MODE" && "$JETLINK_BOOT_MODE" != 0 ]]; then
    if ! { printf '0\n' | sudo -n tee /sys/kernel/debug/pmic-votable/USB_ICL/force_val >/dev/null &&
           printf '1\n' | sudo -n tee /sys/kernel/debug/pmic-votable/USB_ICL/force_active >/dev/null; }; then
      echo 'Jetlink early USB power setup failed; the native launcher will retry after installation.' >&2
    fi
  fi
  AGNOS_MODEL=
  if [[ -f /AGNOS ]]; then
    AGNOS_MODEL=$(tr -d '\000\r\n' </sys/firmware/devicetree/base/model)
    [[ -n "$AGNOS_MODEL" ]] || { echo 'Cannot identify the AGNOS device.' >&2; exit 1; }
  fi
  case "${AGNOS_MODEL:-}" in
    mici|'comma mici')
      flock -w 300 "${CARROT_REPO_LOCK_PATH:-/tmp/carrot_repo_update.lock}" \
        python3 -I -B "$RUST_LAUNCH_ROOT/rust/tools/tuna_c4_install.py" install --root "$RUST_LAUNCH_ROOT"
      install_status=$?
      if [[ $install_status == 20 ]]; then
        # The installer restored the version that owns the working runtime.
        exec bash "$RUST_LAUNCH_ROOT/launch_openpilot.sh" "$@"
      elif [[ $install_status != 0 ]]; then
        export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        if [[ -x "$RUST_LAUNCH_ROOT/rust/bin/openpilot-carrot-recovery" ]]; then
          "$RUST_LAUNCH_ROOT/rust/bin/openpilot-carrot-recovery" --port 6999 >> /tmp/carrot_recovery.log 2>&1 &
        else
          python3 -I -B "$RUST_LAUNCH_ROOT/openpilot/selfdrive/carrot/recovery/server.py" \
            --port 6999 >> /tmp/carrot_recovery.log 2>&1 &
        fi
        message='The comma 4 runtime could not be installed. Check the release and retry the manual update. Recovery: port 6999.'
        if [[ -x "$RUST_LAUNCH_ROOT/rust/bin/openpilot-text-window" ]]; then
          "$RUST_LAUNCH_ROOT/rust/bin/openpilot-text-window" --source-root "$RUST_LAUNCH_ROOT" --text "$message"
        else
          echo "$message" >&2
        fi
        exit "$install_status"
      fi
      ;;
    *) bash "$RUST_LAUNCH_ROOT/rust/tools/device_build.sh" || exit $? ;;
  esac
fi
export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" --root "$RUST_LAUNCH_ROOT" "$@"
