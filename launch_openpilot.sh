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
      c4_bin="$RUST_LAUNCH_ROOT/rust/bin"
      c4_log=/tmp/tuna-c4-install.log
      c4_ui= c4_feeder= c4_pipe=
      stop_c4_notice() {
        local pid
        for pid in "$c4_ui" "$c4_feeder"; do
          if [[ -n $pid ]]; then
            kill "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
          fi
        done
        if [[ -n $c4_pipe ]]; then
          rm -f -- "$c4_pipe/status"
          rmdir -- "$c4_pipe"
        fi
        c4_ui= c4_feeder= c4_pipe=
      }
      trap stop_c4_notice EXIT
      # Keep the install independent of the display. Only the feeder waits
      # for the spinner if the graphics stack isn't available during boot.
      if [[ -x $c4_bin/openpilot-spinner && $(cat "$RUST_LAUNCH_ROOT/rust/.device-built" 2>/dev/null) != "$(git -C "$RUST_LAUNCH_ROOT" rev-parse HEAD)" ]] &&
         c4_pipe=$(mktemp -d /tmp/tuna-c4.XXXXXXXX) && mkfifo "$c4_pipe/status"; then
        printf '%s\n' 'TUNA C4: preparing the update. Keep Wi-Fi connected.' > "$c4_log"
        LD_LIBRARY_PATH="$c4_bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
          "$c4_bin/openpilot-spinner" --source-root "$RUST_LAUNCH_ROOT" < "$c4_pipe/status" >/dev/null 2>&1 &
        c4_ui=$!
        tail -n +1 -F "$c4_log" > "$c4_pipe/status" 2>/dev/null &
        c4_feeder=$!
      fi
      flock -w 300 "${CARROT_REPO_LOCK_PATH:-/tmp/carrot_repo_update.lock}" \
        python3 -I -B "$RUST_LAUNCH_ROOT/rust/tools/tuna_c4_install.py" install --root "$RUST_LAUNCH_ROOT" >> "$c4_log" 2>&1
      install_status=$?
      if [[ $install_status == 20 && -n $c4_ui ]]; then
        echo 'Update failed. Restored the previous version. Retry Git Pull with Wi-Fi.' >> "$c4_log"
        sleep 4
      fi
      stop_c4_notice
      if [[ $install_status == 20 ]]; then
        # The installer restored the version that owns the working runtime.
        exec bash "$RUST_LAUNCH_ROOT/launch_openpilot.sh" "$@"
      elif [[ $install_status != 0 ]]; then
        export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        message='The comma 4 runtime could not be installed. Check the release and retry the manual update. Recovery: port 6999.'
        if [[ -x "$RUST_LAUNCH_ROOT/rust/bin/openpilot-text-window" ]]; then
          "$RUST_LAUNCH_ROOT/rust/bin/openpilot-text-window" --source-root "$RUST_LAUNCH_ROOT" --text "$message" &
          c4_ui=$!
        else
          echo "$message" >&2
        fi
        # Keep recovery in the foreground, also on a first install without
        # a text window. Do not leave a server on 6999 across restarts.
        if [[ -x "$c4_bin/openpilot-carrot-recovery" ]]; then
          "$c4_bin/openpilot-carrot-recovery" --port 6999 >> /tmp/carrot_recovery.log 2>&1
        else
          python3 -I -B "$RUST_LAUNCH_ROOT/openpilot/selfdrive/carrot/recovery/server.py" \
            --port 6999 >> /tmp/carrot_recovery.log 2>&1
        fi
        exit "$install_status"
      fi
      ;;
    *) bash "$RUST_LAUNCH_ROOT/rust/tools/device_build.sh" || exit $? ;;
  esac
fi
export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" --root "$RUST_LAUNCH_ROOT" "$@"
