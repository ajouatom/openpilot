#!/usr/bin/env bash
set -u

DIR="${1:-/data/openpilot}"
PY_BIN="${2:-$(command -v python3 || command -v python || true)}"
PID_FILE="${CARROT_WEB_PID_FILE:-/tmp/carrot_web_watchdog.pid}"
LOCK_FILE="${CARROT_WEB_LOCK_FILE:-/tmp/carrot_web_watchdog.lock}"
PORT="${CARROT_WEB_PORT:-7000}"
RESTART_DELAY="${CARROT_WEB_RESTART_DELAY:-2}"

if [ -z "$PY_BIN" ]; then
  echo "[carrot_web] python not found"
  exit 1
fi

# Keep a single lock inode across restarts. The PID file is diagnostic only.
exec 9>>"$LOCK_FILE" || exit 1
flock -n 9 || {
  rc=$?
  if [ "$rc" != 1 ]; then exit "$rc"; fi
  echo "[carrot_web] another watchdog already holds ${LOCK_FILE}; exiting"
  exit 0
}

cleanup() {
  if read -r current_pid < "$PID_FILE" && [ "$current_pid" = "$$" ]; then
    rm -f "$PID_FILE"
  fi
}

printf '%s\n' "$$" > "$PID_FILE"
trap cleanup EXIT
stopping=0
trap 'stopping=1' INT TERM
export CARROT_WEB_EXTERNAL=1

# On old images without parent-death support, keep the lock with the legacy
# server until it exits. Never leave an unowned server free to race a restart.
server=("$PY_BIN" -m openpilot.selfdrive.carrot.carrot_server --host 0.0.0.0 --port "$PORT")
parent_death=0
if command -v setpriv >/dev/null 2>&1 && setpriv --pdeathsig KILL true 9>&- 2>/dev/null; then
  parent_death=1
fi

wait_child() {
  local pid=$1 status=0
  if (( !stopping )); then wait "$pid" || status=$?; fi
  if (( stopping )); then
    trap '' INT TERM
    kill -TERM "$pid" 2>/dev/null || :
    wait "$pid" 2>/dev/null || :
    exit 0
  fi
  return "$status"
}

while (( !stopping )); do
  # The updater can replace /data/openpilot while this watchdog survives. In
  # that case its cwd points at the deleted checkout, and a logical `cd` can
  # keep using that stale inode when $PWD still has the same path. Re-enter the
  # physical checkout before every launch so Python always starts in the
  # current tree.
  if cd -P -- "$DIR"; then
    echo "[carrot_web] starting external carrot_server on port ${PORT}"
    if (( parent_death )); then
      # The parent can disappear between fork and the kernel registering the signal.
      setpriv --pdeathsig KILL "$BASH" -c '
        [[ $PPID == "$1" ]] || exit 1
        shift
        exec "$@"
      ' web-child "$$" "${server[@]}" 9>&- &
    else
      "${server[@]}" &
    fi
    wait_child "$!"
    echo "[carrot_web] carrot_server exited rc=$?; restarting in ${RESTART_DELAY}s"
  else
    echo "[carrot_web] checkout unavailable at ${DIR}; retrying in ${RESTART_DELAY}s"
  fi
  sleep "$RESTART_DELAY" 9>&- &
  wait_child "$!"
done
