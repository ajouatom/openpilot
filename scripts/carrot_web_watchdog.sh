#!/usr/bin/env bash
set -u

DIR="${1:-/data/openpilot}"
PY_BIN="${2:-$(command -v python3 || command -v python || true)}"
PID_FILE="${CARROT_WEB_PID_FILE:-/tmp/carrot_web_watchdog.pid}"
LOCK_FILE="${CARROT_WEB_LOCK_FILE:-/tmp/carrot_web_watchdog.lock}"
PORT="${CARROT_WEB_PORT:-7000}"
RESTART_DELAY="${CARROT_WEB_RESTART_DELAY:-2}"

# Carrot branch hook: only the Legacy web implements the Toss log upload target.
# The Modern web's native upload service ignores log_upload_target (dashcam and
# tmux go to the Carrot endpoint) and reads toss_upload_url as a legacy alias of
# web_upload_url. Keep Legacy while the saved web settings select Toss, or hold
# a Toss address without a usable Carrot address. Carrot devices follow upstream.
carrot_web_toss_selected() {
  local state="${CARROT_DATA_DIR:-/data/carrot}/state/web_settings.json"
  # Same precedence as migrate_legacy_carrot_state(): the old copy counts only
  # until the current file exists.
  [[ -f $state ]] || state="$DIR/openpilot/selfdrive/carrot/data/state/web_settings.json"
  [[ -f $state && -n $PY_BIN ]] || return 1
  "$PY_BIN" -I -c '
import json, sys
try:
  with open(sys.argv[1], encoding="utf-8") as f:
    s = json.load(f)
except Exception:
  sys.exit(1)
if not isinstance(s, dict):
  sys.exit(1)
target = s.get("log_upload_target")
if isinstance(target, str) and target.strip().lower() == "toss":
  sys.exit(0)
web, toss = s.get("web_upload_url"), s.get("toss_upload_url")
web_set = isinstance(web, str) and bool(web.strip())
sys.exit(0 if not web_set and isinstance(toss, str) and toss.strip() else 1)
' "$state" 2>/dev/null
}

# The watchdog can start before manager writes defaults. Only an absent setting
# or an explicit 1 selects Modern on a supported device. Keep recovery on Legacy.
if [[ $DIR == /data/openpilot && $PORT == 7000 && -f /AGNOS && -f /TICI &&
      ${CARROT_WEB_FALLBACK:-0} != 1 && -f $DIR/scripts/carrot_web_native.sh &&
      ( ! -e /data/params/d/CarrotWebMode || $(cat /data/params/d/CarrotWebMode 2>/dev/null) == 1 ) ]]; then
  if carrot_web_toss_selected; then
    echo "[carrot_web] Toss upload target is Legacy-only; keeping the Legacy web" >&2
  else
    source "$DIR/scripts/carrot_web_native.sh" "$DIR" external
  fi
fi

if [ -z "$PY_BIN" ]; then
  echo "[carrot_web] python not found"
  exit 1
fi

if command -v flock >/dev/null 2>&1; then
  exec 9>"$LOCK_FILE"
  if ! flock -n 9; then
    echo "[carrot_web] another watchdog already holds ${LOCK_FILE}; exiting"
    exit 0
  fi
fi

existing_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
if [ -n "$existing_pid" ] && [ "$existing_pid" != "$$" ] && kill -0 "$existing_pid" >/dev/null 2>&1; then
  echo "[carrot_web] watchdog pid ${existing_pid} is already running; exiting"
  exit 0
fi

cleanup() {
  current_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ "$current_pid" = "$$" ]; then
    rm -f "$PID_FILE"
  fi
}

printf '%s\n' "$$" > "$PID_FILE"
trap cleanup EXIT
trap 'exit 0' INT TERM
export CARROT_WEB_EXTERNAL=1

while true; do
  # The updater can replace /data/openpilot while this watchdog survives. In
  # that case its cwd points at the deleted checkout, and a logical `cd` can
  # keep using that stale inode when $PWD still has the same path. Re-enter the
  # physical checkout before every launch so Python always starts in the
  # current tree.
  if ! cd -P -- "$DIR"; then
    echo "[carrot_web] checkout unavailable at ${DIR}; retrying in ${RESTART_DELAY}s"
    sleep "$RESTART_DELAY"
    continue
  fi

  echo "[carrot_web] starting external carrot_server on port ${PORT}"
  "$PY_BIN" -m openpilot.selfdrive.carrot.carrot_server --host 0.0.0.0 --port "$PORT"
  rc=$?
  echo "[carrot_web] carrot_server exited rc=${rc}; restarting in ${RESTART_DELAY}s"
  sleep "$RESTART_DELAY"
done
