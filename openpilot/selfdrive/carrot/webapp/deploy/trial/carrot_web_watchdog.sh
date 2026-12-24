#!/usr/bin/env bash
# The shared launcher calls this entry in the isolated comparison checkout.
set -eu
cd -P -- "${1:?checkout}"
export CARROT_WEB_EXTERNAL=1 CARROT_WEB_CORES="${CARROT_WEB_CORES:-0,1,2}"
# Keep the watchdog identity that restart.sh targets. Supervision is native.
if [[ -n ${CARROT_WEB_BOOTSTRAP:-} ]]; then
  cd -P -- "${CARROT_WEB_TRIAL:?trial directory}"
  exec -a "$0" "$CARROT_WEB_BOOTSTRAP" trial external
fi
exec -a "$0" "${CARROT_WEB_TRIAL:?trial directory}/current-7000/carrot-web" supervise \
  --host 127.0.0.1 --port "${CARROT_WEB_PORT:?trial port}" \
  --settings "${CARROT_SETTINGS_PATH:-$PWD/openpilot/selfdrive/carrot_settings.json}"
