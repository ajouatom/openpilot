#!/usr/bin/env bash
# Keeps the recovery page on port 6999 from early in the boot, also when the build
# or openpilot fails. It needs nothing that is built on the device, and nothing here
# is shared with the web on 7000, so a fault there cannot take this page down too.
set -uo pipefail
previous=$(umask)
umask 077
repo=${1:-/data/openpilot}
python=${2:-python3}
root=${CARROT_RECOVERY_ROOT:-/data/carrot}
delivery=openpilot/selfdrive/carrot/web_prebuilt/aarch64
package="$repo/$delivery"
trust="$root/trust/7000"
export CARROT_WEB_CORES="${CARROT_WEB_CORES:-0,1,2}"
stopping=0
child=
trap 'stopping=1' INT TERM

# The launcher can start this more than once per boot.
exec 7>"${CARROT_RECOVERY_LOCK:-/tmp/carrot_recovery.lock}" || exit 1
flock -n 7 || exit 0

rest() {
  sleep "$1" 7>&- &
  wait "$!"
}

# Hash and run the same file, even if an update replaces it in between.
open_pinned() {
  local pin hash
  [[ -f $1 && ! -L $1 && -x $1 && -f $2 && ! -L $2 && $(wc -c < "$2") == 65 ]] || return 1
  IFS= read -r pin < "$2" && [[ $pin =~ ^[0-9a-f]{64}$ ]] || return 1
  exec 8<"$1" || return 1
  hash=$(sha256sum /proc/self/fd/8) && [[ ${hash%% *} == "$pin" ]]
}

# The program of the checkout, only when it is the one that was committed.
from_checkout() {
  git -C "$repo" cat-file blob "HEAD:$delivery/selector.sha256" 2>/dev/null |
    cmp -s - "$package/selector.sha256" || return 1
  open_pinned "$package/package/carrot-web" "$package/selector.sha256"
}

# The copy that the web on 7000 keeps for a damaged checkout.
from_copy() {
  [[ ! -L $root && ! -L $root/trust && ! -L $trust ]] || return 1
  open_pinned "$root/bootstrap/7000/carrot-web" "$trust/bootstrap.sha256"
}

address() {
  local index dev family cidr more ip wired=
  while read -r index dev family cidr more; do
    ip=${cidr%/*}
    [[ $family == inet && $ip =~ ^(10\.[0-9]+|172\.(1[6-9]|2[0-9]|3[01])|192\.168)\.[0-9]+\.[0-9]+$ ]] || continue
    case "$dev" in
      wlan0) printf '%s' "$ip"; return 0 ;;
      eth[0-9]*|en*) wired=${wired:-$ip} ;;
    esac
  done < <(ip -o -4 addr show up scope global 2>/dev/null)
  printf '%s' "$wired"
}

end_child() {
  [[ -n $child ]] || return 0
  kill -TERM "$child" 2>/dev/null
  for (( try = 0; try < 50; try++ )); do
    kill -0 "$child" 2>/dev/null || break
    sleep 0.1 7>&-
  done
  kill -KILL "$child" 2>/dev/null
  wait "$child" 2>/dev/null
  child=
}

# Runs the open program on the present address and follows it to a new one.
serve() {
  local ip= bound=
  while (( !stopping )); do
    ip=$(address)
    if [[ -n $child ]] && ! kill -0 "$child" 2>/dev/null; then
      wait "$child" 2>/dev/null
      child=
      return 1
    fi
    if [[ -n $ip && $ip != "$bound" ]]; then
      end_child
      /proc/self/fd/8 recovery "$ip" 7>&- &
      child=$!
      bound=$ip
    fi
    rest 3
  done
}

failed=0
while (( !stopping )); do
  since=$SECONDS
  # The two take turns, so a program that cannot run gives way to the other.
  if (( failed % 2 )); then
    from_copy && serve
  else
    from_checkout && serve
  fi
  (( stopping )) && break
  (( SECONDS - since < 60 ? failed++ : (failed = 0) ))
  (( failed < 4 )) || break
  echo "[carrot_recovery] the page on 6999 is not running" >&2
  rest 1
done
end_child
(( !stopping )) || exit 0
echo "[carrot_recovery] returning to the Python page" >&2
exec 8<&-
umask "$previous"
cd "$repo" && exec "$python" openpilot/selfdrive/carrot/recovery/server.py --port 6999 7>&-
