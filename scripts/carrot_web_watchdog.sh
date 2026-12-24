#!/usr/bin/env bash
# The selector owns the watchdog lock, release verification and rollback.
# Keep this small entry alive for restart.sh and Wi-Fi lease changes.
set -uo pipefail
umask 077
repo=${1:-/data/openpilot}
mode=${2:-external}
# A server of the Python web's watchdog inherits its lock. Never keep it alive.
exec 9>&-
case "$mode" in
  external) export CARROT_WEB_EXTERNAL=1 ;;
  manager) export CARROT_WEB_EXTERNAL=0 ;;
  *) exit 2 ;;
esac
root=/data/carrot
lock=/tmp/carrot_web_watchdog.lock
trust="$root/trust/7000"
delivery=openpilot/selfdrive/carrot/web_prebuilt/aarch64
package="$repo/$delivery"
export CARROT_WEB_CORES="${CARROT_WEB_CORES:-0,1,2}" CARROT_WEB_WATCHDOG_PID=$$
stopping=0
trap 'stopping=1' INT TERM

# Only use metadata from the same committed delivery. Never replace the digest
# of the recovery copy, including on concurrent first launches.
publish_once() {
  local tmp
  [[ ! -L $2 ]] || return 1
  if [[ ! -e $2 ]]; then
    tmp=$(mktemp "$trust/.new.XXXXXX") || return 1
    if cat "$1" > "$tmp"; then ln -T "$tmp" "$2" 2>/dev/null || :; fi
    rm -f "$tmp"
  fi
  [[ -f $2 && ! -L $2 ]] && cmp -s "$1" "$2"
}

# Hash and execute the same inode, even if an updater replaces the checkout.
check_pin() {
  local hash
  hash=$(sha256sum /proc/self/fd/8) && [[ ${hash%% *} == "$pin" ]]
}

selector() {
  [[ -f $1 && ! -L $1 && -x $1 && -f $2 && ! -L $2 && $(wc -c < "$2") == 65 ]] || return 1
  IFS= read -r pin < "$2" && [[ $pin =~ ^[0-9a-f]{64}$ ]] || return 1
  exec 8<"$1" || return 1
  check_pin
}

wait_child() {
  local pid=$1 rc=0
  if (( !stopping )); then wait "$pid" || rc=$?; fi
  if (( stopping )); then
    # Never wait for a child that is gone already. When it ends together with the
    # signal, bash forgets that it did and this would wait for the server instead.
    kill -TERM "$pid" 2>/dev/null && wait "$pid" 2>/dev/null
  fi
  return "$rc"
}

prepare() {
  local commit file build
  commit=$(git -C "$repo" rev-parse HEAD) || return 1
  for file in selector.sha256 build-id; do
    [[ -f $package/$file && ! -L $package/$file ]] &&
      git -C "$repo" cat-file blob "$commit:$delivery/$file" | cmp -s - "$package/$file" || return 1
  done
  [[ $(wc -c < "$package/build-id") == 41 ]] || return 1
  IFS= read -r build < "$package/build-id" && [[ $build =~ ^[0-9a-f]{40}$ ]] || return 1
  selector "$package/package/carrot-web" "$package/selector.sha256" || return 1
  mkdir -p "$trust" || return 1
  # Only the native selector interprets the queue and the good/previous pair.
  /proc/self/fd/8 device install "$build" &
  wait_child "$!" || return 1
  if [[ ! -e $trust/bootstrap.sha256 ]] &&
     cmp -s /proc/self/fd/8 "$root/bootstrap/7000/carrot-web"; then
    publish_once "$package/selector.sha256" "$trust/bootstrap.sha256" || return 1
  fi
}

# The Python web's watchdog survives a pull and an openpilot relaunch. It keeps the
# owner's lock on descriptor 9 and acts on a signal only after its server has ended.
# Unless it is stopped here, 7000 stays old or dead until the next boot.
replace_legacy() {
  local pid child children try args
  for pid in $(pgrep -f '[c]arrot_web_watchdog[.]sh'); do
    [[ $pid != "$$" && -O /proc/$pid && $(readlink "/proc/$pid/fd/9") == "$lock" ]] || continue
    mapfile -d '' -t args 2>/dev/null < "/proc/$pid/cmdline" || continue
    # Only that one was started with the path of a Python interpreter.
    [[ ${args[0]##*/} == bash && ${args[1]:-} == */carrot_web_watchdog.sh && ${args[3]:-} == */python* ]] || continue
    kill -STOP "$pid" 2>/dev/null || continue
    children=$(pgrep -P "$pid")
    echo "[carrot_web] replacing the Python web watchdog $pid" >&2
    kill -KILL "$pid"
    for child in $children; do
      if [[ $child == "$$" ]]; then
        # Its server ended after the pull and it started this file in its place.
        mode=external
        export CARROT_WEB_EXTERNAL=1
        continue
      fi
      kill -TERM "$child" 2>/dev/null || continue
      for ((try = 0; try < 50; try++)); do
        kill -0 "$child" 2>/dev/null || continue 2
        sleep 0.1
      done
      kill -KILL "$child" 2>/dev/null || :
    done
    # A killed program can hold the lock a moment longer. The selector would take it
    # for a second owner and end for good.
    flock -w 5 "$lock" true || :
  done
}

address() {
  local index dev family cidr rest ip wired=
  while read -r index dev family cidr rest; do
    ip=${cidr%/*}
    [[ $family == inet && $ip =~ ^(10\.[0-9]+|172\.(1[6-9]|2[0-9]|3[01])|192\.168)\.[0-9]+\.[0-9]+$ ]] || continue
    case "$dev" in
      wlan0) printf '%s' "$ip"; return 0 ;;
      eth[0-9]*|en*) wired=${wired:-$ip} ;;
    esac
  done < <(ip -o -4 addr show up scope global 2>/dev/null)
  printf '%s' "$wired"
}

# A pinned program to start with: the one just pulled, or the recovery copy.
choose() {
  [[ ! -L $root && ! -L $root/trust && ! -L $trust ]] || return 1
  prepare && return
  (( !stopping )) || return 1
  echo "[carrot_web] using the installed bootstrap selector" >&2
  selector "$root/bootstrap/7000/carrot-web" "$trust/bootstrap.sha256"
}

# Follow the address until the program gives up. It has then already tried
# every installed version.
supervise() {
  local ip child= bound=
  while (( !stopping )); do
    ip=$(address)
    if [[ -n $child ]] && ! kill -0 "$child" 2>/dev/null; then
      # A second owner exits cleanly. Only retry a failed bind if the
      # address changed between discovery and the selector's lease check.
      wait_child "$child" && exit 0
      [[ $ip != "$bound" ]] || return 1
      child=
      bound=
    fi
    if [[ -n $ip && $ip != "$bound" ]]; then
      if [[ -n $child ]]; then
        kill -TERM "$child" 2>/dev/null || :
        wait_child "$child"
      fi
      (( stopping )) && break
      # DHCP may have taken a long time. Recheck the pinned bytes at launch.
      check_pin || return 1
      /proc/self/fd/8 device "$ip" "$mode" &
      child=$!
      bound=$ip
    fi
    sleep 3 &
    wait_child "$!"
  done
  if [[ -n $child ]]; then wait_child "$child"; fi
}

replace_legacy
pause=5
# No fixed or wildcard bind. Wait for DHCP and reselect on lease changes.
while (( !stopping )); do
  since=$SECONDS
  choose && supervise
  (( stopping )) && break
  # The manager restarts its own child. Nobody else would restart this one, and
  # a later pull, a freed disk or a repaired checkout can still bring 7000 back.
  [[ $mode != manager ]] || exit 1
  (( SECONDS - since < 60 )) || pause=5
  echo "[carrot_web] no version could start, trying again in $pause s" >&2
  # In short steps: a signal that arrives just before a wait only shows after it.
  for (( left = pause; left > 0 && !stopping; left-- )); do
    sleep 1 &
    wait_child "$!"
  done
  (( pause = pause * 2 < 60 ? pause * 2 : 60 ))
done
exit 0
