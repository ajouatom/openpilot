#!/usr/bin/env bash
# The selector owns the watchdog lock, release verification and rollback.
# Keep this small entry alive for restart.sh and Wi-Fi lease changes.
set -uo pipefail
umask 077
repo=${1:-/data/openpilot}
mode=${2:-external}
case "$mode" in
  external) export CARROT_WEB_EXTERNAL=1 ;;
  manager) export CARROT_WEB_EXTERNAL=0 ;;
  *) exit 2 ;;
esac
root=/data/carrot
trust="$root/trust/7000"
delivery=openpilot/selfdrive/carrot/web_prebuilt/aarch64
package="$repo/$delivery"
export CARROT_WEB_CORES="${CARROT_WEB_CORES:-0,1,2}" CARROT_WEB_WATCHDOG_PID=$$
stopping=0
trap 'stopping=1' INT TERM

# Only use metadata from the same committed delivery. Never replace an
# existing trust anchor, including on concurrent first launches.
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
    kill -TERM "$pid" 2>/dev/null || :
    wait "$pid" 2>/dev/null || :
  fi
  return "$rc"
}

prepare() {
  local commit file build
  commit=$(git -C "$repo" rev-parse HEAD) || return 1
  for file in selector.sha256 current.pub build-id; do
    [[ -f $package/$file && ! -L $package/$file ]] &&
      git -C "$repo" cat-file blob "$commit:$delivery/$file" | cmp -s - "$package/$file" || return 1
  done
  [[ $(wc -c < "$package/current.pub") == 32 && $(wc -c < "$package/build-id") == 41 ]] || return 1
  IFS= read -r build < "$package/build-id" && [[ $build =~ ^[0-9a-f]{40}$ ]] || return 1
  selector "$package/package/carrot-web" "$package/selector.sha256" || return 1
  mkdir -p "$trust" && publish_once "$package/current.pub" "$trust/current.pub" || return 1
  # These records are only a staging hint. Native admission verifies every
  # selected release and will not replay an interrupted or failed attempt.
  if ! grep -Fqs "\"build\":\"${build}-aarch64-candidate\"" "$root"/{next,trying,attempted,stable}-7000.json; then
    /proc/self/fd/8 device install &
    wait_child "$!" || return 1
  fi
  if [[ ! -e $trust/bootstrap.sha256 ]] &&
     cmp -s /proc/self/fd/8 "$root/bootstrap/7000/carrot-web"; then
    publish_once "$package/selector.sha256" "$trust/bootstrap.sha256" || return 1
  fi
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

[[ ! -L $root && ! -L $root/trust && ! -L $trust ]] || exit 1
if ! prepare; then
  (( stopping )) && exit 0
  echo "[carrot_web] using the installed bootstrap selector" >&2
  selector "$root/bootstrap/7000/carrot-web" "$trust/bootstrap.sha256" || exit 1
fi

# No fixed or wildcard bind. Wait for DHCP and reselect on lease changes.
child=
bound=
while (( !stopping )); do
  ip=$(address)
  if [[ -n $child ]] && ! kill -0 "$child" 2>/dev/null; then
    # A second owner exits cleanly. Only retry a failed bind if the
    # address changed between discovery and the selector's lease check.
    wait_child "$child" && exit 0
    [[ $ip != "$bound" ]] || exit 1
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
    check_pin || exit 1
    /proc/self/fd/8 device "$ip" "$mode" &
    child=$!
    bound=$ip
  fi
  sleep 3 &
  wait_child "$!"
done
if [[ -n $child ]]; then wait_child "$child"; fi
exit 0
