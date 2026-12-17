#!/usr/bin/env bash
# KA4 uses the on-device build. Preserve preflight for TUNA package targets.
set -euo pipefail
root= target= branch= mode=
while [[ $# -gt 0 ]]; do
  case $1 in
    --stage-update) shift ;;
    --root) root=$2; shift 2 ;;
    --target) target=$2; shift 2 ;;
    --branch) branch=$2; shift 2 ;;
    --detach|--ff-only)
      [[ -z $mode ]] || { echo 'choose one update mode' >&2; exit 2; }
      mode=$1; shift ;;
    *) echo "unsupported update option: $1" >&2; exit 2 ;;
  esac
done
[[ -n $root && -n $target ]] || { echo 'update needs --root and --target' >&2; exit 2; }
helper_dir=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$root"
root=$(pwd -P)
prepare_comma4() {
  [[ -f /AGNOS && $(uname -m) == aarch64 ]] || return 0
  local model manifest=rust/tuna-c4-manifest.json
  model=$(tr -d '\000\r\n' </sys/firmware/devicetree/base/model)
  [[ $model == 'comma mici' || $model == mici ]] || return 0
  if git --no-replace-objects cat-file -e "$commit:$manifest" 2>/dev/null; then
    [[ $(git rev-parse HEAD) != "$commit" ]] || return 0
    local installer=$helper_dir/.tuna-tools/tuna_c4_install.py
    [[ -f $installer ]] || installer=$root/rust/tools/tuna_c4_install.py
    python3 -I -B "$installer" prepare --root "$root" --target "$commit"
  elif git --no-replace-objects cat-file -e "$commit:rust/crates/card/src/brands/hyundai/ka4.rs" 2>/dev/null &&
       git --no-replace-objects cat-file -e "$commit:rust/tools/device_build.sh" 2>/dev/null &&
       git --no-replace-objects show "$commit:launch_openpilot.sh" | grep -Fq 'bash "$RUST_LAUNCH_ROOT/rust/tools/device_build.sh"'; then
    return 0
  elif git --no-replace-objects cat-file -e "$commit:rust/tools/tuna_c4_install.py" 2>/dev/null ||
       { [[ $mode == --ff-only ]] && git --no-replace-objects cat-file -e "HEAD:$manifest" 2>/dev/null; }; then
    echo 'The selected commit has no comma 4 release manifest; source was left unchanged.' >&2
    return 1
  fi
}

if [[ $mode == --ff-only ]]; then
  [[ -z $branch ]] || { echo '--ff-only updates the current branch' >&2; exit 2; }
  git symbolic-ref --quiet HEAD >/dev/null ||
    { echo 'Select a local branch before pulling' >&2; exit 1; }
  commit=$(git rev-parse --verify --end-of-options "$target^{commit}")
  git --no-replace-objects merge-base --is-ancestor HEAD "$commit" ||
    { echo 'Cannot fast-forward to the selected commit' >&2; exit 1; }
  prepare_comma4
  exec git --no-replace-objects merge --ff-only --no-autostash -- "$commit"
fi

commit=$(git rev-parse --verify --end-of-options "$target^{commit}")
if [[ -n $branch ]]; then
  git check-ref-format --branch "$branch" >/dev/null
  if existing=$(git rev-parse -q --verify "refs/heads/$branch^{commit}"); then
    [[ $existing == "$commit" ]] ||
      { echo "Local branch $branch has a different commit; switch to it and pull separately" >&2; exit 1; }
    prepare_comma4
    git switch -- "$branch"
  elif reference=$(git rev-parse --symbolic-full-name --verify --end-of-options "$target") &&
    [[ $reference == refs/remotes/* ]]; then
    prepare_comma4
    git switch --track -c "$branch" -- "$reference"
  else
    prepare_comma4
    git switch -c "$branch" -- "$commit"
  fi
elif [[ $mode == --detach ]]; then
  prepare_comma4
  git switch --detach -- "$commit"
else
  prepare_comma4
  git --no-replace-objects merge --ff-only --no-autostash -- "$commit"
fi
