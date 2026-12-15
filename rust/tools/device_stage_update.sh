#!/usr/bin/env bash
# The next start compiles what changed, so an update is only the Git operation.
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
cd "$root"
if [[ $mode == --ff-only ]]; then
  [[ -z $branch ]] || { echo '--ff-only updates the current branch' >&2; exit 2; }
  git symbolic-ref --quiet HEAD >/dev/null ||
    { echo 'Select a local branch before pulling' >&2; exit 1; }
  commit=$(git rev-parse --verify --end-of-options "$target^{commit}")
  git --no-replace-objects merge-base --is-ancestor HEAD "$commit" ||
    { echo 'Cannot fast-forward to the selected commit' >&2; exit 1; }
  exec git --no-replace-objects merge --ff-only --no-autostash -- "$commit"
fi

commit=$(git rev-parse --verify --end-of-options "$target^{commit}")
if [[ -n $branch ]]; then
  git check-ref-format --branch "$branch" >/dev/null
  if existing=$(git rev-parse -q --verify "refs/heads/$branch^{commit}"); then
    [[ $existing == "$commit" ]] ||
      { echo "Local branch $branch has a different commit; switch to it and pull separately" >&2; exit 1; }
    git switch -- "$branch"
  elif reference=$(git rev-parse --symbolic-full-name --verify --end-of-options "$target") &&
    [[ $reference == refs/remotes/* ]]; then
    git switch --track -c "$branch" -- "$reference"
  else
    git switch -c "$branch" -- "$commit"
  fi
elif [[ $mode == --detach ]]; then
  git switch --detach -- "$commit"
else
  git --no-replace-objects merge --ff-only --no-autostash -- "$commit"
fi
