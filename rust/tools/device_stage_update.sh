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
    --detach) mode=detach; shift ;;
    --ff-only) mode=ff; shift ;;
    *) echo "unsupported update option: $1" >&2; exit 2 ;;
  esac
done
[[ -n $root && -n $target ]] || { echo 'update needs --root and --target' >&2; exit 2; }
cd "$root"
# AGNOS 20.8 has no git-lfs, and the post-checkout hook it left in the clone
# then makes a git switch that worked report a failure.
git() { command git -c core.hooksPath=/dev/null "$@"; }
shallow=$(git rev-parse --is-shallow-repository)
# A shallow clone takes the commit alone: without --depth a merged line brings
# its whole history, and each tag its own tree.
depth=
[[ $shallow == true ]] && depth='--no-tags --depth=1'
git cat-file -e "$target^{commit}" 2>/dev/null || git fetch $depth origin "$target"
# A branch picked by name follows the remote, as carrot's own branch change
# does (checkout -B b origin/b); the local copy of a branch left earlier is old.
if [[ -n $branch && $target != HEAD ]] &&
  remote=$(git rev-parse -q --verify "refs/remotes/origin/$branch^{commit}") &&
  [[ $(git rev-parse "$target^{commit}") == $(git rev-parse -q --verify "refs/heads/$branch^{commit}") ]]; then
  target=$remote
fi
# Without a compiler a version of this branch runs only from its prebuilt release.
# Moving to one that has none leaves the comma without openpilot.
commit=$(git rev-parse "$target^{commit}")
if [[ -f /AGNOS && ! -x /usr/bin/gcc && ! -x ${OPENPILOT_BUILD_STORE:-/data/openpilot-build}/agnos19/bin/gcc &&
      $commit != $(git rev-parse HEAD) ]] &&
  git show "$commit:rust/tools/device_prebuilt.py" 2>/dev/null | grep -q joongyu-bin- &&
  ! curl -q -fsSL --proto =https --max-time 20 --output /dev/null \
    "https://api.github.com/repos/ajouatom/openpilot/releases/tags/joongyu-bin-$commit"; then
  echo "No prebuilt release found for ${commit:0:9}, and this comma cannot build it. Not updated; try again later." >&2
  exit 1
fi
if [[ -n $branch ]]; then
  git switch -C "$branch" "$target"
elif [[ $mode == detach ]]; then
  git switch --detach "$target"
elif [[ $mode == ff && $shallow == true ]] && ! git merge-base --is-ancestor HEAD "$target" &&
  current=$(git symbolic-ref -q --short HEAD) &&
  remote=$(git config "branch.$current.remote" || echo origin) && [[ $remote != . ]] &&
  git fetch -q --no-tags --depth=1 "$remote" "$(git rev-parse HEAD)"; then
  # A pull on a shallow clone fetched the update at depth 1, so no history links
  # it to HEAD and a fast-forward cannot be shown. A HEAD its server has (the
  # fetch above, which also cuts HEAD's history here) carries no local commit:
  # its branch moves onto the update, and local edits stay or stop it as they
  # would a merge. A local commit is refused below, also one at the cut
  # (device_cleanup.sh cuts at HEAD when a stash is kept).
  git switch -C "$current" "$target"
else
  git merge --ff-only "$target"
fi
