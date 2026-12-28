#!/usr/bin/env bash
# A power cut can stop an update while Git writes the files. Carrot Web records
# each move of the checkout first. Finish it here, before anything is built from
# half old and half new files. The caller holds the checkout lock.
# Exit status: 0 nothing to finish, 10 files changed, 1 not possible.
set -uo pipefail
repo=$1
dir=$(git -C "$repo" rev-parse --absolute-git-dir 2>/dev/null) || exit 0
record=$dir/carrot-update
[[ -f $record && ! -L $record ]] || exit 0

run() {
  git -C "$repo" -c core.hooksPath=/dev/null -c core.fsync=all -c submodule.recurse=false \
    -c gc.auto=0 -c maintenance.auto=false "$@"
}

forget() { rm -f -- "$record" && sync -f "$dir"; }

keys=(carrot-update from from-branch branch old target)
values=()
for key in "${keys[@]}"; do
  read -r name value || break
  [[ $name == "$key" ]] && values+=("$value") || break
done < "$record"
sha='^([0-9a-f]{40}|[0-9a-f]{64})$'
branch='^[^-[:space:]][^[:space:]]*$'
valid() { [[ $1 == - || $1 =~ $branch ]] && { [[ $1 == - ]] || run check-ref-format --branch "$1" >/dev/null 2>&1; }; }
if [[ ${#values[@]} != 6 || ${values[0]} != 1 || ! ${values[1]} =~ $sha || ! ${values[5]} =~ $sha ||
      ! ( ${values[4]} == - || ${values[4]} =~ $sha ) ]] || ! valid "${values[2]}" || ! valid "${values[3]}"; then
  # The record is complete before the first file changes.
  echo "[update] ignoring an unreadable update record"
  forget
  exit
fi
from=${values[1]} from_branch=${values[2]} to_branch=${values[3]} old=${values[4]} target=${values[5]}
head=$(run rev-parse -q --verify HEAD 2>/dev/null || true)
if [[ -n $head && $head != "$from" && $head != "$target" ]]; then
  echo "[update] ignoring an update record from before another Git operation"
  forget
  exit
fi

# Our own Git children keep the checkout lock until they exit. Only a command
# someone started by hand could still own one of these files.
git_runs() { grep -qsE '^git(-|$)' /proc/[0-9]*/comm; }
for _ in {1..50}; do
  git_runs || break
  sleep 0.1
done
if ! git_runs; then
  find "$dir" -maxdepth 1 -type f -name '*.lock' -delete
  find "$dir/refs" -type f -name '*.lock' -delete
fi
run ls-files >/dev/null 2>&1 || { rm -f -- "$dir/index"; run read-tree "$from"; }

# These start the next boot and this repair. Put them on disk before the rest.
starters=(launch_openpilot.sh launch_env.sh launch_chffrplus.sh scripts/finish_update.sh)

move() {
  if [[ $1 == - ]]; then
    run update-ref --no-deref HEAD "$2" || return
  else
    # A new branch file can be empty after a power cut.
    [[ -s $dir/refs/heads/$1 ]] || rm -f -- "$dir/refs/heads/$1"
    run update-ref "refs/heads/$1" "$2" && run symbolic-ref HEAD "refs/heads/$1" || return
  fi
  for file in "${starters[@]}"; do run checkout -q "$2" -- "$file" 2>/dev/null; done
  sync -f "$repo" && run reset -q --hard "$2" && sync -f "$repo"
}

if run cat-file -e "$target^{commit}" 2>/dev/null && move "$to_branch" "$target"; then
  echo "[update] finished the interrupted update to ${target:0:9}"
elif run read-tree "$target" 2>/dev/null; move "$from_branch" "$from"; then
  if [[ $to_branch != - && $to_branch != "$from_branch" ]]; then
    if [[ $old == - ]]; then run update-ref -d "refs/heads/$to_branch"; else run update-ref "refs/heads/$to_branch" "$old"; fi
  fi
  echo "[update] returned to ${from:0:9} after an interrupted update"
else
  echo "[update] could not finish the interrupted update"
  exit 1
fi
forget && exit 10
exit 1
