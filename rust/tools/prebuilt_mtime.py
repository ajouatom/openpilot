#!/usr/bin/env python3
"""Keep cargo's cached build fresh across fresh checkouts (prebuilt_build.sh).

GitHub's runner checks out every commit anew, so every file's mtime is the
checkout time, newer than every cached build output. cargo decides by mtime,
so every path crate (the workspace and rust/vendor) rebuilt on every commit
even when the restored target cache already held it.

The previous build stored `git ls-files -s` (mode, blob, path) next to its
outputs. Every file whose entry is unchanged since then gets an old fixed
mtime, and so does every directory with no added, changed or removed entry
below it. Everything else keeps the checkout time, so cargo rebuilds exactly
what changed. Content decides, not commit order, so a cache from any commit
is safe. Files outside git (the SDK) are not touched.

  prebuilt_mtime.py ROOT INDEX
"""
import os
import subprocess
import sys

# Older than any cached build output, newer than 0 so no tool reads it as unset.
OLD = 1577836800  # 2020-01-01 UTC


def entries(text):
  table = {}
  for record in text.split('\0'):
    if not record:
      continue
    stat, path = record.split('\t', 1)
    table[path] = stat
  return table


def main(argv):
  root, index = argv[1], argv[2]
  with open(index, encoding='utf-8', errors='surrogateescape') as f:
    previous = entries(f.read())
  current = entries(subprocess.run(['git', '-C', root, 'ls-files', '-s', '-z'], check=True,
                                   capture_output=True).stdout.decode('utf-8', 'surrogateescape'))
  changed = {path for path in previous.keys() | current.keys() if previous.get(path) != current.get(path)}
  def ancestors(paths):
    found = set()
    for path in paths:
      parent = os.path.dirname(path)
      while parent not in found:
        found.add(parent)
        if not parent:
          break
        parent = os.path.dirname(parent)
    return found

  dirty = ancestors(changed)
  files = directories = 0
  for path in current.keys() - changed:
    full = os.path.join(root, path)
    if os.path.lexists(full):
      os.utime(full, (OLD, OLD), follow_symlinks=False)
      files += 1
  for directory in ancestors(current) - dirty:
    full = os.path.join(root, directory)
    if os.path.isdir(full) and not os.path.islink(full):
      os.utime(full, (OLD, OLD))
      directories += 1
  print(f'cache mtimes: {len(changed)} changed entries keep the checkout time; '
        f'{files} files and {directories} directories set back')


if __name__ == '__main__':
  main(sys.argv)
