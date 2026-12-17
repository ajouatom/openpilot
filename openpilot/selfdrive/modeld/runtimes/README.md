The optional Scarab policy uses the unmodified tinygrad source archive at
`9ae5c0bd3d41b172e156ad3298b7be17d9321afe`, the revision pinned by upstream
openpilot's Scarab merge. `cheddar_runtime.py` verifies its SHA-256 before
extracting it into the ignored model build directory. The archive includes
tinygrad's MIT license and upstream sources.

The compiler and internal policy worker select this runtime before importing
tinygrad. CD210, driver monitoring and legacy external-model compilation continue to
use `tinygrad_repo`; downloaded external models retain their own runtime pins.
This keeps serialized artifacts and runtime APIs paired without replacing the
runtime used by unrelated inference processes.
