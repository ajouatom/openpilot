Upstream Linux v5.15.148 PEAK USB driver, unmodified.

GPL-2.0 source and license; exact provenance and SHA-256 are in sources.json.
Built only for the explicitly selected 5.15.148-tegra experimental profile.
No kernel module binary or vehicle data is included in the release.
On the matched R36.4.7 SD kernel the first local build can be reused. Kbuild
uses KCFLAGS=-ffile-prefix-map=<temporary directory>=. and the cached copy
has debug symbols and .note.gnu.build-id stripped. Two independent builds
on the reference board reproduced the digest pinned in blink_driver.py.
A different kernel build, header configuration, symbol table, sources or
module digest falls back to a local build. No installation in /lib/modules
or initrd modification is needed.
