#!/bin/sh
# One Eigen translation unit needs more than a gigabyte, so C++ compiles run one at a time.
# AGNOS 20.8 has no GCC; use its clang++ there.
cxx=/usr/bin/g++
[ -x "$cxx" ] || cxx=$(command -v clang++-20 || command -v clang++) || exit 127
exec flock "${OPENPILOT_BUILD_STORE:-/data/openpilot-build}/cxx.lock" "$cxx" "$@"
