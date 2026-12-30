#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# models get lower priority than ui
# - ui is ~5ms
# - modeld is 20ms
# - DM is 10ms
# in order to run ui at 60fps (16.67ms), we need to allow
# it to preempt the model workloads. we have enough
# headroom for this until ui is moved to the CPU.
export QCOM_PRIORITY=12

if [ -z "${AGNOS_VERSION:-}" ]; then
  export AGNOS_VERSION="20.8-carrot-bt1"
fi

export STAGING_ROOT="/data/safe_staging"

# The background updater sources this file from the update and flashes agnos.json when the versions
# differ. Fail there on any other AGNOS: nothing is flashed and the comma stays on its working version.
[[ ! -f /AGNOS || $(cat /VERSION) == "$AGNOS_VERSION" ]]
