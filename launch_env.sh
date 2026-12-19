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
  export AGNOS_VERSION="19.8-carrot-bt1"
  # updated sources this file from the incoming checkout. Keep the test
  # image only where it is already installed, never offer it as an upgrade.
  if [[ -f /AGNOS && -r /VERSION && -r /sys/firmware/devicetree/base/model ]] &&
     [[ $(< /VERSION) == 20.8-carrot-bt1 ]]; then
    case "$(tr -d '\000\r\n' < /sys/firmware/devicetree/base/model | tr '[:upper:]' '[:lower:]')" in
      mici|c4|tizi|c3x|"comma mici"|"comma c4"|"comma tizi"|"comma c3x") AGNOS_VERSION=20.8-carrot-bt1 ;;
    esac
  fi
fi

export STAGING_ROOT="/data/safe_staging"
