#!/bin/bash
# Explicit entrypoint in the separate staging artifact; never the image default.
set -eo pipefail
trap 'status=$?; if (( status != 0 )); then printf "STAGING_ENTRYPOINT_FAILED; ERROR_AT=gateway-staging-entrypoint.sh:%s; EXIT_CODE=%s; STATE_PRESERVED\n" "$LINENO" "$status" >&2; fi' EXIT
if [[ $# == 0 || ( $# == 1 && $1 == --help ) ]]; then
    echo 'SB02C_WAIT_ONLY / G1_CONNECT_ONLY / G4_WAIT_1S_ONLY staging NOT_STARTED. Explicit --verify/--run --authorization ABS_PATH --config ABS_PATH --state-mount ABS_PATH --media-mount ABS_PATH required.'
    exit 0
fi
case "$1" in
    --verify|--run) ;;
    *) echo 'STAGING_ARGUMENTS_INVALID' >&2; exit 64 ;;
esac
unset PYTHONHOME PYTHONPATH VIRTUAL_ENV
export PATH=/opt/robot-gateway/venv/bin:/usr/bin:/bin
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source /opt/robot-gateway/install/local_setup.bash >/dev/null 2>&1
exec /opt/robot-gateway/venv/bin/python -B /opt/robot-gateway/staging/gateway_staging.py "$@"
