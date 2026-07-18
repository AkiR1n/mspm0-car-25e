#!/usr/bin/env sh
set -eu

SYSCONFIG_CLI="${SYSCONFIG_CLI:-/opt/ccstudio/ccs/utils/sysconfig_1.26.0/sysconfig_cli.sh}"
MSPM0_SDK_PATH="${MSPM0_SDK_PATH:-$HOME/ti/mspm0_sdk_2_10_00_04}"

exec "$SYSCONFIG_CLI" \
    --product "$MSPM0_SDK_PATH/.metadata/product.json" \
    --device MSPM0G3507 \
    --package "LQFP-64(PM)" \
    --compiler gcc \
    --script SysConfig/mspm0-car-25e.syscfg \
    --output SysConfig
