#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ELF_PATH="${1:-${ROOT_DIR}/build/mspm0_car_25e.elf}"
PROBE_RS="${PROBE_RS:-${HOME}/.local/bin/probe-rs}"
PROBE_ID="${CMSIS_DAP_PROBE:-ef1a:74e5:3581740632}"
PROBE_SPEED_KHZ="${CMSIS_DAP_SPEED_KHZ:-500}"

if [[ ! -x "${PROBE_RS}" ]]; then
    echo "probe-rs not found: ${PROBE_RS}" >&2
    exit 1
fi

if [[ ! -f "${ELF_PATH}" ]]; then
    echo "firmware not found: ${ELF_PATH}" >&2
    exit 1
fi

if pgrep -x picocom >/dev/null; then
    echo "close picocom before using the CMSIS-DAP debug interface" >&2
    exit 1
fi

"${PROBE_RS}" download \
    --probe "${PROBE_ID}" \
    --chip MSPM0G3507 \
    --protocol swd \
    --speed "${PROBE_SPEED_KHZ}" \
    --chip-erase \
    --disable-double-buffering \
    --verify \
    --disable-progressbars \
    "${ELF_PATH}"

"${PROBE_RS}" verify \
    --probe "${PROBE_ID}" \
    --chip MSPM0G3507 \
    --protocol swd \
    --speed "${PROBE_SPEED_KHZ}" \
    --disable-progressbars \
    "${ELF_PATH}"

"${PROBE_RS}" reset \
    --probe "${PROBE_ID}" \
    --chip MSPM0G3507 \
    --protocol swd \
    --speed "${PROBE_SPEED_KHZ}"
