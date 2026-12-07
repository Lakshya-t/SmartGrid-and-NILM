#!/usr/bin/env bash
# ==============================================================================
# env_firmware.sh - Activate local Zephyr RTOS build & flash environment.
# Usage: `source env_firmware.sh` from the repository root before running `west`.
# Exports ZEPHYR_SDK_INSTALL_DIR, ZEPHYR_BASE, and prepends .venv-firmware.
# ==============================================================================
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ZEPHYR_SDK_INSTALL_DIR="$PROJECT_ROOT/toolchain"
export ZEPHYR_BASE="$PROJECT_ROOT/zephyr"
# Activate Python virtual environment containing `west`, `pyelftools`, etc.
source "$PROJECT_ROOT/.venv-firmware/bin/activate"
export PATH="$PROJECT_ROOT/.venv-firmware/bin:$PATH"
echo "=== Zephyr Firmware Environment Activated ==="
echo "Board target: nucleo_f446re"
echo "SDK Toolchain: $ZEPHYR_SDK_INSTALL_DIR"
