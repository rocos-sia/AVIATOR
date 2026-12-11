#!/usr/bin/env bash
set -Eeuo pipefail
AVIATOR_HAND_IP_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
exec "${UI_PYTHON:-/usr/bin/python3}" "$AVIATOR_HAND_IP_ROOT/tools/hand_ip_config/ui.py" "$@"
