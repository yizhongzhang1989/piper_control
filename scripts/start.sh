#!/usr/bin/env bash
# Convenience CLI; driver startup remains an explicit separate operation.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
piper_backend="${1:-sim}"
if [[ $# -gt 0 ]]; then shift; fi
source scripts/env.sh
exec "${PIPER_CONTROL_PYTHON:-$PWD/.venv/bin/python}" -m piper_control --backend "$piper_backend" --ros "$@"
