#!/usr/bin/env bash
# Optional shell convenience. ROS users can source install/setup.bash directly.
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
    printf 'Use: source scripts/env.sh\n' >&2
    exit 1
fi
PIPER_CONTROL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)" || return
# A station overlay already supplies the plugin and messages. An older
# standalone build must not replace that selected implementation.
if [[ -f "$PIPER_CONTROL_ROOT/install/setup.bash" ]] && ! ros2 pkg prefix piper_control >/dev/null 2>&1; then
    source "$PIPER_CONTROL_ROOT/install/setup.bash" || return
fi
if [[ -f "$PIPER_CONTROL_ROOT/.venv/bin/activate" ]]; then
    source "$PIPER_CONTROL_ROOT/.venv/bin/activate" || return
fi
# ROS_DOMAIN_ID is owned by the caller/station. No device is started here.
