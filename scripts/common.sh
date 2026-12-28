#!/usr/bin/env bash
# Shared paths and setup for the command-line helpers.
set -eo pipefail

CLEANER_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CLEANER_REPO="$(cd -- "$CLEANER_SCRIPT_DIR/.." && pwd)"
CLEANER_WS="$(realpath -m -- "${CLEANER_WS:-/opt/autonomous_cleaner_ws}")"

case "$CLEANER_WS" in
    "$CLEANER_REPO"|"$CLEANER_REPO"/*)
        echo 'Choose a build workspace outside the repository.' >&2
        exit 2
        ;;
    /mnt/u|/mnt/u/*)
        echo 'Keep build/install/log on the Linux filesystem, not on U:.' >&2
        exit 2
        ;;
esac

cleaner_source_ros() {
    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        echo 'ROS 2 Humble was not found at /opt/ros/humble.' >&2
        exit 2
    fi
    source /opt/ros/humble/setup.bash
}

cleaner_source_workspace() {
    cleaner_source_ros
    if [[ ! -f "$CLEANER_WS/install/setup.bash" ]]; then
        echo "Build the project first: bash $CLEANER_SCRIPT_DIR/build.sh" >&2
        exit 2
    fi
    source "$CLEANER_WS/install/setup.bash"
}

cleaner_is_demo_pid() {
    local pid="$1"
    [[ "$pid" =~ ^[0-9]+$ ]] || return 1
    [[ -r "/proc/$pid/cmdline" ]] || return 1
    local command_line
    command_line="$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)"
    [[ "$command_line" == *'cleaner_bringup demo.launch.py'* ]]
}
