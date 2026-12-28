#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
cleaner_source_workspace
if [[ -f "$CLEANER_WS/demo.pid" ]]; then
    demo_pid="$(cat "$CLEANER_WS/demo.pid")"
    if cleaner_is_demo_pid "$demo_pid"; then
        echo "The demo is already running (PID $demo_pid). Stop it before restarting." >&2
        exit 1
    fi
fi
cd "$CLEANER_WS"
echo $$ > "$CLEANER_WS/demo.pid"
exec ros2 launch cleaner_bringup demo.launch.py "$@"
