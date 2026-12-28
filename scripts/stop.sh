#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ ! -f "$CLEANER_WS/demo.pid" ]]; then
    echo 'The demo is not running through this helper.'
    exit 0
fi
demo_pid="$(cat "$CLEANER_WS/demo.pid")"
if ! cleaner_is_demo_pid "$demo_pid"; then
    echo 'The recorded demo process is no longer running.'
    exit 0
fi
kill -INT -- "$demo_pid"
for _ in {1..60}; do
    if ! cleaner_is_demo_pid "$demo_pid"; then
        echo 'Demo stopped.'
        exit 0
    fi
    sleep 0.25
done
echo 'Stop requested; the demo is still shutting down.' >&2
exit 1
