#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ $# -ne 1 ]]; then
    echo 'Usage: bash mission.sh start|pause|resume|stop' >&2
    exit 2
fi
case "$1" in
    start|pause|resume|stop) mission_command="$1" ;;
    *) echo 'Mission command must be start, pause, resume or stop.' >&2; exit 2 ;;
esac
cleaner_source_workspace
exec timeout 15s ros2 service call "/mission/$mission_command" std_srvs/srv/Trigger '{}'
