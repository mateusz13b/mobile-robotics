#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
cleaner_source_ros
mkdir -p "$CLEANER_WS"
cd "$CLEANER_WS"
colcon build --base-paths "$CLEANER_REPO/src" --parallel-workers 2 "$@"
