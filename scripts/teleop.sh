#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
cleaner_source_workspace
exec ros2 run cleaner_app teleop "$@"
