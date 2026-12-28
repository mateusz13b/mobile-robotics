#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
cleaner_source_workspace
exec python3 "$CLEANER_SCRIPT_DIR/set-goal.py" "$@"
