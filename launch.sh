#!/usr/bin/env bash
set -euo pipefail
exec python3 "$(dirname -- "$0")/lab3/track1/field_launch.py" "$@"
