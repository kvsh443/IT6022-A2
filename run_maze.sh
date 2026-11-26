#!/usr/bin/env bash
exec bash "$(dirname "$0")/tb3_nav_eval/scripts/demo.sh" --world maze --strategy tangent --patrol false
