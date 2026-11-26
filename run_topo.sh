#!/usr/bin/env bash
exec bash "$(dirname "$0")/tb3_nav_eval/scripts/demo.sh" --world topo --patrol false start_node:=5 goal_node:=18
