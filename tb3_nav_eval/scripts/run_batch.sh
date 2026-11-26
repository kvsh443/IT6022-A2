#!/usr/bin/env bash
OUT=${OUT:-/ws/results/batch}
SCRIPT=/ws/src/tb3_nav_eval/scripts/run_one.sh
LOG=$OUT/batch.log
mkdir -p "$OUT"

one() {
  local study=$1 world=$2 strategy=$3 heading=$4 speed=$5 safe=$6 rep=$7 limit=$8
  local id="${study}_${world}_${strategy}_${heading}_v${speed}_d${safe}_r${rep}"
  if [ -f "$OUT/runs.csv" ] && grep -q "^$id," "$OUT/runs.csv"; then
    return
  fi
  echo "$(date +%T) start $id" >> "$LOG"
  bash "$SCRIPT" world:=$world strategy:=$strategy heading_source:=$heading max_linear:=$speed \
    safe_distance:=$safe rep:=$rep run_id:=$id timeout:=$limit results_dir:=$OUT > /tmp/run.out 2>&1
  if grep -q "^$id," "$OUT/runs.csv" 2>/dev/null; then
    echo "$(date +%T) done $id" >> "$LOG"
  else
    echo "$(date +%T) NORESULT $id" >> "$LOG"
  fi
}

STRATEGIES="gap apf bug2"
REPS="0 1 2"
for r in $REPS; do
  for w in open cluttered trap; do
    for s in $STRATEGIES; do one base $w $s imu 0.18 0.35 $r 300; done
  done
done
for r in $REPS; do
  for s in $STRATEGIES; do
    for v in 0.10 0.22; do one speed cluttered $s imu $v 0.35 $r 300; done
    for d in 0.25 0.50; do one safe cluttered $s imu 0.18 $d $r 300; done
    one heading cluttered $s odom 0.18 0.35 $r 300
    one lowwall lowwall $s imu 0.18 0.35 $r 300
  done
  one office office gap imu 0.18 0.35 $r 300
  one topo topo gap imu 0.18 0.35 $r 300
done
echo "$(date +%T) finished" >> "$LOG"
