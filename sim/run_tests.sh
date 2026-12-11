#!/bin/sh
# Run every scenario of the unit bench.  Usage: sh sim/run_tests.sh [scenario...]
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
mkdir -p build
iverilog -g2005 -s tb_race -o build/tb_race.vvp sim/tb_race.v rtl/race_timer.v
if [ "$#" -gt 0 ]; then
    list=$*
else
    list="normal overlap ref_uncertain sampling wide_pulse wrap start_guard ref_late stale_lane ref_window ack ledger"
fi
status=0
for scenario in $list; do
    if vvp build/tb_race.vvp +SCENARIO="$scenario" > "build/$scenario.out" 2>&1; then
        printf '%-14s %s\n' "$scenario" "$(tail -n 1 "build/$scenario.out")"
    else
        printf '%-14s %s\n' "$scenario" "FAILED"
        tail -n 5 "build/$scenario.out"
        status=1
    fi
done
exit $status
