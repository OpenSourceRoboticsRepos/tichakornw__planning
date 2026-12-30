#!/usr/bin/env bash
# Headless demo: authors' examples, authors' plot, independent optimality check.
set -uo pipefail
cd /opt/planning
out="${OUT_DIR:-/out}"
ok=1
step() { echo "[demo] $1"; shift; "$@" || { echo "[demo]   exit code $?"; ok=0; }; }
dump() { timeout 600 ./build/oracle_dump "$@" >> "$out/demo_instances.jsonl"; }
: > "$out/demo_instances.jsonl"
step "complete synthesis, obstacle avoidance" timeout 120 ./build/avoidance
step "RRT* with a rulebook, 2000 iterations" timeout 300 ./build/navigation
cp results/*.json "$out/"
step "authors' plot of the path" python3 script/plot_navigation.py results/navigation_rulebook.json \
  results/world.json --no-show --save "$out/demo_navigation.png"
step "authors' random scenarios" dump random 90 1
step "authors' grid, sizes 5 to 9" dump grid 5 1
step "avoidance, refinements 0 to 2" dump avoidance 3 1
step "seeded total orders with max rules" dump chain_max 90 1
step "independent optimality check" python3 docker/oracle_check.py "$out/demo_instances.jsonl"
step "avoidance figure" python3 docker/plot_avoidance.py results/result_avoidance.json "$out/demo_avoidance.png"
if [ "$ok" = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
