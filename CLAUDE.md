# CLAUDE.md

## What it is
C++20 code for "Formal Specification and Control Synthesis of Autonomous Robots Using Rulebooks" (T-RO 2026).
Rules have costs (additive `RuleSum` or worst-case `RuleMax`); a `Rulebook` orders the rules by a preorder.

## Build and run
`make all` (Debug, asserts active) gives `build/{grid,navigation,avoidance,test_suite,planner}`.
Run from the repository root: outputs go to `results/`. `build/test_suite --list` names the tests.

## Architecture
- `RulebookCost::operator<=` is the preorder; `RulebookCost::rulebook` is one global rulebook per process.
- `RulebookPlanner::getOptimalPlan`: single strategy, total order only; reduces the graph rule by rule.
- `RulebookPlanner::getOptimalPlans` -> `WeightedGraph::getOptimalPaths`: complete synthesis, label correcting.
- `RRTStarPlanner` + `ScenarioNavigation`: sampling-based planning with a rulebook cost.
- `ScenarioGrid`, `ScenarioAvoidance`, `ScenarioRandom`: discrete examples.

## Known points (commit a8a1e5b)
- `navigation --classical` does not end: the goal cannot be reached under its hard constraints and the retry loop has no counter increment.
- `avoidance` reads `--n`, not the `-n` of the README.
- The path cost saved by `navigation` leaves out the last edge.

## Docker (added by the replication)
`docker build -t osrr/tichakornw__planning:demo . && docker run --init --rm -v "$PWD/out:/out" osrr/tichakornw__planning:demo`
`docker/run_demo.sh` runs the examples and `docker/oracle_check.py`, an independent optimality check of the
plans written by `docker/oracle_dump.cpp`. `docker/nav_check.py` recomputes navigation costs.
