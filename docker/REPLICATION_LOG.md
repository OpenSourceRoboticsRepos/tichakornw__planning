---
venue: TRO
year: 2026
repo: tichakornw__planning
url: https://github.com/tichakornw/planning
commit: a8a1e5b
paper: Formal Specification and Control Synthesis of Autonomous Robots Using Rulebooks
languages: C++20, Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/ (run_demo.sh, oracle_dump.cpp, oracle_check.py, nav_check.py, plot_avoidance.py)
base_image: ubuntu:22.04
gpu_required: "no"
data: none (scenarios are built in the code)
demo: obstacle avoidance with complete synthesis, RRT* with a rulebook, and an independent optimality check of 188 small instances
run_command: docker build -t osrr/tichakornw__planning:demo . && docker run --init --rm -v "$PWD/out:/out" osrr/tichakornw__planning:demo
result: partial
result_detail: "Both synthesis algorithms exact on every instance checked with additive rules (1203 complete, 1058 single-strategy); grid timing ratio iterated/Dijkstra 0.56-0.58 against 0.56-0.61 in the authors' data (sizes 40-100); but the documented classical RRT* baseline never ends, because its goal is unreachable"
fixes: none in the authors' code; LaTeX packages added for the plots; bounded retry and a clearance-0 variant used only in a separate test of the classical baseline
image_size: 1.55 GB
build_minutes: 2
work_minutes: 55
date: "2026-12-30"
---

## Summary

The code builds unmodified and its two main algorithms are correct on every instance checked against independent code. The grid timing comparison agrees with the authors' own data. One documented part does not work: `navigation --classical`, with or without `--stats`, never ends. The result is therefore `partial`, by a criterion written before the first run (C5 fails, the others hold).

The paper is closed access and no preprint was found. Only the abstract was read, so **no paper figure or table could be compared**. The reference values are the two timing files in `tests/`.

## Repository

Rules have an additive (`RuleSum`) or a worst-case (`RuleMax`) cost, and a rulebook orders them by a preorder. `getOptimalPlan` finds one optimal plan for a total order, `getOptimalPlans` finds all of them, and `RRTStarPlanner` handles continuous states. Commit of 2026-04-22, MIT.

## Steps

1. Wrote the criterion, then built with `make all` on Ubuntu 22.04 (GCC 11.4, Debug). The first image build failed because our own demo script was not written yet.
2. Asserts are active: `__assert_fail` is linked, and a deliberate violation aborts (exit code 134). `test_suite` exits 0 in 192 s.
3. A first trial showed that `navigation --classical` does not end in 120 s. A time-stamped amendment added a reachability test and a variant with clearance 0. The criterion itself did not change.
4. Ran all README commands and plots, then the independent checks. Container limits: 2 CPUs, 6 GB. System load was 1.6 to 3.0 on 8 threads.

## Result

| Criterion | Outcome |
|---|---|
| C1 build, asserts, tests | holds |
| C2 grid timing shape | holds |
| C3 single strategy optimal | holds, 1058 of 1058 |
| C4 complete synthesis exact, additive rules | holds, 1203 of 1203 |
| C5 navigation | **fails**: classical never ends, saved costs leave out the last edge |
| C6 avoidance runs under 60 min | holds |
| C7 plots | holds |

**Optimality.** Graphs of 9 to 25 states: all simple paths enumerated. Grid sizes 5 to 30: exact search over the levels of the max rule.

| Instances | Count | Single strategy wrong | Complete set wrong | Plain Dijkstra not optimal |
|---|---|---|---|---|
| Authors' `ScenarioRandom`, 1 to 6 rules | 600 | 0 of 130 | 0 of 600 | 9 of 600 |
| Our random partial orders, additive | 600 | - | 0 of 600 | 6 of 600 |
| Our total orders, additive | 300 | 0 of 300 | - | 0 of 300 |
| Our total orders, with max rules | 600 | 0 of 600 | - | 17 of 600 |
| Authors' `ScenarioGrid`, 5 to 30 | 26 | 0 of 26 | - | 26 of 26 |
| Authors' `ScenarioAvoidance`, 3 refinements | 3 | 0 of 2 | 0 of 3 | 0 of 3 |
| Our partial orders, with max rules (outside C4) | 600 | - | **12 of 600** | 17 of 600 |

- "Wrong" for the complete set means that an optimal cost is missing or a dominated plan is returned. In the 1203 additive instances there were 0 of each, over 2357 optimal costs.
- Last row: 12 optimal costs missing and 7 dominated plans returned. Likely cause: with a max rule, a partial path that looks worse can become better once both are extended, so pruning it is not safe. No shipped example does this, and we do not know whether the paper excludes it.
- In one avoidance refinement the number of tied paths differs from ours, although the costs are exact. Probably exact comparison of rounded length sums.

**Grid timing** (mean of 20 runs, ms):

| States | Iterated, ours | Iterated, authors | Dijkstra, ours | Dijkstra, authors | Ratio ours / authors |
|---|---|---|---|---|---|
| 1600 | 126 | 110 | 225 | 195 | 0.56 / 0.56 |
| 4900 | 400 | 365 | 714 | 639 | 0.56 / 0.57 |
| 10000 | 839 | 816 | 1497 | 1347 | 0.56 / 0.61 |

Log-log slopes for sizes 40 to 100: iterated 1.03 (authors 1.08), Dijkstra 1.04 (authors 1.05).

**Navigation, rulebook** (`--stats`, mean ± standard deviation of the saved costs, which leave out the last edge):

| Iterations | Runs | Time (s) | Collision | Busy | Clearance | Right-hand | Length |
|---|---|---|---|---|---|---|---|
| 100 | 50 | 0.018 | 0.09 ± 0.65 | 0.74 ± 0.96 | 1.80 ± 1.20 | 2.78 ± 1.36 | 22.1 ± 3.4 |
| 1292 | 50 | 0.69 | 0 | 0.02 ± 0.05 | 1.74 ± 0.42 | 0.48 ± 0.63 | 19.9 ± 1.5 |
| 10000 | 10 | 19.5 | 0 | 0 | 1.07 ± 0.07 | 0.06 ± 0.14 | 16.6 ± 0.3 |

**Navigation, classical.** The baseline forbids obstacles, the busy region and the 0.5 clearance zone. The busy region and the clearance zone of the large obstacle overlap and close the way to the goal: a flood fill (5 mm cells) finds no route at clearance 0.5 or 0.25, but finds one at 0. The retry loop in `examples/navigation.cpp` never increments `num_trial`, so it runs for ever instead of stopping after 10. With a bounded retry, 10 blocks of 2000 iterations did not reach the goal. The classical statistics file stays empty.

To compare anyway, **our variant** sets the classical clearance to 0. This is not the authors' setting. 20 runs each, 2000 iterations, whole path, costs by our own geometry, median [min, max]:

| Rule | Rulebook (authors' setting) | Classical (our variant) |
|---|---|---|
| Collision | 0 [0, 0] | 0 [0, 0] |
| Busy region | 0 [0, 0.18] | 0 [0, 0] |
| Clearance | 1.33 [1.07, 2.63] | 1.67 [1.02, 3.27] |
| Right-hand rule | 0.07 [0, 1.47] | 3.39 [1.95, 5.83] |
| Length | 18.4 [17.4, 20.3] | 15.4 [15.1, 15.9] |
| Time (ms) | 1314 [1275, 1398] | 483 [457, 502] |

The rulebook gives longer paths that follow the right-hand rule, as intended.

**Saved path cost.** `runNavigationPlanning` sums over `path.size() - 1` edges, but `path` already holds edges, so the last one is left out. In 20 of 20 saved paths the saved cost equals our geometry without the last edge (within 1e-5) and not the whole path (gap up to 0.20).

**Avoidance.** The default scenario has 4 different optimal costs. `--random` (405 instances) took 1098 s and `--random --rule` (50 instances) 208 s, run in parallel. Largest single times: 219 s (156 states, 1999 plans) and 71 s (5 rules).

Demo output: `ORACLE: PASS`, `[demo] RESULT: PASS`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tichakornw__planning.git
cd tichakornw__planning
mkdir -p out && chmod 777 out
docker build -t osrr/tichakornw__planning:demo .
docker run --init --rm -v "$PWD/out:/out" osrr/tichakornw__planning:demo
```

The demo takes under 2 minutes. Other commands of the README run in the same image, for example `docker run --init --rm osrr/tichakornw__planning:demo ./build/grid`.

## Limitations / notes

- The demo does not run the classical baseline, so its PASS does not cover that failure.
- The README gives `-n <num>`, but the program reads `--n`; `-n 2` is ignored and 5 experiments run.
- `RRTStarPlanner` always connects a new state to the nearest one and only rewires neighbours through it. The usual RRT* step that chooses the best parent is missing.
- `ScenarioRandom` cannot be seeded, so those instances differ in every run. Larger random graphs (over 25 states) were timed but not checked for optimality.
- `plot_grid.py` and `plot_random.py` only show windows; we saved their figures with a wrapper, without changing them. They need LaTeX, which the README does not mention.
- All times are from the Debug build that `make all` makes.
- Review (main session): optimality recounted from the saved instances with separately written code (full path enumeration, own preorder). Equal results: single strategy wrong in 0 of 1030, complete synthesis with additive rules wrong in 0 of 847, complete synthesis with max rules wrong in 12 of 600 (12 costs missing, 7 dominated plans). Not recounted: 353 `ScenarioRandom` instances whose rulebook has equivalent rules, and the 29 grid and avoidance instances.
- Review (main session): the two navigation defects were confirmed in `examples/navigation.cpp` (`num_trial` is never incremented; the cost loop stops at `path.size() - 1`). The unreachable goal also follows by hand: with clearance 0.5 the large obstacle (centre (4, 3), radius 2.5) reaches down to y = 0.71 at x = 3, below the top of the busy region (y = 1), and it touches the right and upper walls.
