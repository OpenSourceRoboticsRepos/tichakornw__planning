"""Independent check of the plans dumped by oracle_dump (no code of the authors).

Small graphs: every simple path is enumerated. Grid (sum, max, sum in total order):
exact search over thresholds of the max rule with lexicographic Dijkstra.
"""
import collections
import heapq
import json
import re
import sys

import numpy as np

TOL = 1e-7
PATHS = {}


def above_matrix(inst):
    """above[r, s] is True if rule s ranks strictly higher than rule r."""
    classes = [[int(x) for x in g.split()] for g in re.findall(r"\{([^}]*)\}", inst["classes"])]
    k = len(classes)
    reach = np.zeros((k, k), bool)
    for a, b in re.findall(r"\((\d+), (\d+)\)", inst["relations"]):
        reach[int(a), int(b)] = True
    for m in range(k):
        reach |= np.outer(reach[:, m], reach[m])
    n = len(inst["max"])
    above = np.zeros((n, n), bool)
    for hi in range(k):
        for lo in range(k):
            if reach[hi, lo]:
                above[np.ix_(classes[lo], classes[hi])] = True
    return above


def leq(x, y, above):
    """x at least as good as y: each worse rule is excused by a higher, better one."""
    better = (x < y - TOL).astype(int)
    excused = better @ above.T.astype(int) > 0
    return np.all((x <= y + TOL) | excused, axis=-1)


def simple_paths(n, edges, init, goal):
    key = (n, tuple(edges), init, goal)
    if key not in PATHS:
        out = collections.defaultdict(list)
        for i, (a, b) in enumerate(edges):
            out[a].append((b, i))
        found = []

        def walk(v, seen, used):
            if v == goal:
                found.append(list(used))
                return
            for w, i in out[v]:
                if w not in seen:
                    walk(w, seen | {w}, used + [i])

        walk(init, frozenset([init]), [])
        size = max(1, max(map(len, found)))
        PATHS[key] = np.array([p + [len(edges)] * (size - len(p)) for p in found])
    return PATHS[key]


def optimal_rows(costs, above):
    alive = np.unique(np.round(costs, 9), axis=0)
    i = 0
    while i < len(alive):
        x = alive[i]
        dominated = leq(x, alive, above) & ~leq(alive, x, above)
        i -= int(dominated[:i].sum())
        alive = alive[~dominated]
        i += 1
    return alive


def grid_optimum(inst):
    """Lexicographic (sum0, max1, sum2) optimum."""
    levels = sorted({e[3] for e in inst["edges"]})
    best = None
    for level in levels:
        out = collections.defaultdict(list)
        for a, b, c0, c1, c2 in inst["edges"]:
            if c1 <= level:
                out[a].append((b, c0, c2))
        dist, heap = {}, [(0.0, 0.0, inst["init"])]
        while heap:
            d0, d2, v = heapq.heappop(heap)
            if v in dist:
                continue
            dist[v] = (d0, d2)
            for w, c0, c2 in out[v]:
                if w not in dist:
                    heapq.heappush(heap, (d0 + c0, d2 + c2, w))
        if inst["goal"] in dist:
            d0, d2 = dist[inst["goal"]]
            if best is None or (d0, level, d2) < best:
                best = (d0, level, d2)
    return np.array([best])


def main():
    stats = collections.defaultdict(collections.Counter)
    for line in open(sys.argv[1]):
        inst = json.loads(line)
        s = stats[inst["kind"]]
        s["instances"] += 1
        is_max = np.array(inst["max"], bool)
        table = {(int(e[0]), int(e[1])): np.array(e[2:]) for e in inst["edges"]}
        above = above_matrix(inst)

        def total(rows, axis):
            return np.where(is_max, rows.max(axis=axis), rows.sum(axis=axis))

        def cost_of(path):
            if path[0] != inst["init"] or path[-1] != inst["goal"]:
                raise ValueError("path does not join start and goal")
            rows = [table[e] for e in zip(path, path[1:])]
            return total(np.array(rows + [np.zeros(len(is_max))]), 0)

        if inst["kind"] == "grid":
            optimal, costs = grid_optimum(inst), None
        else:
            keys = sorted(table)
            idx = simple_paths(inst["n"], keys, inst["init"], inst["goal"])
            padded = np.array([table[k] for k in keys] + [np.zeros(len(is_max))])
            costs = total(padded[idx], 1)
            optimal = optimal_rows(costs, above)
            s["paths enumerated"] += len(costs)

        def is_optimal(cost):
            return bool(np.any(np.all(np.abs(optimal - cost) < TOL, axis=1)))

        if "single" in inst:
            s["single: checked"] += 1
            s["single: NOT optimal"] += not is_optimal(cost_of(inst["single"]))
        if "complete" in inst:
            got = np.array([cost_of(p) for p in inst["complete"]]).reshape(-1, len(is_max))
            missing = sum(not np.any(np.all(np.abs(got - o) < TOL, axis=1)) for o in optimal)
            wrong = sum(not is_optimal(c) for c in got)
            s["complete: checked"] += 1
            s["complete: true optimal costs"] += len(optimal)
            s["complete: missing costs"] += missing
            s["complete: dominated plans returned"] += wrong
            s["complete: instances not exact"] += bool(missing or wrong)
            s["complete: more than one optimal cost"] += len(optimal) > 1
            all_ties = sum(is_optimal(c) for c in costs) if len(costs) < 1000 else None
            if all_ties is not None:
                s["complete: path count compared"] += 1
                s["complete: path count differs"] += all_ties != len(inst["complete"])
        s["dijkstra: checked"] += 1
        group = "total order" if "single" in inst else "partial order"
        s[f"dijkstra ({group}): checked"] += 1
        if isinstance(inst["dijkstra"], str):
            s[f"dijkstra ({group}): exception, no plan"] += 1
        elif not is_optimal(cost_of(inst["dijkstra"])):
            s[f"dijkstra ({group}): NOT optimal"] += 1
        if inst["kind"] == "grid" and s["instances"] <= 3:
            print("grid", (inst["n"] - 2) // 2, "states: optimum", optimal[0], "single",
                  cost_of(inst["single"]), "dijkstra", cost_of(inst["dijkstra"]))
    bad = 0
    for kind, s in stats.items():
        print(f"== {kind}")
        for name, value in s.items():
            print(f"   {name}: {value}")
        bad += s["single: NOT optimal"]
        if kind != "poset_max":
            bad += s["complete: instances not exact"]
    print("ORACLE:", "PASS" if not bad else "FAIL")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
