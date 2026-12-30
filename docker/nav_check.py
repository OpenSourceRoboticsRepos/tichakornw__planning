"""Own geometry (dense sampling) for the saved navigation paths; prints costs per rule."""
import json
import sys

import numpy as np

CIRCLES = [((4.0, 3.0), 2.0), ((-2.0, -4.0), 1.0)]
BUSY = (0.0, 3.0, -5.0, 1.0)
CLEARANCE = 0.5
N = 200000


def edge_costs(e):
    p, q = np.array([e["x1"], e["y1"]]), np.array([e["x2"], e["y2"]])
    length = np.linalg.norm(q - p)
    if length < 1e-9:
        return np.zeros(5)
    t = (np.arange(N) + 0.5) / N
    pts = p + t[:, None] * (q - p)
    u = (q - p) / length
    hit = near = right = 0.0
    for c, r in CIRCLES:
        rel = np.array(c) - p
        d = np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1])
        hit += np.mean(d < r)
        near += np.mean(d < r + CLEARANCE)
        if u[0] * rel[1] - u[1] * rel[0] <= 0:  # obstacle centre on the right
            right += np.mean(np.abs(t * length - rel @ u) < r)
    busy = np.mean((pts[:, 0] > BUSY[0]) & (pts[:, 0] < BUSY[1])
                   & (pts[:, 1] > BUSY[2]) & (pts[:, 1] < BUSY[3]))
    return length * np.array([hit, busy, near, right, 1.0])


def main():
    full, off_full, off_cut, times = [], [], [], []
    for name in sys.argv[1:]:
        with open(name) as f:
            data = json.load(f)
        rows = np.array([edge_costs(e) for e in data["path"]])
        saved = np.array(data["path_cost"])
        mine = rows if len(saved) == 5 else rows[:, 4:]
        full.append(rows.sum(0))
        off_full.append(np.abs(mine.sum(0) - saved).max())
        off_cut.append(np.abs(mine[:-1].sum(0) - saved).max())
        times.append(data["elapsed_ms"])
    full = np.array(full)
    print(f"{len(full)} paths; time ms median {np.median(times):.0f} [{min(times):.0f}, {max(times):.0f}]")
    for i, rule in enumerate(["collision", "busy", "clearance", "right-hand", "length"]):
        c = full[:, i]
        print(f"  {rule:10s} median {np.median(c):.4f} min {c.min():.4f} max {c.max():.4f}")
    print(f"  largest gap to saved path_cost: whole path {max(off_full):.6f}; "
          f"without the last edge {max(off_cut):.6f}")
    print("  paths whose saved cost equals the whole path:", sum(o < 1e-3 for o in off_full))


if __name__ == "__main__":
    main()
