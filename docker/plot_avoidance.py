"""Draw the optimal plans written by build/avoidance (first experiment)."""
import json
import re
import sys

import matplotlib.pyplot as plt

with open(sys.argv[1]) as f:
    raw = f.read()
try:
    plans = json.loads(raw)[0]["plans"]
    costs = [p["cost"] for p in plans]
except json.JSONDecodeError:
    costs = [json.loads(c) for c in re.findall(r'"cost": (\[[^\]]*\])', raw)]
costs = sorted({tuple(c) for c in costs})
names = ["blockage", "lane", "clearance", "length"]
fig, ax = plt.subplots(figsize=(7, 3.5))
for i, c in enumerate(costs):
    ax.bar([x + 0.8 * i / len(costs) for x in range(4)], c, 0.7 / len(costs), label=f"optimal cost {i + 1}")
ax.set_xticks([x + 0.4 - 0.4 / len(costs) for x in range(4)])
ax.set_xticklabels(names)
ax.set_ylabel("rule cost")
ax.legend()
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=120)
print(len(costs), "different optimal costs:", costs)
