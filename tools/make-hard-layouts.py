"""Randomized cluttered layouts of the lab scene: every object on the table, positions and yaws shuffled.

usage: python3 tools/make-hard-layouts.py <token> <n layouts> <model id>...
Writes public/playground/scenes/<token>/h<k>/<model>.json (identical except for `id`) and prints the layouts.
"""
import json
import math
import random
import sys
from pathlib import Path

token, n, models = sys.argv[1], int(sys.argv[2]), sys.argv[3:]
base = json.loads(Path(f"public/playground/scenes/{token}/released.json").read_text())
# Footprint radius (m) used for spacing; plate / box are square or rectangular, so use their half-diagonal-ish size.
R = {"white_plate": 0.12, "blue_box": 0.10, "black_bowl": 0.085, "yellow_bowl": 0.062, "blue_cup": 0.06,
     "triceratops": 0.07, "apple": 0.045, "orange": 0.045, "pink_block": 0.035, "green_block": 0.035}
X, Y, GAP = (0.30, 0.72), (-0.34, 0.34), 0.02

def layout(rng):
    for _ in range(20000):
        placed = {}
        for name in sorted(R, key=lambda k: -R[k]):  # big first
            for _ in range(400):
                r = R[name]
                x, y = rng.uniform(X[0] + r * 0.5, X[1] - r * 0.5), rng.uniform(Y[0] + r * 0.5, Y[1] - r * 0.5)
                if all(math.hypot(x - px, y - py) >= r + R[o] + GAP for o, (px, py) in placed.items()):
                    placed[name] = (x, y)
                    break
            else:
                break
        if len(placed) == len(R):
            return placed
    raise SystemExit("no layout found")

for k in range(1, n + 1):
    rng = random.Random(20261205 + k)
    pts = layout(rng)
    objs = {}
    for name, (x, y) in pts.items():
        yaw = rng.uniform(-math.pi, math.pi) if name not in ("apple", "orange") else 0.0
        objs[name] = {"pos": [round(x, 4), round(y, 4), base["objects"][name]["pos"][2]],
                      "quat": [round(math.cos(yaw / 2), 5), 0, 0, round(math.sin(yaw / 2), 5)]}
    for m in models:
        cfg = dict(base, id=f"{token}/h{k}/{m}", objects=objs)
        cfg.pop("hidden", None)
        out = Path(f"public/playground/scenes/{token}/h{k}/{m}.json")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(cfg, indent=2))
    print(f"h{k}: " + ", ".join(f"{o} ({p[0]:.2f},{p[1]:.2f})" for o, p in sorted(pts.items())))
