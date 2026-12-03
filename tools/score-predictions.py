"""Score cached OCELOT predictions against the scene geometry.

score-predictions.py <predictions dir>/<scene> [...]       (scene config read from public/playground/scenes/<scene>.json)
Per instruction:
  on_object  fraction of the 16 knot-0 points that lie on the named object (xy within its footprint + 1.5 cm, below
             its top + 2 cm) -- the pointing / grounding check
  picked     the object most points lie on
  end_in     the tracks' final centroid lies inside the target's footprint (and below its rim + 8 cm)
  travel     centroid displacement, cm
"""
import json, math, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Footprints: ("disc", radius, top) or ("rect", half_x, half_y, top); object frame = its configured pose.
SHAPE = {
    "apple": ("disc", 0.038, 0.075), "orange": ("disc", 0.037, 0.072), "pink_block": ("rect", 0.025, 0.025, 0.05),
    "green_block": ("rect", 0.025, 0.025, 0.05), "blue_box": ("rect", 0.09, 0.07, 0.07),
    "orange_plate": ("disc", 0.10, 0.016), "blue_cup": ("disc", 0.065, 0.095), "white_bowl": ("disc", 0.085, 0.071), "yellow_bowl": ("disc", 0.057, 0.062),
    "black_bowl": ("disc", 0.08, 0.075),
}
DEFAULT_META = {  # v1 default scene index has no metadata
    "pick up the apple and put it in the orange plate": ("apple", "orange_plate"),
    "pick up the pink block and put it in the blue box": ("pink_block", "blue_box"),
    "pick up the orange and put it in the blue box": ("orange", "blue_box"),
    "pick up the green block and put it on the orange plate": ("green_block", "orange_plate"),
    "move the blue box to the left": ("blue_box", None),
}


def inside(name, pose, p, margin=0.0, above=0.02):
    kind, *dims = SHAPE[name]
    x0, y0, z0 = pose["pos"]
    w, qx, qy, qz = pose["quat"]
    yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    dx, dy = p[0] - x0, p[1] - y0
    lx, ly = math.cos(-yaw) * dx - math.sin(-yaw) * dy, math.sin(-yaw) * dx + math.cos(-yaw) * dy
    base = 0.0 if name not in ("apple", "orange") else z0 - dims[0]
    if p[2] > base + dims[-1] + above:
        return False
    if kind == "disc":
        return math.hypot(lx, ly) <= dims[0] + margin
    return abs(lx) <= dims[0] + margin and abs(ly) <= dims[1] + margin


def world(T, q):
    return [T[4 * r] * q[0] + T[4 * r + 1] * q[1] + T[4 * r + 2] * q[2] + T[4 * r + 3] for r in range(3)]


for d in sys.argv[1:]:
    d = Path(d)
    scene = str(d).split('/predictions/')[1].rstrip('/') if '/predictions/' in str(d) else d.name
    cfg = json.loads((ROOT / f"public/playground/scenes/{scene}.json").read_text())
    objs = cfg["objects"]
    index = json.loads((d / "index.json").read_text())["predictions"]
    print(f"\n== {scene} ({d})")
    print(f"{'instruction':58s} {'on_obj':>6s} {'picked':>12s} {'end_in':>6s} {'travel':>6s}")
    tot = {"on": 0.0, "pick": 0, "end": 0, "n": 0, "nt": 0}
    for e in index:
        obj, tgt = (e.get("object"), e.get("target")) if "object" in e else DEFAULT_META[e["instruction"]]
        p = json.loads((d / e["file"]).read_text())
        T = p["camera"]["T_world_cam"]
        pts = [[world(T, q) for q in tr] for tr in p["points"]]
        a0 = [tr[0] for tr in pts]
        on = sum(inside(obj, objs[obj], a, 0.015) for a in a0) / len(a0)
        votes = {n: sum(inside(n, objs[n], a, 0.015) for a in a0) for n in objs if n in SHAPE}
        picked = max(votes, key=votes.get) if max(votes.values()) else "-"
        c0 = [sum(a[i] for a in a0) / len(a0) for i in range(3)]
        c1 = [sum(tr[-1][i] for tr in pts) / len(pts) for i in range(3)]
        end_in = inside(tgt, objs[tgt], c1, 0.0, 0.08) if tgt else None
        travel = math.dist(c0, c1) * 100
        tot["on"] += on; tot["pick"] += picked == obj; tot["n"] += 1
        if tgt: tot["end"] += bool(end_in); tot["nt"] += 1
        mark = {True: "yes", False: "no", None: "n/a"}[end_in]
        print(f"{e['instruction'][:58]:58s} {on:6.0%} {picked:>12s} {mark:>6s} {travel:5.0f}cm")
    print(f"{'MEAN / COUNT':58s} {tot['on']/tot['n']:6.0%} {tot['pick']:>9d}/{tot['n']} {tot['end']:>3d}/{tot['nt']}")
