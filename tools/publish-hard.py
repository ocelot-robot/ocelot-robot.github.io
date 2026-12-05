"""Publish every seed of the hard-layout runs to the unlisted page.

usage: python3 tools/publish-hard.py <token> <model> <eval.txt> <pred root>
  pred root holds s<seed>/predictions/<token>/h<k>/<model>/{index.json, *.json}
Writes public/playground/predictions/<token>/h<k>/<model>/s<seed>/ and .../h<k>/<model>/results.json
(per task: success per seed, plus the failure kind for the misses).
"""
import json
import re
import shutil
import sys
from pathlib import Path

token, model, eval_txt, root = sys.argv[1:5]
outcome = {}  # (layout, seed, instruction) -> (ok, kind)
for line in Path(eval_txt).read_text().splitlines():
    parts = line.split(" | ")
    if len(parts) < 3:
        continue
    lay = re.search(r"/(h\d+|rot)/", parts[0]).group(1)
    seed = int(re.search(r"/s(\d+)/predictions/", parts[0]).group(1))
    r = parts[2]
    ok = r.startswith("SUCCESS")
    rotation = any(w in r for w in ("turned", "handle", "tilted"))
    kind = "" if ok else ("wrong object" if "points on" in r else ("wrong destination" if "pred_end_in=n" in r else
                          ("wrong rotation" if rotation else "execution")))
    detail = r[7:].strip() if rotation or "execution:" in r else ""
    outcome[(lay, seed, parts[1])] = (ok, kind, detail)

layouts = sorted({k[0] for k in outcome})
for lay in layouts:
    out = Path("public/playground/predictions") / token / lay / model
    shutil.rmtree(out, ignore_errors=True)
    seeds = sorted({k[1] for k in outcome if k[0] == lay})
    for s in seeds:
        src = Path(root) / f"s{s}/predictions" / token / lay / model
        shutil.copytree(src, out / f"s{s}")
        idx = json.loads((out / f"s{s}/index.json").read_text())
        idx["sceneId"] = f"{token}/{lay}/{model}"
        idx["ui"] = "pick-place"
        (out / f"s{s}/index.json").write_text(json.dumps(idx, indent=2))
    first = json.loads((out / f"s{seeds[0]}/index.json").read_text())["predictions"]
    results = []
    for e in first:
        per = [outcome[(lay, s, e["instruction"])] for s in seeds]
        results.append({"instruction": e["instruction"], "object": e["object"], "target": e.get("target"),
                        "successes": sum(o for o, _, _ in per), "runs": len(per),
                        "seeds": [{"seed": s, "success": o, "failure": k, "detail": d} for s, (o, k, d) in zip(seeds, per)]})
    (out / "results.json").write_text(json.dumps({"model": model, "layout": lay, "results": results}, indent=2))
    print(f"{lay}/{model}: {sum(r['successes'] for r in results)}/{sum(r['runs'] for r in results)}")
