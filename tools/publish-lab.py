"""Publish one model's lab runs to the unlisted page.

usage: python3 tools/publish-lab.py <token> <model> <eval.txt> <pred root>
  eval.txt   output of `SNAP=1 node tools/eval-exec.mjs <pred root>/s*/predictions/<token>/<model>`
  pred root  holds s<seed>/predictions/<token>/<model>/{index.json, *.json}

Per pick/place combination it publishes one run: the successful seed whose object lands nearest the destination
centre, or (no success) the failed seed that came nearest. results.json records k/n over all seeds.
"""
import json
import re
import shutil
import sys
from pathlib import Path

token, model, eval_txt, root = sys.argv[1:5]
out = Path("public/playground/predictions") / token / model
shutil.rmtree(out, ignore_errors=True)
out.mkdir(parents=True)

runs = {}  # instruction -> [(success, dist_cm, seed)]
for line in Path(eval_txt).read_text().splitlines():
    parts = line.split(" | ")
    if len(parts) < 3:
        continue
    seed = int(re.search(r"/s(\d+)/predictions/", parts[0]).group(1))
    m = re.search(r"final ([\d.]+) cm", parts[2])
    runs.setdefault(parts[1], []).append((parts[2].startswith("SUCCESS"), float(m.group(1)) if m else 1e9, seed))

entries, results = [], []
index0 = json.loads((Path(root) / "s0/predictions" / token / model / "index.json").read_text())
for e in index0["predictions"]:
    rs = runs[e["instruction"]]
    ok, _, seed = sorted(rs, key=lambda r: (not r[0], r[1]))[0]
    shutil.copy(Path(root) / f"s{seed}/predictions" / token / model / e["file"], out / e["file"])
    entries.append({"instruction": e["instruction"], "file": e["file"], "object": e["object"], "target": e["target"], "seed": seed})
    results.append({"object": e["object"], "target": e["target"], "successes": sum(r[0] for r in rs), "runs": len(rs),
                    "shown": {"seed": seed, "success": ok}})
(out / "index.json").write_text(json.dumps({"sceneId": f"{token}/{model}", "ui": "pick-place", "predictions": entries}, indent=2))
(out / "results.json").write_text(json.dumps({"model": model, "results": results}, indent=2))
print(f"{model}: {sum(r['successes'] for r in results)}/{sum(r['runs'] for r in results)}; published {len(entries)} runs to {out}")
