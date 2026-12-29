"""Prepare the website's "someone steps in front" replay from the two series of person tests.

For each distance, keeps the first test of each series, from just before the person walks to just after the
robot has left again. Writes docs/data/people.json. Needs numpy:

  python docs/build_people.py [new series, default campagne_personne/apres and apres_2]
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

DOCS = Path(__file__).resolve().parent
RESULTS = DOCS.parent / "09_simulation-ros2" / "resultats"
SCRIPT = DOCS.parent / "09_simulation-ros2" / "robot_logistique_sim" / "scripts" / "essais.py"
spec = importlib.util.spec_from_file_location("essais", SCRIPT)
essais = importlib.util.module_from_spec(spec)
spec.loader.exec_module(essais)


def series(folder):
    log, events = essais.lire(RESULTS / folder)
    marks, tests = essais.noter_personne(log, events), {}
    for event, mark in zip(events, marks):
        name = str(event["d"])
        if name in tests:
            continue
        start = event["t_marche"] - 1.0
        part = essais.coupe(log, start, start + 24.0)
        gap = essais.dist_cercle(part["x"], part["y"], part["yaw"], part["x_pers"], essais.Y_PERS, essais.R_PERS)
        times = np.arange(0, part["t"][-1] - start, 0.1)
        columns = [part["x"], part["y"], np.unwrap(part["yaw"]), part["x_pers"], gap]
        rows = np.column_stack([np.interp(times, part["t"] - start, c) for c in columns])
        tests[name] = {"passed": bool(mark["reussi"]), "closest": round(float(mark["ecart_min_m"]), 3), "log": np.round(rows, 3).tolist()}
    return {"passed": sum(m["reussi"] for m in marks), "contacts": sum(m["contact"] for m in marks), "of": len(marks), "tests": tests}


def main():
    after = [series(name) for name in sys.argv[1:] or ("campagne_personne/apres", "campagne_personne/apres_2")]
    total = {key: sum(part[key] for part in after) for key in ("passed", "contacts", "of")}
    data = {"person": [essais.Y_PERS, essais.R_PERS], "before": series("campagne_personne/avant"), "after": {**total, "tests": after[0]["tests"]}}
    (DOCS / "data" / "people.json").write_text(json.dumps(data, separators=(",", ":")))
    for name in ("before", "after"):
        print(name, data[name]["passed"], "of", data[name]["of"], {k: v["closest"] for k, v in data[name]["tests"].items()})


if __name__ == "__main__":
    main()
