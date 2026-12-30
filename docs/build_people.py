"""Prepare the website's "someone steps in front" replay from the two series of person tests.

For each distance, keeps the first test of each series, from just before the person walks to just after the
robot has left again. Writes docs/data/people.json. Needs numpy:

  python docs/build_people.py [new series, default person_series/after and person_series/after_2]
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

DOCS = Path(__file__).resolve().parent
RESULTS = DOCS.parent / "simulation" / "results"
SCRIPT = DOCS.parent / "simulation" / "hospital_robot_sim" / "scripts" / "trials.py"
spec = importlib.util.spec_from_file_location("trials", SCRIPT)
trials = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trials)


def series(folder):
    log, events = trials.lire(RESULTS / folder)
    marks, tests = trials.noter_personne(log, events), {}
    for event, mark in zip(events, marks):
        name = str(event["d"])
        if name in tests:
            continue
        start = event["t_marche"] - 1.0
        part = trials.coupe(log, start, start + 24.0)
        gap = trials.dist_cercle(part["x"], part["y"], part["yaw"], part["x_pers"], trials.Y_PERS, trials.R_PERS)
        times = np.arange(0, part["t"][-1] - start, 0.1)
        columns = [part["x"], part["y"], np.unwrap(part["yaw"]), part["x_pers"], gap]
        rows = np.column_stack([np.interp(times, part["t"] - start, c) for c in columns])
        tests[name] = {"passed": bool(mark["reussi"]), "closest": round(float(mark["ecart_min_m"]), 3), "log": np.round(rows, 3).tolist()}
    return {"passed": sum(m["reussi"] for m in marks), "contacts": sum(m["contact"] for m in marks), "of": len(marks), "tests": tests}


def main():
    after = [series(name) for name in sys.argv[1:] or ("person_series/after", "person_series/after_2")]
    total = {key: sum(part[key] for part in after) for key in ("passed", "contacts", "of")}
    data = {"person": [trials.Y_PERS, trials.R_PERS], "before": series("person_series/before"), "after": {**total, "tests": after[0]["tests"]}}
    (DOCS / "data" / "people.json").write_text(json.dumps(data, separators=(",", ":")))
    for name in ("before", "after"):
        print(name, data[name]["passed"], "of", data[name]["of"], {k: v["closest"] for k, v in data[name]["tests"].items()})


if __name__ == "__main__":
    main()
