"""Prepare the website's 3D replay from a measured run.

Writes docs/data/mission.json (floor plan, route and the robot's log, ten times a second) and
docs/data/robot.glb (the simulation's own meshes, one node per moving part). Needs numpy and Pillow:

  python docs/build_data.py essai31_portee_corrigee
"""

import csv
import json
import math
import re
import struct
import sys
from pathlib import Path

import numpy as np
from PIL import Image

DOCS = Path(__file__).resolve().parent
SIMULATION = DOCS.parent / "09_simulation-ros2"
PACKAGE = SIMULATION / "robot_logistique_sim"
PARTS = {"base": "base", "meuble": "cabinet", "buste": "torso", "bras_socle": "shoulder",
         "bras_1": "arm1", "bras_2": "arm2", "bras_pince": "hand"}
PHASES = [("bras : repli", "Folding the arm"), ("bras : deploiement", "Raising the arm"),
          ("bras", "Opening the door"), ("passage", "Driving through the door"),
          ("recalage", "Lining up with the door"), ("arrivee", "At the laboratory"),
          ("fermeture", "At the laboratory")]


def walls(cells):
    """Occupied map cells as a few rectangles: [x, y, width, height] in cells, from the bottom left."""
    left = np.flipud(cells < 50).copy()
    boxes = []
    for y, x in np.argwhere(left):
        if not left[y, x]:
            continue
        width = 1
        while x + width < left.shape[1] and left[y, x + width]:
            width += 1
        height = 1
        while y + height < left.shape[0] and left[y + height, x:x + width].all():
            height += 1
        left[y:y + height, x:x + width] = False
        boxes.append([int(x), int(y), width, height])
    return boxes


def phase(name):
    return next((label for key, label in PHASES if name.startswith(key)), "Driving")


def mission(run):
    with (run / "journal.csv").open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    t0, yaw, picked, last = float(rows[0]["t"]), None, [], -1
    for row in rows:
        t = float(row["t"]) - t0
        if t - last < 0.0999 and row is not rows[-1]:
            continue
        last = t
        angle = float(row["yaw"])
        yaw = angle if yaw is None else yaw + math.remainder(angle - yaw, 2 * math.pi)
        picked.append([round(t, 2), *(round(float(row[k]), 3) for k in ("x", "y")), round(yaw, 4),
                       round(float(row["v"]), 3), 0.4 if float(row["limite"]) == 40 else 0.3,
                       *(round(float(row[k]), 3) for k in ("q_lacet", "q_epaule", "q_coude", "q_poignet", "porte")),
                       phase(row["phase"])])
    labels = sorted({row[-1] for row in picked})
    for row in picked:
        row[-1] = labels.index(row[-1])
    with (run / "plan.csv").open(newline="") as handle:
        plan = [[round(float(r["x"]), 2), round(float(r["y"]), 2)] for r in csv.DictReader(handle)][::3]
    cells = np.asarray(Image.open(PACKAGE / "maps" / "kenitra.pgm"))
    return {"walls": walls(cells), "plan": plan, "phases": labels, "log": picked}


def colours():
    text = (PACKAGE / "urdf" / "robot.urdf.xacro").read_text(encoding="utf-8")
    found = re.findall(r'<material name="(\w+)"><color rgba="([\d.]+) ([\d.]+) ([\d.]+) 1"', text)
    return {name: [float(v) ** 2.2 for v in rgb] for name, *rgb in found}


def read_obj(path):
    points, normals, faces = [], [], []
    for line in path.read_text().splitlines():
        kind, *values = line.split()
        if kind == "v":
            points.append([float(v) for v in values])
        elif kind == "vn":
            normals.append([float(v) for v in values])
        else:
            faces.append([int(v.split("//")[0]) - 1 for v in values])
    return np.array(points, "<f4"), np.array(normals, "<f4"), np.array(faces, "<u2").reshape(-1)


def robot(target):
    palette = colours()
    names = list(palette)
    data, views, accessors, meshes = b"", [], [], {part: [] for part in PARTS}

    def store(array, kind, component, bounds=False):
        nonlocal data
        views.append({"buffer": 0, "byteOffset": len(data), "byteLength": array.nbytes})
        data += array.tobytes()
        data += b"\0" * (-len(data) % 4)
        entry = {"bufferView": len(views) - 1, "componentType": component, "type": kind,
                 "count": len(array)}
        if bounds:
            entry |= {"min": array.min(0).tolist(), "max": array.max(0).tolist()}
        accessors.append(entry)
        return len(accessors) - 1

    for path in sorted((PACKAGE / "meshes").glob("*.obj")):
        part, colour = path.stem.split("__")
        points, normals, faces = read_obj(path)
        assert len(points) < 65536, path.name
        meshes[part].append({"attributes": {"POSITION": store(points, "VEC3", 5126, True),
                                            "NORMAL": store(normals, "VEC3", 5126)},
                             "indices": store(faces, "SCALAR", 5123), "material": names.index(colour)})
    document = {
        "asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": list(range(len(PARTS)))}],
        "nodes": [{"name": name, "mesh": i} for i, name in enumerate(PARTS.values())],
        "meshes": [{"primitives": meshes[part]} for part in PARTS],
        "materials": [{"name": n, "pbrMetallicRoughness": {
            "baseColorFactor": [*palette[n], 1], "metallicFactor": 0, "roughnessFactor": 0.35}} for n in names],
        "accessors": accessors, "bufferViews": views, "buffers": [{"byteLength": len(data)}]}
    header = json.dumps(document, separators=(",", ":")).encode()
    header += b" " * (-len(header) % 4)
    target.write_bytes(struct.pack("<4sII", b"glTF", 2, 28 + len(header) + len(data))
                       + struct.pack("<I4s", len(header), b"JSON") + header
                       + struct.pack("<I4s", len(data), b"BIN\0") + data)


def main():
    run = SIMULATION / "resultats" / sys.argv[1] if len(sys.argv) > 1 else None
    if run is None or not (run / "journal.csv").exists():
        sys.exit("Usage: python docs/build_data.py <folder in 09_simulation-ros2/resultats>")
    out = DOCS / "data"
    out.mkdir(exist_ok=True)
    data = mission(run)
    (out / "mission.json").write_text(json.dumps(data, separators=(",", ":")))
    robot(out / "robot.glb")
    print(f"{len(data['walls'])} walls, {len(data['log'])} samples, {data['log'][-1][0]} s")


if __name__ == "__main__":
    main()
