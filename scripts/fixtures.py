#!/usr/bin/env python3
# Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Writes tests-data/<case>.json: what SolidCraft's read-only commands answer about each test
design, as the exporter asks them (document.inspect, then per body model.faces, model.edges,
inspect.measure and inspect.classify_points). The unit tests answer the exporter from these files.
Also writes drawing-exporter/tests/<case>-design.json, the designs the host test cases export
(HOST_DESIGNS, and "empty", a design with no body). A case with sketches also records each
visible sketch's sketch.inspect reply, under "sketches" by id.

Usage: scripts/fixtures.py <solidcraft-cli> [case ...]   (run from the repository root; with case
names, only those cases are written again)
"""
import json, os, subprocess, sys, tempfile, zipfile

CASES = {
    "plate": [
        {"command": "solid.box", "params": {"corner": [0, 0, 0], "length": 300, "width": 200, "height": 20}},
        {"command": "solid.cylinder", "params": {"base": [40, 40, -5], "radius": 11, "height": 30, "operation": "cut"}},
        {"command": "solid.cylinder", "params": {"base": [260, 40, -5], "radius": 11, "height": 30, "operation": "cut"}},
        {"command": "solid.cylinder", "params": {"base": [150, 100, -5], "radius": 30, "height": 30, "operation": "cut"}},
        {"command": "solid.cone", "params": {"base": [40, 160, 10], "radius": 6, "top_radius": 16, "height": 10.0001, "operation": "cut"}},
        {"command": "solid.cylinder", "params": {"base": [40, 160, -5], "radius": 6, "height": 30, "operation": "cut"}},
    ],
    "fillets": [
        {"command": "solid.box", "params": {"corner": [0, 0, 0], "length": 100, "width": 60, "height": 40}},
        {"command": "solid.fillet", "params": {"edges": [[100, 30, 40], [50, 60, 40]], "radius": 8}},
    ],
    "slanted-hole": [
        {"command": "solid.box", "params": {"corner": [0, 0, 0], "length": 120, "width": 80, "height": 15}},
        {"command": "solid.cylinder", "params": {"base": [40, 40, -20], "axis": [1, 0, 2], "radius": 9, "height": 60, "operation": "cut"}},
    ],
    "pipe": [
        {"command": "solid.cylinder", "params": {"base": [0, 0, 0], "radius": 30, "height": 400}},
        {"command": "solid.cylinder", "params": {"base": [0, 0, -1], "radius": 25, "height": 402, "operation": "cut"}},
    ],
    "primitives": [
        {"command": "solid.cone", "params": {"base": [0, 0, 0], "radius": 20, "top_radius": 5, "height": 30}},
        {"command": "solid.sphere", "params": {"center": [100, 0, 0], "radius": 15}},
        {"command": "solid.torus", "params": {"center": [200, 0, 0], "major": 30, "minor": 6}},
        {"command": "solid.cylinder", "params": {"base": [300, 0, 0], "radius": 10, "height": 25}},
    ],
    "drawing": [
        {"command": "sketch.create", "params": {"plane": "XY", "name": "Plate outline"}},
        {"command": "sketch.line", "params": {"points": [[0, 0], [200, 0], [200, 120], [0, 120]], "closed": True}},
        {"command": "sketch.circle.center", "params": {"center": [40, 60], "radius": 11}},
        {"command": "sketch.arc.center_point", "params": {"center": [150, 60], "start": [170, 60], "end": [130, 60]}},
        {"command": "sketch.ellipse", "params": {"center": [100, 60], "major": [125, 60], "minor_radius": 10}},
        {"command": "sketch.spline.fit_point", "params": {"points": [[10, 10], [40, 30], [70, 15], [100, 35]]}},
        {"command": "sketch.spline.control_point", "params": {"points": [[10, 100], [40, 90], [70, 110], [100, 95]]}},
        {"command": "sketch.conic", "params": {"start": [120, 10], "apex": [140, 30], "end": [160, 10], "rho": 0.4}},
        {"command": "sketch.finish", "params": {}},
        {"command": "sketch.create", "params": {"plane": "XZ", "name": "Side"}},
        {"command": "sketch.line", "params": {"points": [[0, 0], [50, 0]]}},
        {"command": "sketch.circle.center", "params": {"center": [25, 15], "radius": 5}},
        {"command": "sketch.arc.center_point", "params": {"center": [60, 15], "start": [70, 15], "end": [60, 25]}},
        {"command": "sketch.finish", "params": {}},
        {"command": "sketch.create", "params": {"plane": {"origin": [0, 0, 40], "x_dir": [1, 0, 0], "y_dir": [0, 1, 0]}, "name": "Raised"}},
        {"command": "sketch.circle.center", "params": {"center": [10, 10], "radius": 4}},
        {"command": "sketch.spline.fit_point", "params": {"points": [[0, 0], [20, 10], [40, 0]]}},
        {"command": "sketch.finish", "params": {}},
        {"command": "sketch.create", "params": {"plane": {"origin": [300, 0, 0], "x_dir": [0.6, 0, 0.8], "y_dir": [0, 1, 0]}, "name": "Tilted"}},
        {"command": "sketch.line", "params": {"points": [[0, 0], [30, 0], [30, 20]]}},
        {"command": "sketch.circle.center", "params": {"center": [15, 10], "radius": 3}},
        {"command": "sketch.ellipse", "params": {"center": [50, 10], "major": [60, 10], "minor_radius": 4}},
        {"command": "sketch.conic", "params": {"start": [0, 30], "apex": [10, 40], "end": [20, 30], "rho": 0.7}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.box", "params": {"corner": [0, 0, 0], "length": 50, "width": 40, "height": 10}},
    ],
}

# The designs the host test cases (drawing-exporter/tests) export.
HOST_DESIGNS = ["plate", "drawing"]


def host_design(design, case):
    with zipfile.ZipFile(design) as z:
        document = json.loads(z.read("document.json"))
    with open(os.path.join("drawing-exporter", "tests", case + "-design.json"), "w") as f:
        json.dump(document, f, separators=(",", ":"), sort_keys=True)
        f.write("\n")


def run(cli, design, steps):
    with tempfile.TemporaryDirectory() as d:
        script, out = os.path.join(d, "s.json"), os.path.join(d, "o.json")
        json.dump(steps, open(script, "w"))
        args = [cli, "run", script, "--results", "--json-out", out] + (["--in", design] if design else [])
        subprocess.run(args, check=True, capture_output=True)
        got = json.load(open(out))
        return got["results"] if isinstance(got, dict) and "results" in got else got


def main():
    cli, only = sys.argv[1], set(sys.argv[2:])
    for case, steps in CASES.items():
        if only and case not in only:
            continue
        with tempfile.TemporaryDirectory() as d:
            design = os.path.join(d, case + ".sc")
            subprocess.run([cli, "run", "-", "--save", design, "--quiet"], input=json.dumps(steps).encode(), check=True, capture_output=True)
            if case in HOST_DESIGNS:
                host_design(design, case)
            inspect = run(cli, design, [{"command": "document.inspect", "params": {}}])[0]
            data = {"document.inspect": inspect, "bodies": {}}
            for b in inspect["bodies"]:
                name = b["name"]
                faces, edges, measure = run(cli, design, [
                    {"command": "model.faces", "params": {"body": name}},
                    {"command": "model.edges", "params": {"body": name}},
                    {"command": "inspect.measure", "params": {"bodies": [name]}},
                ])
                points = [f["point"] for f in faces["faces"] if f.get("surface_type") != "plane"]
                classified = run(cli, design, [{"command": "inspect.classify_points", "params": {"body": name, "points": points}}])[0] if points else {"results": []}
                data["bodies"][name] = {"model.faces": faces, "model.edges": edges, "inspect.measure": measure, "inspect.classify_points": classified}
            sketches = [x for x in inspect.get("sketches", []) if x.get("visible", True)]
            if sketches:
                data["sketches"] = {str(x["id"]): run(cli, design, [{"command": "sketch.inspect", "params": {"sketch": x["id"]}}])[0] for x in sketches}
            with open(os.path.join("tests-data", case + ".json"), "w") as f:
                json.dump(data, f, indent=1)
                f.write("\n")
            print(case, [(n, round(v["inspect.measure"]["bodies"][0]["volume_mm3"], 3)) for n, v in data["bodies"].items()])
    if only and "empty" not in only:
        return
    with tempfile.TemporaryDirectory() as d:
        design = os.path.join(d, "empty.sc")
        subprocess.run([cli, "run", "-", "--save", design, "--quiet"], input=b"[]", check=True, capture_output=True)
        host_design(design, "empty")


main()
