#!/usr/bin/env python3
# Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Writes target/THIRD-PARTY-LICENSES.txt: every crate linked into the plugin's wasm component,
with its licence and the licence and notice files it ships, as the licences of those crates ask a
distribution to carry. Run from the repository root after `cargo build --target wasm32-unknown-unknown`.
"""
import glob, json, os, subprocess

meta = json.loads(subprocess.run(
    ["cargo", "metadata", "--format-version", "1", "--filter-platform", "wasm32-unknown-unknown"],
    check=True, capture_output=True, text=True).stdout)
linked = {n["id"] for n in meta["resolve"]["nodes"]}
# Only what the component links: the resolve graph from the plugin crate, normal dependencies.
nodes = {n["id"]: n for n in meta["resolve"]["nodes"]}
root = meta["resolve"]["root"]
seen, todo = set(), [root]
while todo:
    i = todo.pop()
    if i in seen:
        continue
    seen.add(i)
    for d in nodes[i]["deps"]:
        if any(k["kind"] in (None, "normal") for k in d["dep_kinds"]):
            todo.append(d["pkg"])
packages = sorted((p for p in meta["packages"] if p["id"] in seen and p["id"] != root), key=lambda p: (p["name"], p["version"]))
out = ["Third-party software linked into the Drawing Exporter's plugin package.",
       "Each entry names the crate, its version, its licence and where it comes from, followed by",
       "the licence and notice files it ships.", ""]
for p in packages:
    out.append("=" * 78)
    out.append(f"{p['name']} {p['version']}  ({p.get('license') or 'see its licence file'})")
    if p.get("repository"):
        out.append(p["repository"])
    folder = os.path.dirname(p["manifest_path"])
    files = sorted({f for pat in ("LICEN[CS]E*", "COPYING*", "NOTICE*", "license*", "UNLICENSE*") for f in glob.glob(os.path.join(folder, pat)) if os.path.isfile(f)})
    for f in files:
        out.append("-" * 78)
        out.append(os.path.basename(f))
        out.append("")
        with open(f, encoding="utf-8", errors="replace") as fh:
            out.append(fh.read().rstrip())
    out.append("")
os.makedirs("target", exist_ok=True)
with open("target/THIRD-PARTY-LICENSES.txt", "w") as fh:
    fh.write("\n".join(out) + "\n")
print(f"target/THIRD-PARTY-LICENSES.txt: {len(packages)} crates")
