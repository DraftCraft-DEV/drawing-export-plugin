# Drawing Exporter

Saves a SolidCraft design as an AutoCAD drawing, `.dwg` or `.dxf`: its exact solids as 3D solids
and its sketches as 2D drawing geometry. DWG and DXF are the drawing formats AutoCAD and most 2D
and 3D CAD programs open and exchange; shop drawings, plate layouts and parts for cutting usually
go out as one.

This is a plugin for [SolidCraft](https://github.com/tangency-labs/solidcraft) by Tangency Labs, the open-source
parametric CAD app. It is made by [DraftCraft Engineering Ventures {D.E.V.}](https://github.com/DraftCraft-DEV) and is not
part of SolidCraft or made by Tangency Labs. Its partner, the
[Drawing Importer](https://github.com/DraftCraft-DEV/drawing-import-plugin), does the other direction.

It uses only SolidCraft's public plugin interface (`formats@0.2`), runs in SolidCraft's sandbox with no
network and no file access of its own, and needs SolidCraft 0.54.0 or later. It reads the design only
through read-only commands every SolidCraft has.

## Install

1. Download `drawing-exporter.zip` from the [latest release](https://github.com/DraftCraft-DEV/drawing-export-plugin/releases/latest).
2. In SolidCraft, open **Preferences › Plugins**, choose **Install plugin…** and pick the `.zip`.
3. The confirmation screen shows what the plugin asks for; **Install** approves it.

## What the exporter writes

File › Export offers **AutoCAD drawing (DWG)** and **AutoCAD drawing (DXF)**. Each asks which
AutoCAD version to save for: 2018 (the default, read by AutoCAD 2018 and later), 2013, 2010, 2007,
2004 or 2000. The drawing is in millimetres, in model space, with one layer per body and one per
sketch, named after them.

- **Solids:** each visible solid becomes a 3DSOLID, AutoCAD's own 3D solid, where the design shows it.
  It holds the solid's exact ACIS description: planes, cylinders, cones, spheres and tori with
  their edges. For AutoCAD 2000 to 2010 that is SAT text in the entity, as those versions keep
  it. For 2013 and later it is binary ACIS in the file's data store, as those versions keep it.
- **Sketches:** each visible sketch's curves are written where they are in the model:
  - lines, circles and arcs;
  - ellipses;
  - splines: a fit point spline through its fit points, a control point spline with its own
    control points, knots and weights;
  - conics, exactly, as the rational quadratic spline a conic is (its apex the middle control
    point).

  A sketch on the XY plane or one parallel to it (the usual plate or part outline) is written as
  plain 2D geometry. One on any other plane keeps its plane's direction, as AutoCAD writes
  geometry drawn in a turned UCS. Construction geometry is left out.

A design with only sketches gives a drawing with no solids, and one with only solids a drawing
with no sketch geometry. A design with neither is refused.

### How it reads the design

A plugin sees the design only through SolidCraft's read-only commands:

- `document.inspect` lists the visible bodies and sketches;
- `sketch.inspect` gives each sketch's plane and curves;
- `model.faces`, `model.edges`, `inspect.classify_points` and `inspect.measure` describe each
  body exactly enough to rebuild it.

The solids are rebuilt as the [ACIS Exporter](https://github.com/DraftCraft-DEV/acis-export-plugin)
rebuilds them, and each one is checked against the volume and faces SolidCraft measures before it
is written. That covers plates, holes, slots, chamfers, countersinks, fillets, pipes and tubes,
cones, spheres and tori. Some bodies are refused, and nothing is written, with the body and its
face or edge named. The exporter never writes a solid it is not sure of. A body is refused when it
has:

- a face on a spline surface (a loft, a sweep, a variable fillet). Solids that came from AutoCAD
  often have them: AutoCAD keeps many of its faces as spline surfaces, procedural ones among them,
  and the Drawing Importer brings those in exactly, as spline surfaces. Such a solid is refused
  until SolidCraft's read-only commands describe spline surfaces;
- an edge that is none of those curves (where two round faces of different sizes cross);
- no exact solid at all (a mesh from STL, OBJ or 3MF; Convert Mesh makes it a solid first).

The design is never changed. The drawing is written by DraftCraft's DWG and DXF writers.

## Build and test

Needs Rust with the `wasm32-unknown-unknown` target, [`wasm-tools`](https://github.com/bytecodealliance/wasm-tools)
and the `solidcraft-cli` of a SolidCraft release (v0.54.1 or later).

```sh
cargo test                                              # the drawing, natively, read back
scripts/build.sh                                        # the component and target/drawing-exporter.zip
solidcraft-cli plugin check drawing-exporter
solidcraft-cli plugin test drawing-exporter --require-cases   # the test cases on the real SolidCraft host
```

- `src/drawing.rs` builds the drawing in DraftCraft's drawing model
  ([`draftcraft-doc`](https://github.com/DraftCraft-DEV/DraftCraft/tree/main/crates/doc)).
  [`draftcraft-io`](https://github.com/DraftCraft-DEV/DraftCraft/tree/main/crates/io) writes it as
  DWG or DXF. Both are pinned by commit in `Cargo.toml`.
- `src/rebuild.rs` rebuilds the solids. It is the ACIS Exporter's, unchanged.
- `shared/acis/` is the ACIS translator the ACIS Importer and Exporter carry, kept in step, ported
  from DraftCraft's and the same code SteelCraft uses. It reads ACIS records with
  [cadmpeg-asm](https://crates.io/crates/cadmpeg-asm) and builds and checks the solids with
  [solidcore](https://github.com/tangency-labs/solidcore), SolidCraft's own kernel.

The unit tests write every test design in every version, as DWG and as DXF. They read each file
back with DraftCraft's DWG codec and an independent DXF reader in the tests. Every solid's ACIS
must read back with SolidCraft's measured volume. Every sketch curve must be where it is in the
model: on XY, on XZ, on a plane raised above XY, and on a tilted plane.

`tests-data/` holds what SolidCraft 0.54 answers about the test designs, which the unit tests answer
the exporter with; `scripts/fixtures.py <solidcraft-cli>` makes them again. The test cases in
`drawing-exporter/tests` are SolidCraft designs made for them; none comes from another program.

## Releasing

Set `version` in `drawing-exporter/plugin.json` and `Cargo.toml`, add its section to `CHANGELOG.md`, then push a tag
`v<version>`. The release workflow checks, tests and publishes `drawing-exporter.zip`.

## Credits

Made by DraftCraft Engineering Ventures ({D.E.V.}) for SteelCraft (by D.E.V.) and the SolidCraft community.

SolidCraft is Tangency Labs' project and name; AutoCAD, DWG and DXF are Autodesk's products and names, and
ACIS is Spatial Corp.'s format and name. This plugin uses them only to say what it is for, and is not made
by or affiliated with any of them.

## Licence

Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.

Licensed under either of

- the Apache License, Version 2.0 ([`LICENSE-APACHE`](LICENSE-APACHE) or <https://www.apache.org/licenses/LICENSE-2.0>), or
- the MIT License ([`LICENSE-MIT`](LICENSE-MIT) or <https://opensource.org/licenses/MIT>),

at your option, the same terms as SolidCraft and every DraftCraft Engineering Ventures project.

The plugin's package links cadmpeg-asm and solidcore, both under the Apache License 2.0; the package as
a whole may be used under the Apache License 2.0.

Unless you explicitly state otherwise, any contribution you intentionally submit for inclusion in this
work, as defined in the Apache-2.0 licence, shall be dual licensed as above, without any additional
terms or conditions.

`NOTICE` and `ATTRIBUTION.md` list the third-party material and its licences.
