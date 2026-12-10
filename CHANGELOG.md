# Changelog

## Unreleased

- A sketch's conics are written exactly, as rational quadratic splines; they were left out.

## 0.1.0

### New
- First release of the Drawing Exporter for SolidCraft 0.54.0 and later.
- Saves the open design as an AutoCAD drawing, `.dwg` or `.dxf`, for AutoCAD 2000, 2004, 2007, 2010, 2013 or 2018 (the default), in millimetres.
- Exact solids as 3DSOLIDs: SAT text in the entity up to AutoCAD 2010, binary ACIS in the data store from 2013. Each is rebuilt from SolidCraft's read-only commands and checked against the design's volume before it is written.
- Sketches as lines, arcs, circles, ellipses and splines where they are in the model, on a layer per sketch; a sketch on a turned plane keeps its plane's direction.
- A body with a spline face, an edge it cannot rebuild exactly, or a mesh is refused with the reason; nothing is written.
