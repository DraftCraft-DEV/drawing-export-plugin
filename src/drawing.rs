// Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The design as an AutoCAD drawing, in DraftCraft's drawing model (`draftcraft-doc`), which
//! DraftCraft's writers (`draftcraft-io`) save as DWG or DXF.
//!
//! - **Solids** become 3DSOLID entities holding their ACIS: up to AutoCAD 2010 as SAT text
//!   (save format 400) in the entity, scrambled as AutoCAD stores it; from AutoCAD 2013 as SAB
//!   (save format 700) in the file's data store, keyed by the entity's handle, with a GUID in the
//!   entity. Each body is on a layer named after it.
//! - **Sketches** become 2D drawing geometry, where they are in the model, each on a layer named
//!   after the sketch: lines, circles, arcs, ellipses and splines (fit point splines through their
//!   fit points, control point splines with their own knots and weights; a conic as the rational
//!   quadratic spline it is). A sketch on a plane
//!   parallel to XY uses DraftCraft's own entities; one on any other plane is written with its
//!   plane's direction (DXF group 210), as AutoCAD writes a curve drawn in a turned UCS.
//!   Construction geometry is left out.
//!
//! The data store layout and the SAT groups follow DraftCraft's own solid writer
//! (`draftcraft-io`'s `solid_acis` and `dwg::data_store`), by the same authors.

use std::sync::Arc;

use draftcraft_doc::{Common, Drawing, EntityKind, Handle, RawTag, Space, Unknown};
use draftcraft_dxf::Version;
use draftcraft_geom::{Vec2, Vec3};
use serde_json::Value;

/// Most characters of a DXF group value.
const GROUP_CHARS: usize = 255;
/// Bytes of modeler data on one group 310, as AutoCAD's DXF has them.
const BYTES_PER_LINE: usize = 127;
/// The ACIS modeler schema of AutoCAD's data store.
const ASM_SCHEMA: &str = "AcDb3DSolid_ASM_Data";

type P = [f64; 3];

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn unit(a: P) -> Option<P> {
    let l = dot(a, a).sqrt();
    (l.is_finite() && l > 1e-12).then(|| [a[0] / l, a[1] / l, a[2] / l])
}
fn v3(p: P) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn tag(code: i32, value: impl Into<String>) -> RawTag {
    RawTag { code, value: value.into() }
}
fn num(x: f64) -> String {
    // Shortest text that reads back as the same number.
    format!("{x:?}")
}
fn point(out: &mut Vec<RawTag>, code: i32, p: P) {
    out.extend([tag(code, num(p[0])), tag(code + 10, num(p[1])), tag(code + 20, num(p[2]))]);
}

/// A layer name AutoCAD takes: its forbidden characters become `_`, at most 255 characters.
pub fn layer_name(name: &str) -> String {
    let s: String = name.trim().chars().map(|c| if "<>/\\\":;?*|=`,".contains(c) || c.is_control() { '_' } else { c }).take(GROUP_CHARS).collect();
    if s.is_empty() { "0".into() } else { s }
}

/// A file version by its year, as the export options name it.
pub fn version_of(year: &str) -> Option<Version> {
    Some(match year.trim() {
        "2000" => Version::R2000,
        "2004" => Version::R2004,
        "2007" => Version::R2007,
        "2010" => Version::R2010,
        "2013" => Version::R2013,
        "2018" => Version::R2018,
        _ => return None,
    })
}

/// A sketch plane: where its origin is and its axes in the model.
#[derive(Clone, Copy, Debug)]
pub struct Plane {
    o: P,
    x: P,
    y: P,
    n: P,
}

impl Plane {
    pub fn of(v: &Value) -> Option<Plane> {
        let get = |k: &str| -> Option<P> {
            let a = v.get(k)?.as_array()?;
            let f = |i: usize| a.get(i).and_then(Value::as_f64).filter(|x| x.is_finite());
            Some([f(0)?, f(1)?, f(2)?])
        };
        let (o, x, y) = (get("origin")?, unit(get("x_dir")?)?, unit(get("y_dir")?)?);
        Some(Plane { o, x, y, n: unit(cross(x, y))? })
    }
    fn at(&self, p: [f64; 2]) -> P {
        [
            self.o[0] + self.x[0] * p[0] + self.y[0] * p[1],
            self.o[1] + self.x[1] * p[0] + self.y[1] * p[1],
            self.o[2] + self.x[2] * p[0] + self.y[2] * p[1],
        ]
    }
    /// Parallel to XY (either way up).
    fn flat(&self) -> bool {
        self.n[0].abs() < 1e-12 && self.n[1].abs() < 1e-12
    }
}

/// AutoCAD's arbitrary axis rule: the X and Y axes of the object coordinate system of normal `n`.
fn ocs_axes(n: P) -> (P, P) {
    let w = if n[0].abs() < 1.0 / 64.0 && n[1].abs() < 1.0 / 64.0 { [0.0, 1.0, 0.0] } else { [0.0, 0.0, 1.0] };
    let ax = unit(cross(w, n)).unwrap_or([1.0, 0.0, 0.0]);
    let ay = unit(cross(n, ax)).unwrap_or([0.0, 1.0, 0.0]);
    (ax, ay)
}

fn pt2(v: &Value) -> Option<[f64; 2]> {
    let a = v.as_array()?;
    let x = a.first()?.as_f64()?;
    let y = a.get(1)?.as_f64()?;
    (x.is_finite() && y.is_finite()).then_some([x, y])
}

/// What became of a design's sketch curves.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub curves: usize,
    pub skipped: usize,
}

/// The drawing being built.
pub struct Builder {
    pub d: Drawing,
    version: Version,
    sabs: Vec<(Handle, Vec<u8>)>,
    pub counts: Counts,
}

impl Builder {
    pub fn new(version: Version) -> Builder {
        Builder { d: Drawing::new_metric(), version, sabs: Vec::new(), counts: Counts::default() }
    }

    fn add(&mut self, layer: &str, kind: EntityKind) -> Result<Handle, String> {
        let common = Common { layer: layer.to_string(), ..Common::default() };
        self.d.add(&Space::Model, common, kind).map_err(|e| e.to_string())
    }

    /// A solid's ACIS as a 3DSOLID on `layer`: `sat` (save format 400) up to AutoCAD 2010, else
    /// `sab` (save format 700) in the data store.
    pub fn solid(&mut self, layer: &str, sat: &str, sab: Vec<u8>) -> Result<(), String> {
        let mut tags = vec![tag(100, "AcDbModelerGeometry")];
        let store = self.version >= Version::R2013;
        if !store {
            tags.push(tag(70, "1"));
            sat_groups(&scramble(sat), &mut tags);
        }
        if self.version >= Version::R2007 {
            tags.extend([tag(100, "AcDb3dSolid"), tag(350, "0")]);
        }
        let h = self.add(layer, EntityKind::Unknown(Unknown { dxf_type: "3DSOLID".into(), tags }))?;
        if store {
            // The GUID goes after the modeler groups' head, as AutoCAD writes it.
            let g = guid(h, &sab);
            self.d
                .modify_entity(h, |e| {
                    if let EntityKind::Unknown(u) = &mut e.kind {
                        u.tags.splice(1..1, [tag(290, "1"), tag(2, g)]);
                    }
                })
                .map_err(|e| e.to_string())?;
            self.sabs.push((h, sab));
        }
        Ok(())
    }

    /// A sketch's curves (a `sketch.inspect` reply) on `layer`, where the sketch is in the model.
    pub fn sketch(&mut self, layer: &str, reply: &Value) -> Result<(), String> {
        let plane = reply.get("world_plane").or_else(|| reply.get("plane")).and_then(Plane::of).ok_or("the sketch has no plane")?;
        for c in reply.get("curves").and_then(Value::as_array).into_iter().flatten() {
            if c.get("construction").and_then(Value::as_bool) == Some(true) {
                continue;
            }
            if self.curve(layer, &plane, c)? {
                self.counts.curves += 1;
            } else {
                self.counts.skipped += 1;
            }
        }
        Ok(())
    }

    /// One curve; `false` when it is not one this writes or is degenerate.
    fn curve(&mut self, layer: &str, pl: &Plane, c: &Value) -> Result<bool, String> {
        let at = |k: &str| c.get(k).and_then(pt2);
        let kind = c.get("type").and_then(Value::as_str).unwrap_or("");
        let flat = pl.flat();
        // Up is −Z: the sketch's counter-clockwise is the drawing's clockwise.
        let flipped = flat && pl.n[2] < 0.0;
        match kind {
            "line" => {
                let (Some(a), Some(b)) = (at("start_at"), at("end_at")) else { return Ok(false) };
                self.add(layer, EntityKind::Line(draftcraft_doc::Line { a: v3(pl.at(a)), b: v3(pl.at(b)) }))?;
            }
            "circle" | "arc" => {
                let Some(c0) = at("center_at") else { return Ok(false) };
                let (start, end) = (at("start_at"), at("end_at"));
                let r = match c.get("radius").and_then(Value::as_f64) {
                    Some(r) => r,
                    None => start.map_or(0.0, |s| (s[0] - c0[0]).hypot(s[1] - c0[1])),
                };
                if !(r.is_finite() && r > 0.0) {
                    return Ok(false);
                }
                let centre = pl.at(c0);
                // The arc's ends as angles in the drawing plane's own axes.
                let (ax, ay, n) = if flat { ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]) } else { (ocs_axes(pl.n).0, ocs_axes(pl.n).1, pl.n) };
                let ang = |p: [f64; 2]| {
                    let w = pl.at(p);
                    let d = [w[0] - centre[0], w[1] - centre[1], w[2] - centre[2]];
                    dot(d, ay).atan2(dot(d, ax))
                };
                let ends = if kind == "arc" {
                    let (Some(s), Some(e)) = (start, end) else { return Ok(false) };
                    let (a0, a1) = (ang(s), ang(e));
                    Some(if flipped { (a1, a0) } else { (a0, a1) })
                } else {
                    None
                };
                if flat {
                    let center = v3(centre);
                    self.add(
                        layer,
                        match ends {
                            None => EntityKind::Circle(draftcraft_doc::Circle { center, radius: r }),
                            Some((start, end)) => EntityKind::Arc(draftcraft_doc::Arc { center, radius: r, start, end }),
                        },
                    )?;
                } else {
                    let ocs = [dot(centre, ax), dot(centre, ay), dot(centre, n)];
                    let mut tags = vec![tag(100, "AcDbCircle")];
                    point(&mut tags, 10, ocs);
                    tags.push(tag(40, num(r)));
                    point(&mut tags, 210, n);
                    if let Some((a0, a1)) = ends {
                        tags.extend([tag(100, "AcDbArc"), tag(50, num(a0.to_degrees())), tag(51, num(a1.to_degrees()))]);
                    }
                    let t = if ends.is_some() { "ARC" } else { "CIRCLE" };
                    self.add(layer, EntityKind::Unknown(Unknown { dxf_type: t.into(), tags }))?;
                }
            }
            "ellipse" => {
                let (Some(c0), Some(m)) = (at("center_at"), at("major_at")) else { return Ok(false) };
                let minor = c.get("minor_radius").and_then(Value::as_f64).unwrap_or(0.0);
                let (centre, end) = (pl.at(c0), pl.at(m));
                let major = [end[0] - centre[0], end[1] - centre[1], end[2] - centre[2]];
                let len = dot(major, major).sqrt();
                if !(len > 1e-12 && minor > 0.0 && minor <= len * (1.0 + 1e-9)) {
                    return Ok(false);
                }
                let ratio = (minor / len).min(1.0);
                if flat {
                    let e = draftcraft_doc::Ellipse { center: v3(centre), major: v3(major), ratio, start: 0.0, end: std::f64::consts::TAU };
                    self.add(layer, EntityKind::Ellipse(e))?;
                } else {
                    let mut tags = vec![tag(100, "AcDbEllipse")];
                    point(&mut tags, 10, centre);
                    point(&mut tags, 11, major);
                    point(&mut tags, 210, pl.n);
                    tags.extend([tag(40, num(ratio)), tag(41, "0.0"), tag(42, num(std::f64::consts::TAU))]);
                    self.add(layer, EntityKind::Unknown(Unknown { dxf_type: "ELLIPSE".into(), tags }))?;
                }
            }
            "spline" => return self.spline(layer, pl, c),
            "conic" => return self.conic(layer, pl, c),
            _ => return Ok(false),
        }
        Ok(true)
    }

    fn spline(&mut self, layer: &str, pl: &Plane, c: &Value) -> Result<bool, String> {
        let pts: Vec<[f64; 2]> = c.get("points_at").and_then(Value::as_array).into_iter().flatten().filter_map(pt2).collect();
        let control = c.get("control").and_then(Value::as_bool).unwrap_or(false);
        let periodic = c.get("periodic").and_then(Value::as_bool).unwrap_or(false);
        let numbers = |k: &str| -> Vec<f64> { c.get(k).and_then(Value::as_array).into_iter().flatten().filter_map(Value::as_f64).collect() };
        if pts.len() < 2 {
            return Ok(false);
        }
        let degree = c.get("degree").and_then(Value::as_u64).map_or(3, |d| d.clamp(1, 9) as usize);
        // The spline in the sketch plane's own coordinates, as DraftCraft models it.
        let s = if control {
            let mut ctrl: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
            let mut weights = numbers("weights");
            let knots = numbers("knots");
            if periodic {
                // A periodic spline: its first `degree` control points again at the end, over
                // uniform knots.
                let d = degree.min(ctrl.len().saturating_sub(1)).max(1);
                let head: Vec<Vec2> = ctrl.iter().take(d).copied().collect();
                ctrl.extend(head);
                if !weights.is_empty() {
                    let head: Vec<f64> = weights.iter().take(d).copied().collect();
                    weights.extend(head);
                }
                let knots = (0..ctrl.len() + d + 1).map(|i| i as f64).collect();
                draftcraft_geom::Spline {
                    degree: d,
                    knots,
                    control: ctrl,
                    weights,
                    closed: true,
                    ..draftcraft_geom::Spline::from_control(Vec::new(), 1)
                }
            } else {
                let mut s = draftcraft_geom::Spline::from_control(ctrl, degree);
                if knots.len() == s.control.len() + s.degree + 1 {
                    s.knots = knots;
                }
                if weights.len() == s.control.len() && weights.iter().all(|w| w.is_finite() && *w > 0.0) {
                    s.weights = weights;
                }
                s
            }
        } else {
            let fit: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
            draftcraft_geom::Spline::from_fit(&fit, periodic)
        };
        self.place_spline(layer, pl, s)
    }

    /// A conic (`start`, `apex`, `end`, `rho`) exactly: a rational quadratic B-spline with the
    /// apex as its middle control point, weighted `rho / (1 - rho)` as SolidCraft draws it (0.5
    /// is a parabola, less an ellipse's arc, more a hyperbola's).
    fn conic(&mut self, layer: &str, pl: &Plane, c: &Value) -> Result<bool, String> {
        let at = |k: &str| c.get(k).and_then(pt2);
        let (Some(a), Some(apex), Some(b)) = (at("start_at"), at("apex_at"), at("end_at")) else { return Ok(false) };
        let rho = c.get("rho").and_then(Value::as_f64).unwrap_or(f64::NAN);
        if !(rho.is_finite() && rho > 0.0 && rho < 1.0) || (a[0] - b[0]).hypot(a[1] - b[1]) <= 1e-12 {
            return Ok(false);
        }
        let w = rho / (1.0 - rho);
        let control = [a, apex, b].iter().map(|p| Vec2::new(p[0], p[1])).collect();
        let mut s = draftcraft_geom::Spline::from_control(control, 2);
        s.knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        if (w - 1.0).abs() > 1e-12 {
            s.weights = vec![1.0, w, 1.0];
        }
        self.place_spline(layer, pl, s)
    }

    /// A spline in the sketch plane's coordinates, written where the plane is.
    fn place_spline(&mut self, layer: &str, pl: &Plane, s: draftcraft_geom::Spline) -> Result<bool, String> {
        if pl.flat() && pl.n[2] > 0.0 && pl.o[2].abs() <= 1e-12 {
            // On the XY plane, the right way up: DraftCraft's own spline, moved to the plane's origin.
            let mut s = s;
            let shift = |p: Vec2| Vec2::new(p.x + pl.o[0], p.y + pl.o[1]);
            s.control = s.control.into_iter().map(shift).collect();
            s.fit = s.fit.into_iter().map(shift).collect();
            self.add(layer, EntityKind::Spline(s))?;
            return Ok(true);
        }
        self.spline_raw(layer, pl, &s)
    }

    /// A spline as AutoCAD's SPLINE groups: `s` in the sketch plane's coordinates, written in
    /// world coordinates with the plane's direction.
    fn spline_raw(&mut self, layer: &str, pl: &Plane, s: &draftcraft_geom::Spline) -> Result<bool, String> {
        let world = |p: &Vec2| pl.at([p.x, p.y]);
        let rational = !s.weights.is_empty();
        let flags = 8 | i64::from(s.closed) | if s.closed && s.fit.is_empty() { 2 } else { 0 } | if rational { 4 } else { 0 };
        let mut tags = vec![tag(100, "AcDbSpline")];
        point(&mut tags, 210, pl.n);
        tags.extend([
            tag(70, flags.to_string()),
            tag(71, s.degree.to_string()),
            tag(72, s.knots.len().to_string()),
            tag(73, s.control.len().to_string()),
            tag(74, s.fit.len().to_string()),
            tag(42, "1e-10"),
            tag(43, "1e-10"),
        ]);
        if !s.fit.is_empty() {
            tags.push(tag(44, "1e-10"));
        }
        tags.extend(s.knots.iter().map(|k| tag(40, num(*k))));
        for (i, c) in s.control.iter().enumerate() {
            point(&mut tags, 10, world(c));
            if let Some(w) = s.weights.get(i) {
                tags.push(tag(41, num(*w)));
            }
        }
        for f in &s.fit {
            point(&mut tags, 11, world(f));
        }
        self.add(layer, EntityKind::Unknown(Unknown { dxf_type: "SPLINE".into(), tags }))?;
        Ok(true)
    }

    /// The drawing, with the data store of its solids (AutoCAD 2013 and later).
    pub fn finish(mut self) -> Drawing {
        if !self.sabs.is_empty() {
            Arc::make_mut(&mut self.d.foreign).data_store = data_store(&self.sabs);
        }
        self.d
    }
}

/// DXF and DWG store SAT text scrambled: each printable character `c` (`!` to `~`) as `159 - c`.
fn scramble(text: &str) -> String {
    text.chars().map(|c| if ('!'..='~').contains(&c) { char::from(159 - c as u8) } else { c }).collect()
}

/// SAT text as the groups of an entity: each line a group 1, continued in groups 3 past 255
/// characters, a caret written as a caret and a space.
fn sat_groups(sat: &str, out: &mut Vec<RawTag>) {
    for line in sat.lines() {
        let chars: Vec<char> = line.replace('^', "^ ").chars().collect();
        if chars.is_empty() {
            continue;
        }
        let mut at = 0;
        let mut first = true;
        while at < chars.len() {
            // Never end a part between a caret and its space.
            let mut end = (at + GROUP_CHARS).min(chars.len());
            if end < chars.len() && chars.get(end - 1) == Some(&'^') {
                end -= 1;
            }
            out.push(tag(if first { 1 } else { 3 }, chars.get(at..end).unwrap_or(&[]).iter().collect::<String>()));
            first = false;
            at = end;
        }
    }
}

/// A GUID for the solid's entity, the same each time the same solid is saved.
fn guid(h: Handle, data: &[u8]) -> String {
    let mut a: u64 = 0xcbf2_9ce4_8422_2325 ^ h.0;
    let mut b: u64 = 0x8422_2325_cbf2_9ce4 ^ h.0.rotate_left(17);
    for &x in data {
        a = (a ^ u64::from(x)).wrapping_mul(0x0000_0100_0000_01b3);
        b = (b ^ u64::from(x)).wrapping_mul(0x0000_0100_0000_01b3).rotate_left(5);
    }
    // Version 4, variant 1, as a random GUID.
    let c = (((a >> 16) & 0x0fff) | 0x4000) as u16;
    let v = ((b >> 48) & 0x3fff | 0x8000) as u16;
    format!("{{{:08x}-{:04x}-{c:04x}-{v:04x}-{:012x}}}", (a >> 32) as u32, (a & 0xffff) as u16, b & 0xffff_ffff_ffff)
}

/// The groups of an ACDSDATA section holding the solids' SAB, laid out as AutoCAD writes one.
fn data_store(records: &[(Handle, Vec<u8>)]) -> Vec<RawTag> {
    let mut t = vec![tag(70, "2"), tag(71, "4")];
    t.extend([
        tag(0, "ACDSSCHEMA"),
        tag(90, "0"),
        tag(1, ASM_SCHEMA),
        tag(2, "AcDbDs::ID"),
        tag(280, "10"),
        tag(91, "8"),
        tag(2, "ASM_Data"),
        tag(280, "15"),
        tag(91, "0"),
    ]);
    for (id, name) in [(1, "AcDbDs::TreatedAsObjectData"), (2, "AcDbDs::Legacy")] {
        t.extend([tag(101, "ACDSRECORD"), tag(95, "0"), tag(90, id.to_string()), tag(2, name), tag(280, "1"), tag(291, "1")]);
    }
    t.extend([tag(101, "ACDSRECORD"), tag(1, "AcDbDs::ID"), tag(90, "3"), tag(2, "AcDs:Indexable"), tag(280, "1"), tag(291, "1")]);
    t.extend([tag(101, "ACDSRECORD"), tag(1, "AcDbDs::ID"), tag(90, "4"), tag(2, "AcDbDs::HandleAttribute"), tag(280, "7"), tag(282, "1")]);
    for (i, (schema, property)) in [
        ("AcDbDs::TreatedAsObjectDataSchema", "AcDbDs::TreatedAsObjectData"),
        ("AcDbDs::LegacySchema", "AcDbDs::Legacy"),
        ("AcDbDs::IndexedPropertySchema", "AcDs:Indexable"),
    ]
    .iter()
    .enumerate()
    {
        t.extend([tag(0, "ACDSSCHEMA"), tag(90, (i + 1).to_string()), tag(1, *schema), tag(2, *property), tag(280, "1"), tag(91, "0")]);
    }
    t.extend([
        tag(0, "ACDSSCHEMA"),
        tag(90, "4"),
        tag(1, "AcDbDs::HandleAttributeSchema"),
        tag(2, "AcDbDs::HandleAttribute"),
        tag(280, "7"),
        tag(91, "1"),
        tag(284, "1"),
    ]);
    for (h, sab) in records {
        t.extend([
            tag(0, "ACDSRECORD"),
            tag(90, "0"),
            tag(2, "AcDbDs::ID"),
            tag(280, "10"),
            tag(320, format!("{:X}", h.0)),
            tag(2, "ASM_Data"),
            tag(280, "15"),
            tag(94, sab.len().to_string()),
        ]);
        t.extend(sab.chunks(BYTES_PER_LINE).map(|c| tag(310, c.iter().map(|b| format!("{b:02X}")).collect::<String>())));
    }
    t
}
