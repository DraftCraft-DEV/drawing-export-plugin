// Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The design's exact solids, rebuilt from what SolidCraft's read-only commands say about them.
//!
//! An exporter reads the design only through read-only commands, and none of them hands over a
//! body's B-rep. Together they say enough to rebuild it exactly:
//!
//! - `model.faces`: each face's exact surface (a plane, cylinder, cone, sphere or torus, with its
//!   placement and sizes) and a point on it;
//! - `model.edges`: each edge's exact ends and the two faces it joins (in its name);
//! - `inspect.classify_points`: which side of each curved face is outside;
//! - `inspect.measure`: the body's exact volume, to check the rebuilt solid against.
//!
//! Each edge's curve is worked out from its two surfaces (a line, circle or ellipse that lies on
//! both, checked along its length); each face's edges are put in order in the surface's own
//! coordinates, which also places seams; the faces become STEP, which solidcore reads back as a
//! solid. A body is written only when that solid has the volume and the faces SolidCraft
//! measures. A face on a spline surface, or an edge that is none of those curves, refuses the
//! body with the face or edge named: the exporter never writes a solid it is not sure of.

use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;

use serde_json::{Value, json};

type P = [f64; 3];

fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: P, k: f64) -> P {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn len(a: P) -> f64 {
    dot(a, a).sqrt()
}
fn dist(a: P, b: P) -> f64 {
    len(sub(a, b))
}
fn unit(a: P) -> Option<P> {
    let l = len(a);
    (l.is_finite() && l > 1e-12).then(|| mul(a, 1.0 / l))
}
/// `a` without its part along the unit vector `n`.
fn flat(a: P, n: P) -> P {
    sub(a, mul(n, dot(a, n)))
}
/// A unit vector square to the unit vector `n`.
fn square_to(n: P) -> P {
    let pick = if n[0].abs() < 0.6 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    unit(flat(pick, n)).unwrap_or([0.0, 0.0, 1.0])
}
/// `a` turned into `[0, 2π)`.
fn wrap(a: f64) -> f64 {
    a.rem_euclid(TAU)
}

/// A face's surface, as `model.faces` gives it. Axes are unit vectors.
#[derive(Clone, Debug)]
enum Surface {
    Plane {
        o: P,
        n: P,
    },
    Cylinder {
        o: P,
        a: P,
        r: f64,
    },
    /// Opening along `a` from `apex`, at `half` radians.
    Cone {
        apex: P,
        a: P,
        half: f64,
    },
    Sphere {
        c: P,
        r: f64,
    },
    Torus {
        c: P,
        a: P,
        major: f64,
        minor: f64,
    },
}

impl Surface {
    /// How far `p` is from the surface.
    fn distance(&self, p: P) -> f64 {
        match *self {
            Surface::Plane { o, n } => dot(sub(p, o), n).abs(),
            Surface::Cylinder { o, a, r } => (len(flat(sub(p, o), a)) - r).abs(),
            Surface::Cone { apex, a, half } => {
                let w = sub(p, apex);
                let (h, rho) = (dot(w, a), len(flat(w, a)));
                // Past the apex the nearest point is the apex itself.
                if h * half.cos() + rho * half.sin() < 0.0 { len(w) } else { (rho * half.cos() - h * half.sin()).abs() }
            }
            Surface::Sphere { c, r } => (dist(p, c) - r).abs(),
            Surface::Torus { c, a, major, minor } => {
                let w = sub(p, c);
                let (h, rho) = (dot(w, a), len(flat(w, a)));
                (((rho - major).powi(2) + h * h).sqrt() - minor).abs()
            }
        }
    }

    /// The axis it turns about, as a point and a unit direction.
    fn axis(&self) -> Option<(P, P)> {
        match *self {
            Surface::Cylinder { o, a, .. } => Some((o, a)),
            Surface::Cone { apex, a, .. } => Some((apex, a)),
            Surface::Torus { c, a, .. } => Some((c, a)),
            Surface::Plane { .. } | Surface::Sphere { .. } => None,
        }
    }

    /// The surface's own normal at `p` (`∂u × ∂v` of [`Frame::uv`]).
    fn normal(&self, p: P) -> Option<P> {
        match *self {
            Surface::Plane { n, .. } => Some(n),
            Surface::Cylinder { o, a, .. } => unit(flat(sub(p, o), a)),
            Surface::Cone { apex, a, half } => {
                let radial = unit(flat(sub(p, apex), a))?;
                Some(sub(mul(radial, half.cos()), mul(a, half.sin())))
            }
            Surface::Sphere { c, .. } => unit(sub(p, c)),
            Surface::Torus { c, a, major, .. } => {
                let radial = unit(flat(sub(p, c), a))?;
                unit(sub(p, add(c, mul(radial, major))))
            }
        }
    }
}

/// A curve: a line, or a circle or ellipse (`a` along `x`, `b` along `n × x`).
#[derive(Clone, Debug)]
enum Curve {
    Line { p: P, d: P },
    Conic { c: P, n: P, x: P, a: f64, b: f64 },
}

impl Curve {
    fn at(&self, t: f64) -> P {
        match *self {
            Curve::Line { p, d } => add(p, mul(d, t)),
            Curve::Conic { c, n, x, a, b } => add(c, add(mul(x, a * t.cos()), mul(cross(n, x), b * t.sin()))),
        }
    }

    fn param(&self, q: P) -> f64 {
        match *self {
            Curve::Line { p, d } => dot(sub(q, p), d),
            Curve::Conic { c, n, x, a, b } => {
                let w = sub(q, c);
                (dot(w, cross(n, x)) / b).atan2(dot(w, x) / a)
            }
        }
    }

    /// The same conic run the other way round.
    fn turned(&self) -> Curve {
        match *self {
            Curve::Conic { c, n, x, a, b } => Curve::Conic { c, n: mul(n, -1.0), x, a, b },
            Curve::Line { p, d } => Curve::Line { p, d: mul(d, -1.0) },
        }
    }

    fn circle(c: P, n: P, through: P) -> Option<Curve> {
        let x = flat(sub(through, c), n);
        let r = len(x);
        Some(Curve::Conic { c, n, x: unit(x)?, a: r, b: r })
    }
}

/// An edge's curve from its start (parameter `t0`) to its end (`t1 > t0`).
#[derive(Clone, Debug)]
struct Arc {
    curve: Curve,
    t0: f64,
    t1: f64,
}

impl Arc {
    fn at(&self, s: f64) -> P {
        self.curve.at(self.t0 + (self.t1 - self.t0) * s)
    }
    fn samples(&self, n: usize) -> Vec<P> {
        (0..=n).map(|i| self.at(i as f64 / n as f64)).collect()
    }
    fn length(&self) -> f64 {
        self.samples(256).windows(2).map(|w| dist(w[0], w[1])).sum()
    }
}

/// One face as `model.faces` gives it.
#[derive(Clone, Debug)]
struct Face {
    name: String,
    surface: Surface,
    point: P,
}

/// One edge as `model.edges` gives it.
#[derive(Clone, Debug)]
struct Edge {
    name: String,
    start: P,
    end: P,
    mid: P,
    length: f64,
}

fn point(v: &Value) -> Option<P> {
    let a = v.as_array()?;
    if a.len() != 3 {
        return None;
    }
    let p = [a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?];
    p.iter().all(|x| x.is_finite()).then_some(p)
}
fn number(v: &Value) -> Option<f64> {
    v.as_f64().filter(|x| x.is_finite())
}

fn faces_of(reply: &Value, body: &str) -> Result<Vec<Face>, String> {
    let list = reply.get("faces").and_then(Value::as_array).ok_or_else(|| format!("{body}: model.faces gave no faces"))?;
    let mut out = Vec::with_capacity(list.len());
    for f in list {
        let name = f.get("name").and_then(Value::as_str).ok_or_else(|| format!("{body}: a face has no name"))?.to_string();
        let kind = f.get("surface_type").and_then(Value::as_str).unwrap_or("other");
        let bad = |what: &str| format!("{body}: face {name}: model.faces gave no {what}");
        let p = f.get("point").and_then(point).ok_or_else(|| bad("point on it"))?;
        let surface = match kind {
            "plane" => Surface::Plane { o: p, n: f.get("plane_normal").and_then(point).and_then(unit).ok_or_else(|| bad("normal"))? },
            "cylinder" => {
                let c = f.get("cylinder").ok_or_else(|| bad("cylinder"))?;
                Surface::Cylinder {
                    o: c.get("origin").and_then(point).ok_or_else(|| bad("cylinder origin"))?,
                    a: c.get("axis").and_then(point).and_then(unit).ok_or_else(|| bad("cylinder axis"))?,
                    r: c.get("radius").and_then(number).filter(|r| *r > 0.0).ok_or_else(|| bad("cylinder radius"))?,
                }
            }
            "cone" => {
                let c = f.get("cone").ok_or_else(|| bad("cone"))?;
                let half = c.get("half_angle_deg").and_then(number).filter(|d| *d > 0.0 && *d < 90.0).ok_or_else(|| bad("cone angle"))?;
                Surface::Cone {
                    apex: c.get("apex").and_then(point).ok_or_else(|| bad("cone apex"))?,
                    a: c.get("axis").and_then(point).and_then(unit).ok_or_else(|| bad("cone axis"))?,
                    half: half.to_radians(),
                }
            }
            "sphere" => {
                let c = f.get("sphere").ok_or_else(|| bad("sphere"))?;
                Surface::Sphere {
                    c: c.get("center").and_then(point).ok_or_else(|| bad("sphere centre"))?,
                    r: c.get("radius").and_then(number).filter(|r| *r > 0.0).ok_or_else(|| bad("sphere radius"))?,
                }
            }
            "torus" => {
                let c = f.get("torus").ok_or_else(|| bad("torus"))?;
                Surface::Torus {
                    c: c.get("center").and_then(point).ok_or_else(|| bad("torus centre"))?,
                    a: c.get("axis").and_then(point).and_then(unit).ok_or_else(|| bad("torus axis"))?,
                    major: c.get("major").and_then(number).filter(|r| *r > 0.0).ok_or_else(|| bad("torus radius"))?,
                    minor: c.get("minor").and_then(number).filter(|r| *r > 0.0).ok_or_else(|| bad("torus tube radius"))?,
                }
            }
            other => {
                return Err(format!("{body}: face {name} is a {other} surface; the ACIS Exporter writes planes, cylinders, cones, spheres and tori"));
            }
        };
        out.push(Face { name, surface, point: p });
    }
    Ok(out)
}

fn edges_of(reply: &Value, body: &str) -> Result<Vec<Edge>, String> {
    let list = reply.get("edges").and_then(Value::as_array).ok_or_else(|| format!("{body}: model.edges gave no edges"))?;
    let mut out = Vec::with_capacity(list.len());
    for (i, e) in list.iter().enumerate() {
        let name = e.get("name").and_then(Value::as_str).ok_or_else(|| format!("{body}: edge {i} has no name"))?.to_string();
        let bad = |what: &str| format!("{body}: edge {name}: model.edges gave no {what}");
        out.push(Edge {
            start: e.get("start").and_then(point).ok_or_else(|| bad("start"))?,
            end: e.get("end").and_then(point).ok_or_else(|| bad("end"))?,
            mid: e.get("mid").and_then(point).ok_or_else(|| bad("middle"))?,
            length: e.get("length").and_then(number).ok_or_else(|| bad("length"))?,
            name,
        });
    }
    Ok(out)
}

/// The faces an edge joins, from its name `<face A>|<face B>` (one face for a seam), with an
/// optional `~N` that numbers repeated names. Face names may hold `|` themselves.
fn edge_faces(name: &str, faces: &[Face]) -> Option<(usize, usize)> {
    let find = |n: &str| faces.iter().position(|f| f.name == n);
    let bare = match name.rsplit_once('~') {
        Some((head, n)) if !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) => [name, head],
        _ => [name, name],
    };
    for whole in bare {
        if let Some(i) = find(whole) {
            return Some((i, i));
        }
        for (at, _) in whole.match_indices('|') {
            if let (Some(a), Some(b)) = (find(&whole[..at]), find(&whole[at + 1..])) {
                return Some((a, b));
            }
        }
    }
    None
}

/// How closely things must agree, from the body's size.
#[derive(Clone, Copy, Debug)]
struct Tol {
    /// A point on a surface or curve.
    on: f64,
    /// `model.edges`' middle point, which is on the edge's polyline, not its curve.
    mid: f64,
}

/// The curves an edge joining `a` and `b` may follow, each checked by [`fits`].
fn candidates(a: &Surface, b: &Surface, e: &Edge) -> Vec<Curve> {
    let mut out = Vec::new();
    let closed = dist(e.start, e.end) <= 1e-9 * (1.0 + len(e.start));
    if !closed && let Some(d) = unit(sub(e.end, e.start)) {
        out.push(Curve::Line { p: e.start, d });
    }
    for s in [a, b] {
        // A circle about the axis of a surface of revolution: where it meets a plane square to
        // its axis, another surface on the same axis, or itself along a seam.
        if let Some((o, ax)) = s.axis() {
            let c = add(o, mul(ax, dot(sub(e.start, o), ax)));
            out.extend(Curve::circle(c, ax, e.start));
        }
        match *s {
            Surface::Sphere { c, .. } => {
                // A great circle: a seam, or where a plane through the centre meets it.
                for other in [e.mid, e.end] {
                    if let Some(n) = unit(cross(sub(e.start, c), sub(other, c))) {
                        out.extend(Curve::circle(c, n, e.start));
                    }
                }
                for t in [a, b] {
                    if let Surface::Plane { o, n } = *t {
                        out.extend(Curve::circle(sub(c, mul(n, dot(sub(c, o), n))), n, e.start));
                    }
                }
            }
            Surface::Torus { c, a: ax, major, .. } => {
                // The tube's circle through the start: a seam, or a plane through the axis.
                if let Some(radial) = unit(flat(sub(e.start, c), ax)) {
                    let centre = add(c, mul(radial, major));
                    out.extend(Curve::circle(centre, cross(ax, radial), e.start));
                }
            }
            _ => {}
        }
    }
    // An ellipse where a plane cuts a cylinder slantwise: the face's plane, or the plane of the
    // edge itself (two cylinders of one radius whose axes cross meet in plane ellipses).
    let mut planes: Vec<(P, P)> = [a, b].iter().filter_map(|s| if let Surface::Plane { o, n } = **s { Some((o, n)) } else { None }).collect();
    if !closed && let Some(n) = unit(cross(sub(e.mid, e.start), sub(e.end, e.start))) {
        planes.push((e.start, n));
    }
    for (po, pn) in planes {
        for s in [a, b] {
            if let Surface::Cylinder { o, a: ax, r } = *s {
                let cos = dot(ax, pn);
                if cos.abs() < 1e-9 || cos.abs() > 1.0 - 1e-12 {
                    continue;
                }
                let c = add(o, mul(ax, dot(sub(po, o), pn) / cos));
                if let Some(minor) = unit(cross(pn, ax)) {
                    let major = cross(minor, pn);
                    // `x` is the major axis, so `n × x` is ±minor.
                    out.push(Curve::Conic { c, n: pn, x: major, a: r / cos.abs(), b: r });
                }
            }
        }
    }
    out
}

/// `curve` as the edge's arc, when it runs through the edge's ends and middle, lies on both
/// faces' surfaces along its length, and is as long as the edge.
fn fits(curve: &Curve, a: &Surface, b: &Surface, e: &Edge, tol: Tol) -> Option<Arc> {
    let closed = dist(e.start, e.end) <= tol.on;
    let arcs: Vec<Arc> = match curve {
        Curve::Line { .. } => {
            let (t0, t1) = (curve.param(e.start), curve.param(e.end));
            vec![Arc { curve: curve.clone(), t0, t1 }]
        }
        Curve::Conic { .. } => [curve.clone(), curve.turned()]
            .into_iter()
            .map(|c| {
                let t0 = c.param(e.start);
                let span = if closed { TAU } else { wrap(c.param(e.end) - t0) };
                Arc { curve: c, t0, t1: t0 + span }
            })
            .collect(),
    };
    let mut best: Option<(f64, Arc)> = None;
    for arc in arcs {
        if arc.t1 - arc.t0 <= 0.0 || dist(arc.at(0.0), e.start) > tol.on || dist(arc.at(1.0), e.end) > tol.on {
            continue;
        }
        let pts = arc.samples(32);
        if pts.iter().any(|p| a.distance(*p) > tol.on || b.distance(*p) > tol.on) {
            continue;
        }
        let length = arc.length();
        if (length - e.length).abs() > (0.02 * length).max(tol.mid) {
            continue;
        }
        let near = arc.samples(256).iter().map(|p| dist(*p, e.mid)).fold(f64::INFINITY, f64::min);
        if near > tol.mid {
            continue;
        }
        if best.as_ref().is_none_or(|(d, _)| near < *d) {
            best = Some((near, arc));
        }
    }
    best.map(|(_, arc)| arc)
}

/// The face's coordinates `(u, v)`: `u` round the axis (periodic) on surfaces of revolution and
/// spheres, `v` round the tube (periodic) on a torus; `∂u × ∂v` is [`Surface::normal`].
#[derive(Clone, Debug)]
struct Frame {
    surface: Surface,
    /// The axis for `u` (a sphere's is chosen), and the direction `u = 0`.
    k: P,
    x: P,
    /// Where `u` (and a torus's `v`) start: the face lies in `[u0, u0 + 2π)`.
    u0: f64,
    v0: f64,
}

impl Frame {
    fn periodic(&self) -> (bool, bool) {
        match self.surface {
            Surface::Plane { .. } => (false, false),
            Surface::Torus { .. } => (true, true),
            _ => (true, false),
        }
    }

    /// Raw coordinates, `u` (and a torus's `v`) in `(-π, π]`.
    fn raw(&self, p: P) -> (f64, f64) {
        let y = cross(self.k, self.x);
        match self.surface {
            Surface::Plane { o, .. } => (dot(sub(p, o), self.x), dot(sub(p, o), y)),
            Surface::Cylinder { o, .. } | Surface::Cone { apex: o, .. } => {
                let w = sub(p, o);
                (dot(w, y).atan2(dot(w, self.x)), dot(w, self.k))
            }
            Surface::Sphere { c, r } => {
                let w = sub(p, c);
                (dot(w, y).atan2(dot(w, self.x)), (dot(w, self.k) / r).clamp(-1.0, 1.0).asin())
            }
            Surface::Torus { c, major, .. } => {
                let w = sub(p, c);
                let rho = len(flat(w, self.k));
                (dot(w, y).atan2(dot(w, self.x)), dot(w, self.k).atan2(rho - major))
            }
        }
    }

    /// Whether `p` is where the coordinates fold to one point (a sphere's poles, a cone's apex).
    fn pinched(&self, p: P, tol: Tol) -> bool {
        match self.surface {
            Surface::Sphere { c, .. } => len(flat(sub(p, c), self.k)) <= tol.on,
            Surface::Cone { apex, .. } => dist(p, apex) <= tol.on,
            _ => false,
        }
    }
}

/// One use of an edge by a face: its points in the face's coordinates, start to end.
#[derive(Clone, Debug)]
struct Use {
    edge: usize,
    /// Whether it runs along the edge's curve.
    forward: bool,
    uv: Vec<(f64, f64)>,
}

impl Use {
    fn turned(&self) -> Use {
        let mut uv = self.uv.clone();
        uv.reverse();
        Use { edge: self.edge, forward: !self.forward, uv }
    }
}

/// The edge's points in the face's coordinates, unwrapped along the edge from its middle,
/// which lies inside the face's `[u0, u0 + 2π)`.
fn unwrapped(frame: &Frame, pts: &[P], tol: Tol) -> Vec<(f64, f64)> {
    let (pu, pv) = frame.periodic();
    let raw: Vec<(f64, f64)> = pts.iter().map(|p| frame.raw(*p)).collect();
    let mut out = raw.clone();
    let m = raw.len() / 2;
    let place = |x: f64, base: f64| base + wrap(x - base);
    if pu {
        out[m].0 = place(raw[m].0, frame.u0);
    }
    if pv {
        out[m].1 = place(raw[m].1, frame.v0);
    }
    let step = |prev: f64, x: f64| prev + (x - prev + PI).rem_euclid(TAU) - PI;
    for i in (m + 1)..raw.len() {
        if pu {
            out[i].0 = step(out[i - 1].0, raw[i].0);
        }
        if pv {
            out[i].1 = step(out[i - 1].1, raw[i].1);
        }
    }
    for i in (0..m).rev() {
        if pu {
            out[i].0 = step(out[i + 1].0, raw[i].0);
        }
        if pv {
            out[i].1 = step(out[i + 1].1, raw[i].1);
        }
    }
    // At a pinched point `u` means nothing: take its neighbour's, so the point sits on the
    // pinched line where the edge meets it.
    let n = pts.len();
    if n > 1 {
        if frame.pinched(pts[0], tol) {
            out[0].0 = out[1].0;
        }
        if frame.pinched(pts[n - 1], tol) {
            out[n - 1].0 = out[n - 2].0;
        }
    }
    out
}

/// Where to start `u` so that none of `us` (angles) is cut: in the middle of the widest gap.
fn widest_gap(us: &mut [f64]) -> f64 {
    for u in us.iter_mut() {
        *u = wrap(*u);
    }
    us.sort_by(f64::total_cmp);
    let mut best = (0.0, 0.0);
    for (i, u) in us.iter().enumerate() {
        let next = if i + 1 < us.len() { us[i + 1] } else { us[0] + TAU };
        if next - u > best.0 {
            best = (next - u, u + (next - u) / 2.0);
        }
    }
    best.1
}

/// A face's loops, ordered, each with its uses.
fn loops(face: &Face, uses_of: &[(usize, Arc)], seams: &[usize], tol: Tol) -> Result<(Frame, Vec<Vec<Use>>), String> {
    let samples = |arc: &Arc| arc.samples(24);
    // The frame: a sphere turns about its seam, or else about an axis square to the face's point,
    // so its poles are where its edges are pinched or far from the face.
    let (k, x) = match face.surface {
        Surface::Plane { n, .. } => (n, square_to(n)),
        Surface::Sphere { c, .. } => {
            let seam = seams.iter().filter_map(|i| uses_of.iter().find(|(e, _)| e == i)).find_map(|(_, arc)| unit(sub(arc.at(1.0), arc.at(0.0))));
            let k = seam.or_else(|| unit(sub(face.point, c)).map(square_to)).unwrap_or([0.0, 0.0, 1.0]);
            (k, square_to(k))
        }
        Surface::Cylinder { a, .. } | Surface::Cone { a, .. } | Surface::Torus { a, .. } => (a, square_to(a)),
    };
    let mut frame = Frame { surface: face.surface.clone(), k, x, u0: 0.0, v0: 0.0 };
    let (pu, pv) = frame.periodic();
    // Seams lie along u = const (a cut across `u`) or, on a torus, v = const.
    let mut u_seam = None;
    let mut v_seam = None;
    for i in seams {
        if let Some((_, arc)) = uses_of.iter().find(|(e, _)| e == i) {
            let uv: Vec<(f64, f64)> = samples(arc).iter().filter(|p| !frame.pinched(**p, tol)).map(|p| frame.raw(*p)).collect();
            let spread = |f: fn(&(f64, f64)) -> f64| {
                let first = uv.first().map(f).unwrap_or(0.0);
                uv.iter().map(|q| (f(q) - first + PI).rem_euclid(TAU) - PI).fold(0.0_f64, |m, d| m.max(d.abs()))
            };
            if spread(|q| q.0) < 1e-6 {
                u_seam = uv.first().map(|q| q.0);
            } else if pv && spread(|q| q.1) < 1e-6 {
                v_seam = uv.first().map(|q| q.1);
            }
        }
    }
    if pu {
        frame.u0 = match u_seam {
            Some(u) => u,
            None => {
                let mut us: Vec<f64> =
                    uses_of.iter().flat_map(|(_, arc)| samples(arc)).filter(|p| !frame.pinched(*p, tol)).map(|p| frame.raw(p).0).collect();
                us.push(frame.raw(face.point).0);
                widest_gap(&mut us)
            }
        };
    }
    if pv {
        frame.v0 = match v_seam {
            Some(v) => v,
            None => {
                let mut vs: Vec<f64> = uses_of.iter().flat_map(|(_, arc)| samples(arc)).map(|p| frame.raw(p).1).collect();
                vs.push(frame.raw(face.point).1);
                widest_gap(&mut vs)
            }
        };
    }
    // Each use in the face's coordinates; a seam twice, one copy a period on.
    let mut uses = Vec::new();
    for (edge, arc) in uses_of {
        let uv = unwrapped(&frame, &samples(arc), tol);
        if seams.contains(edge) {
            let near = |x: f64, base: f64| (x - base).abs() < PI;
            let mid = uv[uv.len() / 2];
            let (du, dv) = if u_seam.is_some() && pu && (v_seam.is_none() || (mid.0 - frame.u0).abs() < 1e-6 || (mid.0 - frame.u0 - TAU).abs() < 1e-6)
            {
                (if near(mid.0, frame.u0) { TAU } else { -TAU }, 0.0)
            } else {
                (0.0, if near(mid.1, frame.v0) { TAU } else { -TAU })
            };
            let copy: Vec<(f64, f64)> = uv.iter().map(|(u, v)| (u + du, v + dv)).collect();
            uses.push(Use { edge: *edge, forward: true, uv });
            uses.push(Use { edge: *edge, forward: true, uv: copy });
        } else {
            uses.push(Use { edge: *edge, forward: true, uv });
        }
    }
    // Chain the uses end to start. Ends meet where their coordinates agree, or anywhere along a
    // pinched line (a sphere's pole, a cone's apex) at the same point.
    let ang = 1e-6;
    let scale = match face.surface {
        Surface::Plane { .. } => tol.on,
        Surface::Cylinder { .. } | Surface::Cone { .. } => tol.on,
        _ => ang,
    };
    let meets = |p: (f64, f64), q: (f64, f64), p3: P| {
        let du = (p.0 - q.0).abs();
        let dv = (p.1 - q.1).abs();
        let pinch = frame.pinched(p3, tol);
        let u_ok = if matches!(face.surface, Surface::Plane { .. }) { du <= tol.on } else { du <= ang || pinch };
        u_ok && dv <= scale.max(ang)
    };
    let three_d = |u: &Use, at_end: bool| {
        let arc = &uses_of.iter().find(|(e, _)| *e == u.edge).map(|(_, a)| a.clone());
        arc.as_ref().map(|a| if at_end == u.forward { a.at(1.0) } else { a.at(0.0) })
    };
    let mut left: Vec<Option<Use>> = uses.into_iter().map(Some).collect();
    let mut out: Vec<Vec<Use>> = Vec::new();
    while let Some(first) = left.iter_mut().find_map(Option::take) {
        let mut chain = vec![first];
        while let (Some(last), Some(head)) = (chain.last(), chain.first()) {
            let end = *last.uv.last().unwrap_or(&(0.0, 0.0));
            let end3 = three_d(last, true).unwrap_or([f64::NAN; 3]);
            let start = *head.uv.first().unwrap_or(&(0.0, 0.0));
            let start3 = three_d(head, false).unwrap_or([f64::NAN; 3]);
            if chain.len() > 1 && dist(end3, start3) <= tol.on && meets(end, start, end3) {
                break;
            }
            let mut next = None;
            for (i, slot) in left.iter().enumerate() {
                if let Some(u) = slot {
                    for cand in [u.clone(), u.turned()] {
                        let s3 = three_d(&cand, false).unwrap_or([f64::NAN; 3]);
                        let s = *cand.uv.first().unwrap_or(&(0.0, 0.0));
                        if dist(s3, end3) <= tol.on && meets(end, s, end3) {
                            next = Some((i, cand));
                            break;
                        }
                    }
                }
                if next.is_some() {
                    break;
                }
            }
            match next {
                Some((i, cand)) => {
                    left[i] = None;
                    chain.push(cand);
                }
                None => {
                    // A closed edge on its own is a loop.
                    if chain.len() == 1 && dist(end3, start3) <= tol.on && meets(end, start, end3) {
                        break;
                    }
                    return Err(format!("face {}: its edges do not close into loops", face.name));
                }
            }
        }
        out.push(chain);
    }
    // The outer loop runs anticlockwise in (u, v), the others clockwise.
    let area = |l: &[Use]| {
        let pts: Vec<(f64, f64)> = l.iter().flat_map(|u| u.uv.iter().copied()).collect();
        let n = pts.len();
        (0..n)
            .map(|i| {
                let (a, b) = (pts[i], pts[(i + 1) % n]);
                a.0 * b.1 - b.0 * a.1
            })
            .sum::<f64>()
            / 2.0
    };
    let outer = (0..out.len()).max_by(|a, b| area(&out[*a]).abs().total_cmp(&area(&out[*b]).abs())).unwrap_or(0);
    for (i, l) in out.iter_mut().enumerate() {
        let a = area(l);
        if (i == outer) != (a > 0.0) {
            l.reverse();
            for u in l.iter_mut() {
                *u = u.turned();
            }
        }
    }
    Ok((frame, out))
}

/// STEP entities, numbered as they are written.
struct Step {
    text: String,
    next: u64,
}

impl Step {
    fn add(&mut self, entity: String) -> u64 {
        let id = self.next;
        self.next += 1;
        let _ = writeln!(self.text, "#{id}={entity};");
        id
    }
    fn real(x: f64) -> String {
        let s = format!("{x:.17E}");
        // STEP reals need a point: 1.E0, not 1E0.
        if s.contains('.') { s } else { s.replacen('E', ".E", 1) }
    }
    fn point(&mut self, p: P) -> u64 {
        self.add(format!("CARTESIAN_POINT('',({},{},{}))", Self::real(p[0]), Self::real(p[1]), Self::real(p[2])))
    }
    fn direction(&mut self, d: P) -> u64 {
        self.add(format!("DIRECTION('',({},{},{}))", Self::real(d[0]), Self::real(d[1]), Self::real(d[2])))
    }
    fn placement(&mut self, o: P, z: P, x: P) -> u64 {
        let (o, z, x) = (self.point(o), self.direction(z), self.direction(x));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
}
/// One body's rebuilt faces as a STEP `MANIFOLD_SOLID_BREP`.
fn write_body(
    step: &mut Step,
    name: &str,
    faces: &[Face],
    arcs: &[Option<Arc>],
    loops_of: &[(Frame, Vec<Vec<Use>>, bool)],
    tol: Tol,
) -> Result<(), String> {
    let mut surfaces = Vec::with_capacity(faces.len());
    for (face, (frame, _, _)) in faces.iter().zip(loops_of) {
        // A round surface's angle starts where the face is cut (its seam), so the face lies in
        // one turn of it.
        let seam_x = add(mul(frame.x, frame.u0.cos()), mul(cross(frame.k, frame.x), frame.u0.sin()));
        let surface = match face.surface {
            Surface::Plane { o, n } => {
                let ax = step.placement(o, n, frame.x);
                step.add(format!("PLANE('',#{ax})"))
            }
            Surface::Cylinder { o, a, r } => {
                let ax = step.placement(o, a, seam_x);
                step.add(format!("CYLINDRICAL_SURFACE('',#{ax},{})", Step::real(r)))
            }
            Surface::Cone { apex, a, half } => {
                // STEP places a cone where its radius is given, away from the apex.
                let d = dot(sub(face.point, apex), a).abs().max(tol.on * 1e3);
                let ax = step.placement(add(apex, mul(a, d)), a, seam_x);
                step.add(format!("CONICAL_SURFACE('',#{ax},{},{})", Step::real(d * half.tan()), Step::real(half)))
            }
            Surface::Sphere { c, r } => {
                let ax = step.placement(c, frame.k, seam_x);
                step.add(format!("SPHERICAL_SURFACE('',#{ax},{})", Step::real(r)))
            }
            Surface::Torus { c, a, major, minor } => {
                let ax = step.placement(c, a, seam_x);
                step.add(format!("TOROIDAL_SURFACE('',#{ax},{},{})", Step::real(major), Step::real(minor)))
            }
        };
        surfaces.push(surface);
    }
    // Vertices, shared by every edge that ends at the same point.
    let mut vertices: Vec<(P, u64)> = Vec::new();
    let mut vertex = |step: &mut Step, p: P| -> u64 {
        if let Some((_, id)) = vertices.iter().find(|(q, _)| dist(*q, p) <= tol.on) {
            return *id;
        }
        let pt = step.point(p);
        let id = step.add(format!("VERTEX_POINT('',#{pt})"));
        vertices.push((p, id));
        id
    };
    let mut edge_ids = vec![0u64; arcs.len()];
    for (i, arc) in arcs.iter().enumerate() {
        let Some(arc) = arc else { continue };
        let (v0, v1) = (vertex(step, arc.at(0.0)), vertex(step, arc.at(1.0)));
        let curve = match arc.curve {
            Curve::Line { p, d } => {
                let (p, d) = (step.point(p), step.direction(d));
                let v = step.add(format!("VECTOR('',#{d},1.)"));
                step.add(format!("LINE('',#{p},#{v})"))
            }
            Curve::Conic { c, n, x, a, b } => {
                let ax = step.placement(c, n, x);
                if (a - b).abs() <= 1e-12 * a {
                    step.add(format!("CIRCLE('',#{ax},{})", Step::real(a)))
                } else {
                    step.add(format!("ELLIPSE('',#{ax},{},{})", Step::real(a), Step::real(b)))
                }
            }
        };
        edge_ids[i] = step.add(format!("EDGE_CURVE('',#{v0},#{v1},#{curve},.T.)"));
    }
    let mut face_ids = Vec::with_capacity(faces.len());
    for ((face, (_, loops, same)), surface) in faces.iter().zip(loops_of).zip(&surfaces) {
        let mut bounds = Vec::with_capacity(loops.len());
        for (li, l) in loops.iter().enumerate() {
            let mut oriented = Vec::with_capacity(l.len());
            for u in l {
                let id = edge_ids.get(u.edge).copied().filter(|id| *id != 0).ok_or_else(|| format!("face {}: an edge was not rebuilt", face.name))?;
                oriented.push(format!("#{}", step.add(format!("ORIENTED_EDGE('',*,*,#{id},{})", if u.forward { ".T." } else { ".F." }))));
            }
            let lp = step.add(format!("EDGE_LOOP('',({}))", oriented.join(",")));
            let kind = if li == 0 { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
            bounds.push(format!("#{}", step.add(format!("{kind}('',#{lp},.T.)"))));
        }
        face_ids.push(format!(
            "#{}",
            step.add(format!("ADVANCED_FACE('{}',({}),#{surface},{})", quote(&face.name), bounds.join(","), if *same { ".T." } else { ".F." }))
        ));
    }
    let shell = step.add(format!("CLOSED_SHELL('',({}))", face_ids.join(",")));
    step.add(format!("MANIFOLD_SOLID_BREP('{}',#{shell})", quote(name)));
    Ok(())
}

/// Text in a STEP string: `'` doubled, and only printable ASCII.
fn quote(s: &str) -> String {
    s.chars().filter(|c| c.is_ascii_graphic() || *c == ' ').collect::<String>().replace('\'', "''")
}

/// A body read through the commands.
pub struct BodyReplies {
    pub name: String,
    pub faces: Value,
    pub edges: Value,
    pub measure: Value,
}

/// The body's faces and the points `inspect.classify_points` must be asked about: one on each
/// curved face, whose outward normal says which way the face looks.
pub fn classify_points(faces: &Value) -> Vec<Value> {
    faces
        .get("faces")
        .and_then(Value::as_array)
        .map(|fs| {
            fs.iter().filter(|f| f.get("surface_type").and_then(Value::as_str) != Some("plane")).filter_map(|f| f.get("point").cloned()).collect()
        })
        .unwrap_or_default()
}

/// One body rebuilt as a STEP `MANIFOLD_SOLID_BREP`, appended to `step`, with the volume and
/// face count SolidCraft measures for it. `classified` is `inspect.classify_points`' reply for
/// [`classify_points`].
fn rebuild_body(step: &mut Step, b: &BodyReplies, classified: &Value) -> Result<(f64, usize), String> {
    let name = &b.name;
    let faces = faces_of(&b.faces, name)?;
    let edges = edges_of(&b.edges, name)?;
    let measured =
        b.measure.get("bodies").and_then(Value::as_array).and_then(|l| l.first()).ok_or_else(|| format!("{name}: inspect.measure gave nothing"))?;
    if measured.get("closed").and_then(Value::as_bool) != Some(true) {
        return Err(format!("{name}: the body is not a closed solid"));
    }
    let volume = measured.get("volume_mm3").and_then(number).ok_or_else(|| format!("{name}: inspect.measure gave no volume"))?;
    let size = measured
        .get("bbox")
        .and_then(|bb| Some(dist(bb.get("min").and_then(point)?, bb.get("max").and_then(point)?)))
        .filter(|s| *s > 0.0)
        .ok_or_else(|| format!("{name}: inspect.measure gave no size"))?;
    let tol = Tol { on: (size * 1e-6).max(1e-6), mid: 3.0 * (size * 2e-3).max(1e-3) };
    // Each edge's curve, and the faces that use it.
    let mut arcs: Vec<Option<Arc>> = Vec::with_capacity(edges.len());
    let mut uses: Vec<Vec<(usize, Arc)>> = vec![Vec::new(); faces.len()];
    let mut seams: Vec<Vec<usize>> = vec![Vec::new(); faces.len()];
    for (i, e) in edges.iter().enumerate() {
        let (fa, fb) = edge_faces(&e.name, &faces).ok_or_else(|| format!("{name}: edge {} names faces the body does not have", e.name))?;
        let (sa, sb) = (&faces[fa].surface, &faces[fb].surface);
        let arc = candidates(sa, sb, e)
            .iter()
            .find_map(|c| fits(c, sa, sb, e, tol))
            .ok_or_else(|| format!("{name}: edge {} is not a line, circle or ellipse the exporter can rebuild exactly from its faces", e.name))?;
        uses[fa].push((i, arc.clone()));
        if fa == fb {
            seams[fa].push(i);
        } else {
            uses[fb].push((i, arc.clone()));
        }
        arcs.push(Some(arc));
    }
    // Which way each curved face looks, from its outward normal at its point.
    let results = classified.get("results").and_then(Value::as_array).cloned().unwrap_or_default();
    let mut curved = results.iter();
    let mut loops_of = Vec::with_capacity(faces.len());
    for (fi, face) in faces.iter().enumerate() {
        let (frame, loops) = loops(face, &uses[fi], &seams[fi], tol).map_err(|e| format!("{name}: {e}"))?;
        let same = match face.surface {
            Surface::Plane { .. } => true,
            _ => {
                let r = curved.next().ok_or_else(|| format!("{name}: inspect.classify_points gave too few answers"))?;
                let outward = r
                    .get("normal")
                    .and_then(point)
                    .filter(|_| r.get("class").and_then(Value::as_str) == Some("on"))
                    .ok_or_else(|| format!("{name}: face {}: its point is not on the body", face.name))?;
                let own = face.surface.normal(face.point).ok_or_else(|| format!("{name}: face {} has no normal at its point", face.name))?;
                dot(outward, own) > 0.0
            }
        };
        loops_of.push((frame, loops, same));
    }
    write_body(step, name, &faces, &arcs, &loops_of, tol)?;
    Ok((volume, faces.len()))
}

/// What the exporter reads through `run` (which runs a read-only command with JSON arguments
/// and returns its reply): the visible bodies of the open design, rebuilt and checked, as one
/// STEP text holding them.
pub fn design_step(run: impl FnMut(&str, Value) -> Result<Value, String>) -> Result<String, String> {
    let (text, expected) = rebuilt_step(run)?;
    checked(&text, &expected)
}

/// The visible bodies rebuilt as STEP text, not yet read back, with each one's name, measured
/// volume and face count.
#[allow(clippy::type_complexity)]
pub(crate) fn rebuilt_step(mut run: impl FnMut(&str, Value) -> Result<Value, String>) -> Result<(String, Vec<(String, (f64, usize))>), String> {
    let inspect = run("document.inspect", json!({}))?;
    let bodies: Vec<String> = inspect
        .get("bodies")
        .and_then(Value::as_array)
        .map(|l| {
            l.iter()
                .filter(|b| b.get("visible").and_then(Value::as_bool) != Some(false))
                .filter_map(|b| b.get("name").and_then(Value::as_str).map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    if bodies.is_empty() {
        return Err("the design has no visible body to write".into());
    }
    let mut step = Step { text: String::new(), next: 1 };
    let mut expected = Vec::with_capacity(bodies.len());
    for name in &bodies {
        let faces = run("model.faces", json!({"body": name}))?;
        let edges = run("model.edges", json!({"body": name}))?;
        let measure = run("inspect.measure", json!({"bodies": [name]}))?;
        let points = classify_points(&faces);
        let classified =
            if points.is_empty() { json!({"results": []}) } else { run("inspect.classify_points", json!({"body": name, "points": points}))? };
        let replies = BodyReplies { name: name.clone(), faces, edges, measure };
        expected.push((name.clone(), rebuild_body(&mut step, &replies, &classified)?));
    }
    let text = format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
        step.text
    );
    Ok((text, expected))
}

/// STEP text read back as SolidCraft reads STEP: every body a solid of the volume and faces
/// measured; then written again by solidcore, cleanly.
#[allow(clippy::type_complexity)]
fn checked(text: &str, expected: &[(String, (f64, usize))]) -> Result<String, String> {
    // Read back as SolidCraft reads STEP: every body a solid of the volume and faces measured.
    let (solids, failures) = crate::acis::step_solids(text).map_err(|e| e.0)?;
    if let Some(f) = failures.first() {
        return Err(format!("a rebuilt body could not be read back: {f}"));
    }
    if solids.len() != expected.len() {
        return Err(format!("{} bodies were rebuilt, {} read back", expected.len(), solids.len()));
    }
    let mut named = Vec::with_capacity(solids.len());
    for (solid, (name, (volume, faces))) in solids.iter().zip(expected) {
        let got = solid.volume(1e-7).map_err(|e| format!("{name}: {e}"))?;
        if (got - volume).abs() > 1e-6 * volume.abs().max(1.0) {
            return Err(format!("{name}: the rebuilt solid's volume ({got:.6} mm³) is not the body's ({volume:.6} mm³)"));
        }
        let [count, _, _] = solid.counts().map_err(|e| format!("{name}: {e}"))?;
        if count != *faces {
            return Err(format!("{name}: the rebuilt solid has {count} faces, the body {faces}"));
        }
        named.push((name.as_str(), solid));
    }
    solidcore_step::write::product::solidcore_bodies(&named, &solidcore_step::write::product::Header::default()).map_err(|e| e.to_string())
}
