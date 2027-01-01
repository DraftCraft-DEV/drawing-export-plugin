//! Pcurves on their edge's parameter (3D-roadmap.md, Appendix B, A1, fix 1).
//!
//! ACIS needs a coedge's pcurve on its edge's own parameter: `S(pcurve(t)) = edge(t)` for every
//! `t` of the edge. STEP gives a pcurve on a parameter of its own (solidcore's runs along the
//! surface's u), so mapping it onto the edge's range by a straight scale puts its points at the
//! right place on the edge's curve but at another parameter: up to 0.01 rad round a loft's circle,
//! which ShapeManager refuses (error 75004). Here such a pcurve is fitted again: the edge is
//! sampled at its own parameter, each sample found on the pcurve (where the surface meets it),
//! and a cubic B-spline in the edge's parameter fitted through those (u, v) points, its knots
//! simple (C2, no discontinuities to list) and as many as it takes to hold the edge to within
//! [`fit_goal`], or as near as the surface comes to the edge (a loft's surface read from AutoCAD
//! can stand a few ten-thousandths off its circles: Appendix B, A1, finding 2). The deviation it
//! keeps is written as the pcurve's fit tolerance.

use solidcore_step::geom::{BSplineCurve, BSplineSurface, P3};

use super::write::{ACurve, Bs2};

/// Samples along the edge the new pcurve is fitted through and measured at.
const SAMPLES: usize = 256;
/// Points the old pcurve is sampled at to find each edge sample on it.
const PRESAMPLES: usize = 2048;
/// Fewest and most spans of the new pcurve (cubic, simple knots).
const MIN_SPANS: usize = 4;
const MAX_SPANS: usize = 64;
/// Most poles a B-spline read here may have (larger ones are left as they are).
const MAX_POLES: usize = 4096;

/// The full knot vector from distinct knots and their multiplicities; `None` past [`MAX_POLES`].
fn full_knots(knots: &[f64], mults: &[usize]) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    for (k, m) in knots.iter().zip(mults) {
        if out.len().checked_add(*m)? > MAX_POLES + 64 || !k.is_finite() {
            return None;
        }
        out.extend(std::iter::repeat_n(*k, *m));
    }
    Some(out)
}

/// The basis functions of `degree` on `knots` that are not zero at `t` (clamped to the range),
/// and the index of the pole the first belongs to (the NURBS Book's A2.2).
fn basis(knots: &[f64], degree: usize, t: f64) -> Option<(usize, Vec<f64>)> {
    let n = knots.len().checked_sub(degree + 1)?;
    if degree == 0 || n <= degree.saturating_sub(1) || n == 0 {
        return None;
    }
    let (lo, hi) = (*knots.get(degree)?, *knots.get(n)?);
    if !(lo < hi && t.is_finite()) {
        return None;
    }
    let t = t.clamp(lo, hi);
    let span = knots.get(..n)?.partition_point(|&k| k <= t).saturating_sub(1).clamp(degree, n - 1);
    let mut nb = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    *nb.first_mut()? = 1.0;
    for j in 1..=degree {
        *left.get_mut(j)? = t - knots.get(span + 1 - j)?;
        *right.get_mut(j)? = knots.get(span + j)? - t;
        let mut saved = 0.0;
        for r in 0..j {
            let den = right.get(r + 1)? + left.get(j - r)?;
            let temp = if den.abs() > 0.0 { nb.get(r)? / den } else { 0.0 };
            *nb.get_mut(r)? = saved + right.get(r + 1)? * temp;
            saved = left.get(j - r)? * temp;
        }
        *nb.get_mut(j)? = saved;
    }
    Some((span - degree, nb))
}

/// A point of a 2D B-spline (`weights` for a rational one).
fn point2(degree: usize, knots: &[f64], poles: &[[f64; 2]], weights: Option<&[f64]>, s: f64) -> Option<[f64; 2]> {
    let (first, nb) = basis(knots, degree, s)?;
    let (mut x, mut y, mut w) = (0.0, 0.0, 0.0);
    for (i, b) in nb.iter().enumerate() {
        let k = first + i;
        let p = poles.get(k)?;
        let wk = weights.map_or(Some(1.0), |w| w.get(k).copied())?;
        x += b * wk * p[0];
        y += b * wk * p[1];
        w += b * wk;
    }
    (w.abs() > 1e-300).then_some([x / w, y / w])
}

fn pcurve_point(c: &Bs2, s: f64) -> Option<[f64; 2]> {
    point2(c.degree, &c.knots, &c.poles, c.weights.as_deref(), s)
}

/// A B-spline surface ready to be evaluated: its full knot vectors.
struct Surf<'a> {
    s: &'a BSplineSurface,
    ku: Vec<f64>,
    kv: Vec<f64>,
}

impl<'a> Surf<'a> {
    fn new(s: &'a BSplineSurface) -> Option<Surf<'a>> {
        let ku = full_knots(&s.u_knots, &s.u_multiplicities)?;
        let kv = full_knots(&s.v_knots, &s.v_multiplicities)?;
        let rows = s.points.len();
        let cols = s.points.first().map_or(0, Vec::len);
        let fine = ku.len() == rows + s.u_degree + 1
            && kv.len() == cols + s.v_degree + 1
            && s.points.iter().all(|r| r.len() == cols)
            && s.weights.as_ref().is_none_or(|w| w.len() == rows && w.iter().all(|r| r.len() == cols));
        fine.then_some(Surf { s, ku, kv })
    }

    fn point(&self, [u, v]: [f64; 2]) -> Option<P3> {
        let (fu, nu) = basis(&self.ku, self.s.u_degree, u)?;
        let (fv, nv) = basis(&self.kv, self.s.v_degree, v)?;
        let mut acc = [0.0; 4];
        for (i, bu) in nu.iter().enumerate() {
            let row = self.s.points.get(fu + i)?;
            let wrow = self.s.weights.as_ref().map(|w| w.get(fu + i)).map(|r| r.map(Vec::as_slice));
            for (j, bv) in nv.iter().enumerate() {
                let p = row.get(fv + j)?;
                let w = match wrow {
                    Some(r) => *r?.get(fv + j)?,
                    None => 1.0,
                };
                let b = bu * bv * w;
                acc = [acc[0] + b * p[0], acc[1] + b * p[1], acc[2] + b * p[2], acc[3] + b];
            }
        }
        (acc[3].abs() > 1e-300).then(|| [acc[0] / acc[3], acc[1] / acc[3], acc[2] / acc[3]])
    }
}

/// A point of a 3D B-spline curve on its own parameter.
fn spline_point(b: &BSplineCurve, t: f64) -> Option<P3> {
    let knots = full_knots(&b.knots, &b.multiplicities)?;
    let (first, nb) = basis(&knots, b.degree, t)?;
    let mut acc = [0.0; 4];
    for (i, f) in nb.iter().enumerate() {
        let k = first + i;
        let p = b.points.get(k)?;
        let w = b.weights.as_ref().map_or(Some(1.0), |w| w.get(k).copied())?;
        let f = f * w;
        acc = [acc[0] + f * p[0], acc[1] + f * p[1], acc[2] + f * p[2], acc[3] + f];
    }
    (acc[3].abs() > 1e-300).then(|| [acc[0] / acc[3], acc[1] / acc[3], acc[2] / acc[3]])
}

/// A point of an ACIS edge curve at its ACIS parameter.
pub(super) fn curve_point(c: &ACurve, t: f64) -> Option<P3> {
    match c {
        ACurve::Straight { root, dir } => Some([root[0] + t * dir[0], root[1] + t * dir[1], root[2] + t * dir[2]]),
        ACurve::Ellipse { center, normal, major, ratio } => {
            let minor = [
                normal[1] * major[2] - normal[2] * major[1],
                normal[2] * major[0] - normal[0] * major[2],
                normal[0] * major[1] - normal[1] * major[0],
            ];
            let (c, s) = (t.cos(), t.sin() * ratio);
            Some([center[0] + c * major[0] + s * minor[0], center[1] + c * major[1] + s * minor[1], center[2] + c * major[2] + s * minor[2]])
        }
        ACurve::Spline(b) => spline_point(b, t),
    }
}

fn dist(a: P3, b: P3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// How close a refitted pcurve must hold its edge: a ten-millionth of the edge's size, at least
/// 1e-9 drawing units.
fn fit_goal(size: f64) -> f64 {
    (size * 1e-7).max(1e-9)
}

/// `pc`, a pcurve on `surface` running along an edge whose ACIS curve is `curve` and parameter
/// range `[t0, t1]`, on that parameter: the pcurve to write (its range `[t0, t1]`) and its fit
/// tolerance, the most it strays from the edge. `None` when the straight scale already holds the
/// edge (to [`fit_goal`]), for an edge on a spline curve (it runs on the pcurve's own parameter),
/// or when it can't be worked out: the caller then writes the pcurve as before.
pub(super) fn on_edge(pc: &Bs2, surface: &BSplineSurface, curve: &ACurve, [t0, t1]: [f64; 2]) -> Option<(Bs2, f64)> {
    if matches!(curve, ACurve::Spline(_)) || !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    let surf = Surf::new(surface)?;
    let [a, b] = pc.range()?;
    let at = |i: usize, n: usize| i as f64 / n as f64;
    let ts: Vec<f64> = (0..=SAMPLES).map(|i| t0 + (t1 - t0) * at(i, SAMPLES)).collect();
    let edge: Vec<P3> = ts.iter().map(|t| curve_point(curve, *t)).collect::<Option<_>>()?;
    let on = |uv: [f64; 2]| surf.point(uv);
    // The edge's size, and how far the straight scale strays.
    let size = edge.iter().map(|p| dist(*p, edge.first().copied().unwrap_or(*p))).fold(0.0, f64::max);
    let goal = fit_goal(size);
    let mut linear = 0.0f64;
    for (i, e) in edge.iter().enumerate() {
        let s = a + (b - a) * at(i, SAMPLES);
        linear = linear.max(dist(on(pcurve_point(pc, s)?)?, *e));
    }
    // Held already; or so far off that this is not the same curve (left to the reader to judge).
    if linear <= goal || linear > 0.05 * size.max(1e-12) {
        return None;
    }
    // The old pcurve's points on the surface, densely, to find each edge sample on.
    let pre: Vec<(f64, P3)> =
        (0..=PRESAMPLES).map(|j| a + (b - a) * at(j, PRESAMPLES)).map(|s| Some((s, on(pcurve_point(pc, s)?)?))).collect::<Option<_>>()?;
    let window = PRESAMPLES / 16;
    let mut uv: Vec<[f64; 2]> = Vec::with_capacity(edge.len());
    let mut prev = 0usize;
    let mut s_prev = a;
    // How near the surface comes to the edge along the pcurve: no pcurve on it can do better.
    let mut floor = 0.0f64;
    for (i, e) in edge.iter().enumerate() {
        let s = if i == 0 {
            a
        } else if i == SAMPLES {
            b
        } else {
            let guess = i * PRESAMPLES / SAMPLES;
            let (lo, hi) = (prev.max(guess.saturating_sub(window)), (guess + window).min(PRESAMPLES));
            let j = (lo..=hi).min_by(|x, y| {
                let d = |k: &usize| pre.get(*k).map_or(f64::INFINITY, |(_, q)| dist(*q, *e));
                d(x).total_cmp(&d(y))
            })?;
            prev = j;
            // Golden section between the samples either side.
            let (mut l, mut r) = (pre.get(j.saturating_sub(1))?.0.max(s_prev), pre.get((j + 1).min(PRESAMPLES))?.0);
            let g = (5f64.sqrt() - 1.0) / 2.0;
            let f = |s: f64| pcurve_point(pc, s).and_then(on).map_or(f64::INFINITY, |q| dist(q, *e));
            for _ in 0..48 {
                let (m1, m2) = (r - g * (r - l), l + g * (r - l));
                if f(m1) <= f(m2) {
                    r = m2;
                } else {
                    l = m1;
                }
            }
            (l + r) / 2.0
        };
        s_prev = s;
        let q = pcurve_point(pc, s)?;
        floor = floor.max(dist(on(q)?, *e));
        uv.push(q);
    }
    let goal = goal.max(floor * 1.05);
    // Cubic fits with more spans until one holds the edge.
    let spans0 = (pc.knots.len().saturating_sub(2 * pc.degree + 1)).clamp(MIN_SPANS, MAX_SPANS);
    let mut best: Option<(Bs2, f64)> = None;
    let mut spans = spans0;
    loop {
        if let Some(fit) = fit_cubic(&ts, &uv, spans) {
            let err = ts.iter().zip(&edge).try_fold(0.0f64, |m, (t, e)| Some(m.max(dist(on(pcurve_point(&fit, *t)?)?, *e))))?;
            if best.as_ref().is_none_or(|(_, b)| err < *b) {
                best = Some((fit, err));
            }
            if err <= goal {
                break;
            }
        }
        if spans >= MAX_SPANS {
            break;
        }
        spans = (spans * 2).min(MAX_SPANS);
    }
    best.filter(|(_, err)| *err < linear)
}

/// The cubic B-spline with `spans` equal spans over `ts` that passes through the first and last
/// of `uv` and nearest the others (least squares).
fn fit_cubic(ts: &[f64], uv: &[[f64; 2]], spans: usize) -> Option<Bs2> {
    let (t0, t1) = (*ts.first()?, *ts.last()?);
    let n = spans + 3;
    let mut knots = vec![t0; 4];
    knots.extend((1..spans).map(|k| t0 + (t1 - t0) * k as f64 / spans as f64));
    knots.extend([t1; 4]);
    let (first, last) = (*uv.first()?, *uv.last()?);
    // Normal equations for the inner poles 1..n-1.
    let m = n - 2;
    let mut ata = vec![vec![0.0; m]; m];
    let mut atb = vec![[0.0; 2]; m];
    for (t, q) in ts.iter().zip(uv) {
        let (f, nb) = basis(&knots, 3, *t)?;
        // The fixed end poles' share moves to the right-hand side.
        let mut rhs = *q;
        for (i, b) in nb.iter().enumerate() {
            let k = f + i;
            if k == 0 {
                rhs = [rhs[0] - b * first[0], rhs[1] - b * first[1]];
            } else if k == n - 1 {
                rhs = [rhs[0] - b * last[0], rhs[1] - b * last[1]];
            }
        }
        for (i, bi) in nb.iter().enumerate() {
            let Some(r) = (f + i).checked_sub(1).filter(|r| *r < m) else { continue };
            let row = atb.get_mut(r)?;
            *row = [row[0] + bi * rhs[0], row[1] + bi * rhs[1]];
            for (j, bj) in nb.iter().enumerate() {
                let Some(c) = (f + j).checked_sub(1).filter(|c| *c < m) else { continue };
                *ata.get_mut(r)?.get_mut(c)? += bi * bj;
            }
        }
    }
    let inner = solve(ata, atb)?;
    let mut poles = Vec::with_capacity(n);
    poles.push(first);
    poles.extend(inner);
    poles.push(last);
    Some(Bs2 { degree: 3, knots, poles, weights: None })
}

/// `a·x = b` by Gaussian elimination with partial pivoting; `None` when `a` is singular.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<[f64; 2]>) -> Option<Vec<[f64; 2]>> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|x, y| {
            let v = |r: &usize| a.get(*r).and_then(|row| row.get(col)).map_or(0.0, |v| v.abs());
            v(x).total_cmp(&v(y))
        })?;
        a.swap(col, pivot);
        b.swap(col, pivot);
        let p = *a.get(col)?.get(col)?;
        if p.is_nan() || p.abs() <= 1e-14 {
            return None;
        }
        let prow = a.get(col)?.clone();
        let pb = *b.get(col)?;
        for r in col + 1..n {
            let f = a.get(r)?.get(col)? / p;
            if f == 0.0 {
                continue;
            }
            let row = a.get_mut(r)?;
            for (x, y) in row.iter_mut().zip(&prow).skip(col) {
                *x -= f * y;
            }
            let br = b.get_mut(r)?;
            *br = [br[0] - f * pb[0], br[1] - f * pb[1]];
        }
    }
    let mut x = vec![[0.0; 2]; n];
    for r in (0..n).rev() {
        let row = a.get(r)?;
        let mut acc = *b.get(r)?;
        for c in r + 1..n {
            let v = row.get(c)?;
            let xc = x.get(c)?;
            acc = [acc[0] - v * xc[0], acc[1] - v * xc[1]];
        }
        let d = row.get(r)?;
        *x.get_mut(r)? = [acc[0] / d, acc[1] / d];
    }
    x.iter().flatten().all(|v| v.is_finite()).then_some(x)
}

#[cfg(test)]
mod tests {
    use solidcore_step::geom::{KnotSpec, Logical, SurfaceForm};

    use super::*;

    /// A quarter cylinder whose u runs round its circle as a rational quadratic does: not at an
    /// even angle, as a loft's u doesn't.
    fn quarter_cylinder() -> BSplineSurface {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let ring = [[1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        BSplineSurface {
            u_degree: 2,
            v_degree: 1,
            points: ring.iter().map(|p| vec![[p[0], p[1], 0.0], [p[0], p[1], 10.0]]).collect(),
            weights: Some(vec![vec![1.0, 1.0], vec![w, w], vec![1.0, 1.0]]),
            u_knots: vec![0.0, 1.0],
            u_multiplicities: vec![3, 3],
            v_knots: vec![0.0, 1.0],
            v_multiplicities: vec![2, 2],
            form: SurfaceForm::Unspecified,
            u_closed: Logical::False,
            v_closed: Logical::False,
            self_intersect: Logical::False,
            knot_spec: KnotSpec::Unspecified,
        }
    }

    #[test]
    fn a_pcurve_is_put_on_its_circle_edges_angle() {
        let s = quarter_cylinder();
        let surf = Surf::new(&s).expect("surface");
        // The bottom edge: a circle on its angle, 0 to a quarter turn. STEP's pcurve runs along u.
        let circle = ACurve::Ellipse { center: [0.0; 3], normal: [0.0, 0.0, 1.0], major: [1.0, 0.0, 0.0], ratio: 1.0 };
        let pc = Bs2 { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], poles: vec![[0.0, 0.0], [1.0, 0.0]], weights: None };
        let range = [0.0, std::f64::consts::FRAC_PI_2];
        // Scaled straight onto the angle, the pcurve misses the edge's points by thousandths.
        let off = |c: &Bs2, map: &dyn Fn(f64) -> f64| {
            (0..=200)
                .map(|i| range[1] * i as f64 / 200.0)
                .map(|t| dist(surf.point(pcurve_point(c, map(t)).expect("uv")).expect("point"), curve_point(&circle, t).expect("edge")))
                .fold(0.0, f64::max)
        };
        let straight = off(&pc, &|t| t / range[1]);
        assert!(straight > 1e-3, "{straight}");
        let (fitted, tol) = on_edge(&pc, &s, &circle, range).expect("refitted");
        assert_eq!(fitted.range(), Some(range));
        let now = off(&fitted, &|t| t);
        assert!(now <= 1e-6 && tol <= 1e-6 && tol > 0.0, "{now} {tol}");
        // Its knots are simple: no C0 or C1 discontinuities for ShapeManager to refuse.
        let inner = &fitted.knots[4..fitted.knots.len() - 4];
        assert!(inner.windows(2).all(|w| w[0] < w[1]), "{:?}", fitted.knots);
        // An edge on its pcurve's parameter already, a line along v, is left as it is.
        let line = ACurve::Straight { root: [1.0, 0.0, 0.0], dir: [0.0, 0.0, 1.0] };
        let up = Bs2 { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], poles: vec![[0.0, 0.0], [0.0, 1.0]], weights: None };
        assert!(on_edge(&up, &s, &line, [0.0, 10.0]).is_none());
    }

    #[test]
    fn hostile_splines_are_refused_not_panicked_on() {
        let mut s = quarter_cylinder();
        s.u_multiplicities = vec![usize::MAX, 3];
        assert!(Surf::new(&s).is_none());
        assert!(basis(&[0.0, 0.0, 1.0], 3, 0.5).is_none());
        assert!(basis(&[0.0, 0.0, 1.0, 1.0], 1, f64::NAN).is_none());
        let pc = Bs2 { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], poles: vec![[0.0, 0.0], [1.0, 0.0]], weights: None };
        let circle = ACurve::Ellipse { center: [0.0; 3], normal: [0.0, 0.0, 1.0], major: [1.0, 0.0, 0.0], ratio: 1.0 };
        assert!(on_edge(&pc, &quarter_cylinder(), &circle, [f64::NAN, 1.0]).is_none());
        assert!(on_edge(&pc, &quarter_cylinder(), &circle, [1.0, 1.0]).is_none());
    }
}
