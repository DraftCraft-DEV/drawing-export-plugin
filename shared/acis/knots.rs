//! A spline face's interior knots of more than single multiplicity taken out where the surface
//! is smooth across them anyway (The NURBS Book, A5.8, knot removal). AutoCAD's lofts and sweeps
//! come back from its DWG caches as cubic patches whose inner knots are triple: C0 in their
//! parameter though the surface turns smoothly there. ShapeManager may refuse a face that is C0
//! inside, so before such a surface is written as ACIS, each knot loses every repeat that leaves
//! the surface where it was (within [`REL_TOL`] of its size); a real crease keeps its knots.

use solidcore_step::geom::BSplineSurface;

/// How far, as a fraction of the surface's size, removing a knot may move it.
const REL_TOL: f64 = 1e-9;

/// The most knot repeats one surface is tried for (each try walks its rows).
const MAX_TRIES: usize = 4096;

/// One direction of a surface as the removal works on it: the full knot vector, the degree,
/// and every curve running that way (its control points).
struct Dir {
    knots: Vec<f64>,
    degree: usize,
    curves: Vec<Vec<[f64; 3]>>,
}

fn full(knots: &[f64], mults: &[usize]) -> Option<Vec<f64>> {
    let total = mults.iter().try_fold(0usize, |a, m| a.checked_add(*m))?;
    if knots.len() != mults.len() || total > 1 << 20 {
        return None;
    }
    let mut out = Vec::with_capacity(total);
    for (k, m) in knots.iter().zip(mults) {
        out.extend(std::iter::repeat_n(*k, *m));
    }
    Some(out)
}

fn distinct(full: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let (mut k, mut m): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
    for u in full {
        match (k.last(), m.last_mut()) {
            (Some(l), Some(c)) if l == u => *c += 1,
            _ => {
                k.push(*u);
                m.push(1);
            }
        }
    }
    (k, m)
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn lerp(a: [f64; 3], b: [f64; 3], wa: f64, wb: f64) -> [f64; 3] {
    [a[0] * wa + b[0] * wb, a[1] * wa + b[1] * wb, a[2] * wa + b[2] * wb]
}

impl Dir {
    /// Take knot `knots[r]` (the last of its `s` copies) out once from every curve, when each
    /// curve stays within `tol`; `false`, changing nothing, otherwise.
    fn remove_once(&mut self, r: usize, s: usize, tol: f64) -> bool {
        let p = self.degree;
        let u = match self.knots.get(r) {
            Some(u) => *u,
            None => return false,
        };
        let (Some(first), Some(last)) = (r.checked_sub(p), r.checked_sub(s)) else { return false };
        let Some(off) = first.checked_sub(1) else { return false };
        if last < first || s == 0 || s > p {
            return false;
        }
        let ord = p + 1;
        let k = |i: usize| self.knots.get(i).copied();
        let mut news: Vec<Vec<[f64; 3]>> = Vec::with_capacity(self.curves.len());
        for c in &self.curves {
            let (Some(a), Some(b)) = (c.get(off).copied(), c.get(last + 1).copied()) else { return false };
            let mut temp = vec![[0.0; 3]; last + 2 - off];
            if let Some(t) = temp.first_mut() {
                *t = a;
            }
            if let Some(t) = temp.last_mut() {
                *t = b;
            }
            let (mut i, mut j, mut ii, mut jj) = (first, last, 1usize, last - off);
            while j > i {
                let (Some(ui), Some(uio), Some(uj), Some(ujo)) = (k(i), k(i + ord), k(j), k(j + ord)) else { return false };
                let (alfi, alfj) = ((u - ui) / (uio - ui), (u - uj) / (ujo - uj));
                let (Some(pi), Some(pj), Some(prev), Some(next)) = (c.get(i), c.get(j), temp.get(ii - 1).copied(), temp.get(jj + 1).copied()) else {
                    return false;
                };
                if !(alfi.is_finite() && alfj.is_finite() && alfi.abs() > 1e-12 && (1.0 - alfj).abs() > 1e-12) {
                    return false;
                }
                let ti = lerp(*pi, prev, 1.0 / alfi, -(1.0 - alfi) / alfi);
                let tj = lerp(*pj, next, 1.0 / (1.0 - alfj), -alfj / (1.0 - alfj));
                if let Some(t) = temp.get_mut(ii) {
                    *t = ti;
                }
                if let Some(t) = temp.get_mut(jj) {
                    *t = tj;
                }
                i += 1;
                ii += 1;
                j -= 1;
                jj -= 1;
            }
            let ok = if j < i {
                matches!((temp.get(ii - 1), temp.get(jj + 1)), (Some(x), Some(y)) if dist(*x, *y) <= tol)
            } else {
                let (Some(ui), Some(uio)) = (k(i), k(i + ord)) else { return false };
                let alfi = (u - ui) / (uio - ui);
                match (c.get(i), temp.get(ii + 1), temp.get(ii - 1)) {
                    (Some(pi), Some(x), Some(y)) if alfi.is_finite() => dist(*pi, lerp(*x, *y, alfi, 1.0 - alfi)) <= tol,
                    _ => false,
                }
            };
            if !ok {
                return false;
            }
            // The curve without the knot: the points before `first`, the new ones, those after
            // `last` (one point fewer: the pair the loop met at becomes one).
            let mut n: Vec<[f64; 3]> = c.iter().take(first).copied().collect();
            let fout = (2 * r - s - p) / 2;
            for idx in first..=last {
                if idx == fout {
                    continue;
                }
                let Some(v) = temp.get(idx - off) else { return false };
                n.push(*v);
            }
            n.extend(c.iter().skip(last + 1).copied());
            news.push(n);
        }
        self.curves = news;
        self.knots.remove(r);
        true
    }

    /// Every interior knot down to as few copies as leave the curves within `tol`.
    fn simplify(&mut self, tol: f64, tries: &mut usize) {
        let p = self.degree;
        // From the last interior knot down; only the last copy of a knot is taken out, and
        // after it the copy before it is the last.
        let mut r = self.knots.len().saturating_sub(p + 2);
        while r > p && r + p + 1 < self.knots.len() {
            let u = self.knots.get(r).copied().unwrap_or(f64::NAN);
            let s = self.knots.iter().filter(|k| **k == u).count();
            let last_copy = self.knots.get(r + 1) != Some(&u);
            if last_copy && s > 1 && *tries > 0 {
                *tries -= 1;
                if self.remove_once(r, s, tol) {
                    r -= 1;
                    continue;
                }
            }
            r -= 1;
        }
    }
}

/// `b` with its interior knots smoothed out where it is smooth (see the module); `None` when
/// nothing changes or it isn't a surface this works on (rational, or values out of shape).
pub(super) fn smoothed(b: &BSplineSurface) -> Option<BSplineSurface> {
    if b.weights.is_some() {
        return None;
    }
    let mut uk = full(&b.u_knots, &b.u_multiplicities)?;
    let mut vk = full(&b.v_knots, &b.v_multiplicities)?;
    let nu = b.points.len();
    let nv = b.points.first().map_or(0, Vec::len);
    if nu == 0 || nv == 0 || uk.len() != nu + b.u_degree + 1 || vk.len() != nv + b.v_degree + 1 || b.points.iter().any(|r| r.len() != nv) {
        return None;
    }
    let repeated = |k: &[usize]| k.iter().skip(1).take(k.len().saturating_sub(2)).any(|m| *m > 1);
    if !repeated(&b.u_multiplicities) && !repeated(&b.v_multiplicities) {
        return None;
    }
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in b.points.iter().flatten() {
        for ((l, h), x) in lo.iter_mut().zip(hi.iter_mut()).zip(p) {
            *l = l.min(*x);
            *h = h.max(*x);
        }
    }
    let size = dist(lo, hi);
    if !size.is_finite() {
        return None;
    }
    let tol = REL_TOL * size.max(1e-9);
    let mut tries = MAX_TRIES;
    // Along u: one curve per v column.
    let columns: Vec<Vec<[f64; 3]>> = (0..nv).map(|j| b.points.iter().filter_map(|r| r.get(j).copied()).collect()).collect();
    let mut du = Dir { knots: std::mem::take(&mut uk), degree: b.u_degree, curves: columns };
    du.simplify(tol, &mut tries);
    // Back to rows along v (points[i][j]), then along v.
    let nu2 = du.curves.first().map_or(0, Vec::len);
    let rows: Vec<Vec<[f64; 3]>> = (0..nu2).map(|i| du.curves.iter().filter_map(|c| c.get(i).copied()).collect()).collect();
    let mut dv = Dir { knots: std::mem::take(&mut vk), degree: b.v_degree, curves: rows };
    dv.simplify(tol, &mut tries);
    let (u_knots, u_multiplicities) = distinct(&du.knots);
    let (v_knots, v_multiplicities) = distinct(&dv.knots);
    if u_multiplicities == b.u_multiplicities && v_multiplicities == b.v_multiplicities {
        return None;
    }
    Some(BSplineSurface { points: dv.curves, u_knots, u_multiplicities, v_knots, v_multiplicities, ..b.clone() })
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcore_step::geom::{KnotSpec, Logical, SurfaceForm};

    /// Point of a B-spline curve (de Boor).
    fn curve_at(knots: &[f64], p: usize, ctrl: &[[f64; 3]], u: f64) -> [f64; 3] {
        let n = ctrl.len();
        let mut k = p;
        while k + 1 < n && knots[k + 1] <= u {
            k += 1;
        }
        let mut d: Vec<[f64; 3]> = (0..=p).map(|j| ctrl[j + k - p]).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = j + k - p;
                let a = (u - knots[i]) / (knots[i + p + 1 - r] - knots[i]);
                d[j] = lerp(d[j - 1], d[j], 1.0 - a, a);
            }
        }
        d[p]
    }

    /// Point of the surface: along v in each row, then along u.
    fn at(b: &BSplineSurface, u: f64, v: f64) -> [f64; 3] {
        let uk = full(&b.u_knots, &b.u_multiplicities).unwrap();
        let vk = full(&b.v_knots, &b.v_multiplicities).unwrap();
        let col: Vec<[f64; 3]> = b.points.iter().map(|row| curve_at(&vk, b.v_degree, row, v)).collect();
        curve_at(&uk, b.u_degree, &col, u)
    }

    /// Knot `u` put into a curve once (Boehm).
    fn insert(knots: &mut Vec<f64>, p: usize, ctrl: &mut Vec<[f64; 3]>, u: f64) {
        let k = knots.iter().rposition(|x| *x <= u).unwrap();
        let mut out = Vec::new();
        for i in 0..=ctrl.len() {
            if i + p <= k {
                out.push(ctrl[i]);
            } else if i > k {
                out.push(ctrl[i - 1]);
            } else {
                let a = (u - knots[i]) / (knots[i + p] - knots[i]);
                out.push(lerp(ctrl[i - 1], ctrl[i], 1.0 - a, a));
            }
        }
        knots.insert(k + 1, u);
        *ctrl = out;
    }

    fn surface(points: Vec<Vec<[f64; 3]>>, uk: &[f64], um: &[usize], vk: &[f64], vm: &[usize]) -> BSplineSurface {
        BSplineSurface {
            u_degree: 3,
            v_degree: 3,
            points,
            weights: None,
            u_knots: uk.to_vec(),
            u_multiplicities: um.to_vec(),
            v_knots: vk.to_vec(),
            v_multiplicities: vm.to_vec(),
            form: SurfaceForm::Unspecified,
            u_closed: Logical::False,
            v_closed: Logical::False,
            self_intersect: Logical::False,
            knot_spec: KnotSpec::Unspecified,
        }
    }

    /// A smooth bicubic patch (C2 everywhere), 5 × 4 poles.
    fn smooth() -> BSplineSurface {
        let points = (0..5).map(|i| (0..4).map(|j| [i as f64 * 3.0, j as f64 * 2.0, ((i * 7 + j * 3) % 5) as f64 * 0.8]).collect()).collect();
        surface(points, &[0.0, 0.4, 1.0], &[4, 1, 4], &[0.0, 1.0], &[4, 4])
    }

    #[test]
    fn knots_put_into_a_smooth_surface_come_out_again() {
        let b = smooth();
        // Knot 0.4 up to three copies and a new knot 0.7 twice, along u (column by column).
        let mut uk = full(&b.u_knots, &b.u_multiplicities).unwrap();
        let mut columns: Vec<Vec<[f64; 3]>> = (0..4).map(|j| b.points.iter().map(|r| r[j]).collect()).collect();
        for u in [0.4, 0.4, 0.7, 0.7] {
            let mut k = uk.clone();
            for c in columns.iter_mut() {
                k = uk.clone();
                insert(&mut k, 3, c, u);
            }
            uk = k;
        }
        let rows: Vec<Vec<[f64; 3]>> = (0..columns[0].len()).map(|i| columns.iter().map(|c| c[i]).collect()).collect();
        let (k, m) = distinct(&uk);
        let c0 = surface(rows, &k, &m, &b.v_knots, &b.v_multiplicities);
        assert_eq!(c0.u_multiplicities, vec![4, 3, 2, 4]);
        for (u, v) in [(0.1, 0.2), (0.4, 0.5), (0.55, 0.9), (0.7, 0.3), (0.95, 0.99)] {
            assert!(dist(at(&c0, u, v), at(&b, u, v)) < 1e-12);
        }
        // Every repeat comes out; one copy of each knot stays (0.7 was never in the surface, but
        // a simple knot is no crease).
        let s = smoothed(&c0).expect("knots taken out");
        assert_eq!((s.u_knots.clone(), s.u_multiplicities.clone()), (vec![0.0, 0.4, 0.7, 1.0], vec![4, 1, 1, 4]));
        assert_eq!(s.points.len(), 6);
        for (u, v) in [(0.0, 0.0), (0.1, 0.2), (0.4, 0.5), (0.55, 0.9), (0.7, 0.3), (0.95, 0.99), (1.0, 1.0)] {
            assert!(dist(at(&s, u, v), at(&b, u, v)) < 1e-9, "at {u}, {v}");
        }
        // A surface without repeated knots is left as it is.
        assert!(smoothed(&b).is_none());
    }

    #[test]
    fn a_crease_keeps_its_knots() {
        // Two flat bicubic pieces meeting at a fold along u = 0.5: knot 0.5 three times.
        let points = (0..7usize).map(|i| (0..4).map(|j| [i as f64, j as f64, i.saturating_sub(3) as f64]).collect()).collect();
        let b = surface(points, &[0.0, 0.5, 1.0], &[4, 3, 4], &[0.0, 1.0], &[4, 4]);
        assert!(smoothed(&b).is_none(), "a fold is no place to take knots out");
        // Rational surfaces and shapes out of order are left alone.
        let mut w = b.clone();
        w.weights = Some(vec![vec![1.0; 4]; 7]);
        assert!(smoothed(&w).is_none());
        let mut bad = b.clone();
        bad.u_multiplicities = vec![4, 3, 9];
        assert!(smoothed(&bad).is_none());
        let mut nan = smooth();
        nan.u_multiplicities = vec![4, 2, 4];
        nan.points.push(vec![[f64::NAN; 3]; 4]);
        assert!(smoothed(&nan).is_none());
    }
}
