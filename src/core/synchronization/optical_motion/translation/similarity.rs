// SPDX-License-Identifier: GPL-3.0-or-later

//! The shift, turn and uniform scale that most of a set of points moved by (RANSAC, then least squares on its inliers).
//! Deterministic: the same points give the same answer

use nalgebra::{ Matrix4, Vector2, Vector4 };

const MAX_ITERATIONS: usize = 2000;
const CONFIDENCE: f64 = 0.99;

/// `(a·x - b·y + tx, b·x + a·y + ty)`
#[derive(Clone, Copy, Debug)]
pub struct Similarity {
    a: f64,
    b: f64,
    t: Vector2<f64>,
    /// Points it maps to within the threshold
    pub inliers: usize,
}
impl Similarity {
    pub fn apply(&self, p: Vector2<f64>) -> Vector2<f64> {
        Vector2::new(self.a * p.x - self.b * p.y, self.b * p.x + self.a * p.y) + self.t
    }
    pub fn scale(&self) -> f64 { self.a.hypot(self.b) }

    fn of_two(p: [Vector2<f64>; 2], q: [Vector2<f64>; 2]) -> Option<Self> {
        let (d, e) = (p[1] - p[0], q[1] - q[0]);
        let n = d.norm_squared();
        if !(n > 1e-18) { return None; }
        let (a, b) = ((d.x * e.x + d.y * e.y) / n, (d.x * e.y - d.y * e.x) / n);
        let mut s = Self { a, b, t: Vector2::zeros(), inliers: 0 };
        s.t = q[0] - s.apply(p[0]);
        Some(s)
    }
    fn least_squares(points: impl Iterator<Item = (Vector2<f64>, Vector2<f64>)>) -> Option<Self> {
        let (mut h, mut g) = (Matrix4::zeros(), Vector4::zeros());
        for (p, q) in points {
            for (row, v) in [(Vector4::new(p.x, -p.y, 1.0, 0.0), q.x), (Vector4::new(p.y, p.x, 0.0, 1.0), q.y)] {
                h += row * row.transpose();
                g += row * v;
            }
        }
        let x = h.cholesky()?.solve(&g);
        x.iter().all(|v| v.is_finite()).then(|| Self { a: x[0], b: x[1], t: Vector2::new(x[2], x[3]), inliers: 0 })
    }
}

/// What took `from` to `to` for most of the points, to within `threshold`
pub fn fit(from: &[Vector2<f64>], to: &[Vector2<f64>], threshold: f64) -> Option<Similarity> {
    let n = from.len().min(to.len());
    if n < 2 { return None; }
    let within = |s: &Similarity, i: usize| (s.apply(from[i]) - to[i]).norm_squared() <= threshold * threshold;
    let count = |s: &Similarity| (0..n).filter(|i| within(s, *i)).count();

    let mut state = 0x9E37_79B9_7F4A_7C15u64;
    let mut random = || { state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); ((state >> 33) as usize) % n };
    let mut best: Option<Similarity> = None;
    let (mut iteration, mut iterations) = (0, MAX_ITERATIONS);
    while iteration < iterations {
        iteration += 1;
        let (i, j) = (random(), random());
        if i == j { continue; }
        let Some(mut s) = Similarity::of_two([from[i], from[j]], [to[i], to[j]]) else { continue };
        s.inliers = count(&s);
        if s.inliers > best.map_or(1, |b| b.inliers) {
            best = Some(s);
            // As many tries as make it likely that one of them had no outlier in it
            let miss = 1.0 - (s.inliers as f64 / n as f64).powi(2);
            iterations = if miss <= 1e-9 { iteration } else { ((1.0 - CONFIDENCE).ln() / miss.ln()).ceil().min(MAX_ITERATIONS as f64) as usize };
        }
    }
    let mut best = best?;
    for _ in 0..3 {
        let Some(mut s) = Similarity::least_squares((0..n).filter(|i| within(&best, *i)).map(|i| (from[i], to[i]))) else { break };
        s.inliers = count(&s);
        if s.inliers < best.inliers { break; }
        best = s;
    }
    Some(best)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_what_most_of_the_points_did() {
        let from: Vec<Vector2<f64>> = (0..200).map(|i| Vector2::new((i % 20) as f64 * 0.05 - 0.5, (i / 20) as f64 * 0.05 - 0.25)).collect();
        let truth = Similarity { a: 1.01 * 0.003f64.cos(), b: 1.01 * 0.003f64.sin(), t: Vector2::new(0.004, -0.002), inliers: 0 };
        let to: Vec<Vector2<f64>> = from.iter().enumerate().map(|(i, p)| if i % 5 < 2 { p + Vector2::new(0.05, 0.03) } else { truth.apply(*p) }).collect();
        let got = fit(&from, &to, 0.002).unwrap();
        assert_eq!(got.inliers, 120);
        assert!((got.scale() - 1.01).abs() < 1e-9);
        for p in &from { assert!((got.apply(*p) - truth.apply(*p)).norm() < 1e-9); }
        assert!(fit(&from[..1], &to[..1], 0.002).is_none());
        assert!(fit(&vec![Vector2::zeros(); 30], &vec![Vector2::zeros(); 30], 0.002).is_none());
    }
}
