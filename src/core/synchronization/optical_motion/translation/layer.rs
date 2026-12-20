// SPDX-License-Identifier: GPL-3.0-or-later
// Ported from the NiYien Gyroflow fork (github.com/NiYien/gyroflow, synchronization/optical_analysis/image_space.rs)

//! What the picture of one layer of depth did between two frames: its motion and its uniform expansion, fitted to the
//! points' own movement with the depths the solver found for them

use nalgebra::{ Matrix3, Vector2, Vector3 };
use super::{ plane, similarity };
use super::solver::{ PairPoint, PairTranslation };
use super::super::{ MIN_BAND_POINTS, odometry::ROBUST_PX };

/// Every part of the picture counts the same, however many points are in it
const CELLS: (usize, usize) = (16, 9);
const MIN_POINTS: usize = 12;

#[derive(Clone, Debug, Default)]
pub struct LayerMotion {
    /// Of a layer with inverse depth one, in the solver's fixed unit of depth
    pub motion: Vector2<f64>,
    pub scale_rate: f64,
    /// Inverse depth of the far part of the picture, and the typical one, in the same unit
    pub far_beta: f64,
    pub median_inv_depth: f64,
    /// Numerator and denominator of the inverse depth of the layer most of the picture follows, to be pooled over
    /// neighbouring pairs: the median movement of the content, projected on the unit layer's, and that one's square
    pub dominant: [f64; 2],
    pub weight: f64,
}

struct Point {
    at: Vector2<f64>,
    moved: Vector2<f64>,
    inv_depth: f64,
    /// One over the number of points in its part of the picture
    weight: f64,
}

/// Weighted quantile
fn quantile(mut values: Vec<(f64, f64)>, fraction: f64) -> f64 {
    values.sort_by(|a, b| a.0.total_cmp(&b.0));
    let target = values.iter().map(|v| v.1).sum::<f64>() * fraction;
    let mut sum = 0.0;
    for &(value, weight) in &values {
        sum += weight;
        if sum >= target { return value; }
    }
    values.last().map_or(0.0, |v| v.0)
}

/// `projection` takes the source camera's rays (x right, y down, z forward) to the output picture of `size`, its crop
/// included: only what's in it counts
pub fn fit(points: &[PairPoint], pair: &PairTranslation, projection: &Matrix3<f64>, size: (usize, usize)) -> LayerMotion {
    if pair.new_segment || !(pair.confidence > 0.0) || !(pair.depth_scale > 0.0) { return Default::default(); }
    let mut cells = [0usize; CELLS.0 * CELLS.1];
    let placed: Vec<(Point, usize)> = points.iter().filter_map(|point| {
        if !pair.carried_depth.contains(&point.id) { return None; }
        let inv_depth = *pair.inv_depth.get(&point.id).filter(|d| d.is_finite() && **d > 0.0)?;
        let at = plane(point.p)?;
        let moved = plane(point.p + point.r)? - at;
        let out = projection * Vector3::new(point.p.x, -point.p.y, -point.p.z);
        if !(out.z > 1e-9) { return None; }
        let (u, v) = (out.x / out.z / size.0 as f64, out.y / out.z / size.1 as f64);
        if !(0.0..1.0).contains(&u) || !(0.0..1.0).contains(&v) { return None; }
        let cell = (u * CELLS.0 as f64) as usize + CELLS.0 * (v * CELLS.1 as f64) as usize;
        cells[cell] += 1;
        Some((Point { at, moved, inv_depth, weight: 0.0 }, cell))
    }).collect();
    if placed.len() < MIN_POINTS { return Default::default(); }
    let points: Vec<Point> = placed.into_iter().map(|(p, cell)| Point { weight: 1.0 / cells[cell] as f64, ..p }).collect();
    let median = quantile(points.iter().map(|p| (p.inv_depth, p.weight)).collect(), 0.5);
    if !(median > 0.0) { return Default::default(); }
    let Some(mut solution) = solve(&points, median) else { return Default::default() };

    // In relative depths the fit is well conditioned; its result goes back to the solver's fixed unit
    solution *= pair.depth_scale / median;
    let motion = solution.xy();
    let content = Vector2::new(
        quantile(points.iter().map(|p| (p.moved.x, p.weight)).collect(), 0.5),
        quantile(points.iter().map(|p| (p.moved.y, p.weight)).collect(), 0.5)
    );
    LayerMotion {
        motion,
        scale_rate: solution.z,
        far_beta: quantile(points.iter().map(|p| (p.inv_depth, p.weight)).collect(), 0.2) / pair.depth_scale,
        median_inv_depth: median / pair.depth_scale,
        dominant: [content.dot(&motion), motion.norm_squared()],
        weight: pair.confidence.clamp(0.0, 1.0),
    }
}

/// `moved = (motion + at·expansion)·depth`, reweighted against the points that disagree
fn solve(points: &[Point], median: f64) -> Option<Vector3<f64>> {
    let mut robust = vec![[1.0; 2]; points.len()];
    let mut solution = Vector3::zeros();
    for _ in 0..6 {
        let (mut h, mut g) = (Matrix3::zeros(), Vector3::zeros());
        for (p, robust) in points.iter().zip(&robust) {
            let beta = p.inv_depth / median;
            for axis in 0..2 {
                let mut row = Vector3::zeros();
                row[axis] = beta;
                row.z = beta * p.at[axis];
                let weight = robust[axis] * p.weight;
                h += row * row.transpose() * weight;
                g += row * (p.moved[axis] * weight);
            }
        }
        solution = h.cholesky()?.solve(&g);
        if !solution.iter().all(|v| v.is_finite()) { return None; }
        let residuals: Vec<Vector2<f64>> = points.iter().map(|p| p.moved - (solution.xy() + p.at * solution.z) * (p.inv_depth / median)).collect();
        let all = |f: &dyn Fn(f64) -> f64| residuals.iter().zip(points).flat_map(|(r, p)| [(f(r.x), p.weight), (f(r.y), p.weight)]).collect::<Vec<_>>();
        let centre = quantile(all(&|r| r), 0.5);
        let scale = (2.5 * 1.4826 * quantile(all(&|r| (r - centre).abs()), 0.5)).max(1e-9);
        for (w, r) in robust.iter_mut().zip(&residuals) {
            for axis in 0..2 { w[axis] = 1.0 / (1.0 + (r[axis] / scale).powi(2)); }
        }
    }
    Some(solution)
}

/// The expansion of the picture as most of the points have it, without the solver's depths, which something in the
/// foreground moving on its own can have misled. `None` when less than half of them agree on one
pub fn observed_scale(points: &[PairPoint], focal_px: f64) -> Option<f32> {
    let (from, to): (Vec<_>, Vec<_>) = points.iter().filter_map(|p| Some((plane(p.p)?, plane(p.p + p.r)?))).unzip();
    let s = similarity::fit(&from, &to, ROBUST_PX / focal_px)?;
    let rate = s.scale().ln();
    (s.inliers >= MIN_BAND_POINTS && s.inliers * 2 >= from.len() && rate.is_finite()).then_some(rate as f32)
}
