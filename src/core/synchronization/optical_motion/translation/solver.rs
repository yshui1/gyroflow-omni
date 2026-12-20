// SPDX-License-Identifier: GPL-3.0-or-later
// Ported from the NiYien Gyroflow fork (github.com/NiYien/gyroflow, synchronization/optical_analysis/translation.rs)

//! The camera's movement between two frames and the depth of every tracked point, with the motion data's rotation taken
//! out of the points. `odometry::VisualOdometry` with the rotation known but for small errors, held by priors, and the
//! velocity free: here it's the shake of the position that's measured, there it's what's in the way

use std::collections::{ HashMap, HashSet };
use nalgebra::{ Matrix3, Matrix3x6, Matrix6, Rotation3, Vector3, Vector6 };
use super::super::{ MIN_BAND_POINTS, odometry::{ DEPTH_NOISE_REL, ITERATIONS, NOISE_PX, ROBUST_PX, VisualOdometry } };

/// How far the rotation may be off the motion data's, in tracked pixels: turning the picture, and around the lens axis
const YAW_PITCH_PRIOR_PX: f64 = 0.05;
const ROLL_PRIOR_PX: f64 = 0.5;
/// The depths carried have to predict a pair at least this much better than a rotation alone explains it
const PRED_MAX: f64 = 0.8;

/// One tracked point of one frame pair, in the second frame's orientation: where the motion data's rotation put it, and
/// how far off that it was
pub struct PairPoint {
    pub id: u32,
    pub p: Vector3<f64>,
    pub r: Vector3<f64>,
}

pub struct PairTranslation {
    /// The camera's movement in the second frame's orientation, in the solve's fixed unit of depth
    pub c_segment: Vector3<f64>,
    /// This pair's own unit of depth in the fixed one
    pub depth_scale: f64,
    /// Inverse depths of the points, in the pair's unit
    pub inv_depth: HashMap<u32, f64>,
    /// The tracks whose depth was known before this pair
    pub carried_depth: HashSet<u32>,
    /// 0 to 1
    pub confidence: f64,
    /// Median age of the tracks that agree, seconds
    pub track_age_s: f64,
    /// Nothing was carried into this pair: the unit of depth is a new one
    pub new_segment: bool,
}

pub struct TranslationSolver {
    /// Per track: inverse depth at the last frame and its variance
    depth: HashMap<u32, (f64, f64)>,
    velocity: Vector3<f64>,
    /// The pair's unit of depth in the fixed one
    lambda: f64,
    first_seen: HashMap<u32, f64>,
    /// How well the depths carried predicted the pairs so far, against a rotation alone (smoothed)
    pred: Option<f64>,
    last_rotation: Matrix3<f64>,
}
impl Default for TranslationSolver {
    fn default() -> Self {
        Self { depth: HashMap::new(), velocity: Vector3::zeros(), lambda: 1.0, first_seen: HashMap::new(), pred: None, last_rotation: Matrix3::identity() }
    }
}

fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied().unwrap_or(0.0)
}

impl TranslationSolver {
    pub fn reset(&mut self) { *self = Default::default(); }

    /// The rotation the last pair had beyond the motion data's
    pub fn last_rotation(&self) -> Matrix3<f64> { self.last_rotation }

    fn failed(&mut self) -> PairTranslation {
        self.reset();
        PairTranslation { c_segment: Vector3::zeros(), depth_scale: 1.0, inv_depth: HashMap::new(), carried_depth: HashSet::new(), confidence: 0.0, track_age_s: 0.0, new_segment: true }
    }

    // Fit a free rotation without priors on the same known tracks.
    fn rotation_cost(a: &[Vector3<f64>], b: &[Vector3<f64>], known: &[(usize, f64)],
                     weight: f64, robust: f64) -> Option<f64> {
        let mut m = Matrix3::identity();
        for _ in 0..ITERATIONS {
            let mut h = Matrix3::zeros();
            let mut g = Vector3::zeros();
            for &(i, _) in known {
                let ma = m * a[i];
                let r = b[i].cross(&ma);
                let j = -b[i].cross_matrix() * ma.cross_matrix();
                let w = weight / (1.0 + (r.norm() / robust).powi(2));
                h += j.transpose() * j * w;
                g += j.transpose() * r * w;
            }
            let dx = -h.cholesky()?.solve(&g);
            m = Rotation3::from_scaled_axis(dx).into_inner() * m;
        }
        Some(known.iter().map(|&(i, _)| {
            let r = b[i].cross(&(m * a[i]));
            (r.norm_squared() / robust.powi(2)).ln_1p()
        }).sum())
    }

    // Fit motion without priors while keeping the carried depths fixed.
    fn structure_cost(a: &[Vector3<f64>], b: &[Vector3<f64>], known: &[(usize, f64)],
                      velocity: Vector3<f64>, weight: f64, robust: f64) -> Option<f64> {
        let (mut m, mut v) = (Matrix3::identity(), velocity);
        for _ in 0..ITERATIONS {
            let mut h = Matrix6::zeros();
            let mut g = Vector6::zeros();
            for &(i, rho) in known {
                let ma = m * a[i];
                let bx = b[i].cross_matrix();
                let r = b[i].cross(&(ma - rho * v));
                let mut j = Matrix3x6::zeros();
                j.fixed_view_mut::<3, 3>(0, 0).copy_from(&(-bx * ma.cross_matrix()));
                j.fixed_view_mut::<3, 3>(0, 3).copy_from(&(-bx * rho));
                let w = weight / (1.0 + (r.norm() / robust).powi(2));
                h += j.transpose() * j * w;
                g += j.transpose() * r * w;
            }
            let dx = -h.cholesky()?.solve(&g);
            m = Rotation3::from_scaled_axis(dx.fixed_rows::<3>(0).into_owned()).into_inner() * m;
            v += dx.fixed_rows::<3>(3);
        }
        Some(known.iter().map(|&(i, rho)| {
            let r = b[i].cross(&(m * a[i] - rho * v));
            (r.norm_squared() / robust.powi(2)).ln_1p()
        }).sum())
    }

    /// `px` is the tracked pixel's angular size; `tb_s` is the second frame's time, seconds.
    pub fn step(&mut self, pts: &[PairPoint], px: f64, tb_s: f64) -> PairTranslation {
        let n = pts.len();
        if n < MIN_BAND_POINTS { return self.failed(); }
        let a: Vec<_> = pts.iter().map(|p| p.p).collect();
        let b: Vec<_> = pts.iter().map(|p| (p.p + p.r).normalize()).collect();
        let weight = 1.0 / (NOISE_PX * px).powi(2);
        let robust = ROBUST_PX * px;
        let carried_depth: HashSet<_> = pts.iter().filter(|p| self.depth.contains_key(&p.id)).map(|p| p.id).collect();
        let new_segment = carried_depth.len() < MIN_BAND_POINTS;
        let (rho0, var, v0) = if new_segment {
            self.reset();
            let (rho0, var, v0, _) = VisualOdometry::start(&a, &b, Matrix3::identity(), robust);
            (rho0, var, v0)
        } else {
            let (rho0, var) = pts.iter().map(|p| self.depth.get(&p.id).copied().unwrap_or((1.0, 4.0))).unzip();
            (rho0, var, self.velocity)
        };
        // Compare both models on exactly the known tracks before the current joint solve.
        if !new_segment {
            let known: Vec<_> = pts.iter().enumerate().filter_map(|(i, point)|
                self.depth.get(&point.id).map(|&(rho, _)| (i, rho))).collect();
            let Some(c_pred) = Self::structure_cost(&a, &b, &known, self.velocity, weight, robust) else { return self.failed(); };
            let Some(c_rot) = Self::rotation_cost(&a, &b, &known, weight, robust) else { return self.failed(); };
            let ratio = c_pred / c_rot.max(1e-300);
            self.pred = Some(self.pred.map_or(ratio, |previous| 0.2 * ratio + 0.8 * previous));
        }
        let prediction_rejected = self.pred.is_some_and(|pred| pred > PRED_MAX);
        let mut rho = rho0.clone();
        let (mut m, mut v) = (Matrix3::identity(), v0);
        let mut h = Matrix6::zeros();
        let mut hxr = vec![Vector6::zeros(); n];
        let mut hrr = vec![0.0; n];
        let mut gr = vec![0.0; n];
        for _ in 0..ITERATIONS {
            let mut hxx = Matrix6::zeros();
            let mut gx = Vector6::zeros();
            for i in 0..n {
                let ma = m * a[i];
                let bx = b[i].cross_matrix();
                let r = b[i].cross(&(ma - v * rho[i]));
                let w = weight / (1.0 + (r.norm() / robust).powi(2));
                let mut jx = Matrix3x6::zeros();
                jx.fixed_view_mut::<3, 3>(0, 0).copy_from(&(-bx * ma.cross_matrix()));
                jx.fixed_view_mut::<3, 3>(0, 3).copy_from(&(-bx * rho[i]));
                let jr = -b[i].cross(&v);
                let jxt = jx.transpose();
                hxx += jxt * jx * w;
                gx += jxt * r * w;
                hxr[i] = jxt * jr * w;
                hrr[i] = w * jr.norm_squared() + 1.0 / var[i];
                gr[i] = w * jr.dot(&r) + (rho[i] - rho0[i]) / var[i];
            }
            let omega = Rotation3::from_matrix_unchecked(m).scaled_axis();
            for k in 0..3 {
                let prior_px = if k < 2 { YAW_PITCH_PRIOR_PX } else { ROLL_PRIOR_PX };
                let rot_weight = 1.0 / (prior_px * px).powi(2);
                hxx[(k, k)] += rot_weight;
                gx[k] += omega[k] * rot_weight;
            }
            // Eliminate each point's depth before solving the six motion components.
            h = hxx;
            let mut g = gx;
            for i in 0..n {
                h -= hxr[i] * hxr[i].transpose() / hrr[i];
                g -= hxr[i] * (gr[i] / hrr[i]);
            }
            let Some(chol) = h.cholesky() else { return self.failed(); };
            let dx = -chol.solve(&g);
            m = Rotation3::from_scaled_axis(dx.fixed_rows::<3>(0).into_owned()).into_inner() * m;
            v += dx.fixed_rows::<3>(3);
            for i in 0..n { rho[i] = (rho[i] - (gr[i] + hxr[i].dot(&dx)) / hrr[i]).max(0.0); }
        }
        let Some(cov) = h.try_inverse() else { return self.failed(); };

        // Capture pair-scale outputs before advancing depths and normalizing the filter state.
        let c = m.transpose() * v;
        let inliers: Vec<usize> = (0..n).filter(|&i| b[i].cross(&(m * a[i] - v * rho[i])).norm() <= 3.0 * robust).collect();
        let ref_rho = median(inliers.iter().map(|&i| rho[i]).collect());
        let sigma_c = cov[(3, 3)].max(cov[(4, 4)]).max(cov[(5, 5)]).sqrt();
        let lin = |x: f64, x0: f64, x1: f64| ((x - x0) / (x1 - x0)).clamp(0.0, 1.0);
        let posterior = if c.norm() * ref_rho / px < 0.3 { 1.0 } else { lin(sigma_c / c.norm(), 1.0, 0.25) };
        let confidence = lin(inliers.len() as f64, 60.0, 200.0)
            .min(lin(inliers.len() as f64 / n as f64, 0.3, 0.6)).min(posterior);
        let confidence = if new_segment || prediction_rejected { 0.0 } else { confidence };
        self.first_seen = pts.iter().map(|p| (p.id, self.first_seen.get(&p.id).copied().unwrap_or(tb_s))).collect();
        let output = PairTranslation {
            c_segment: c * self.lambda, depth_scale: self.lambda,
            inv_depth: pts.iter().zip(&rho).map(|(p, r)| (p.id, *r)).collect(),
            carried_depth,
            confidence,
            track_age_s: median(inliers.iter().map(|&i| tb_s - self.first_seen[&pts[i].id]).collect()),
            new_segment,
        };
        if prediction_rejected {
            self.reset();
            return output;
        }
        let mut depth: Vec<(f64, f64)> = (0..n).map(|i| {
            let r = rho[i] / (a[i] - c * rho[i]).norm().max(1e-6);
            (r, 1.0 / hrr[i] + (DEPTH_NOISE_REL * r).powi(2))
        }).collect();
        let s = median(depth.iter().map(|d| d.0).collect());
        let s = if s > 1e-9 { s } else { 1.0 };
        for d in depth.iter_mut() { d.0 /= s; d.1 /= s * s; }
        self.depth = pts.iter().map(|p| p.id).zip(depth).collect();
        self.velocity = v * s;
        self.lambda /= s;
        self.last_rotation = m;
        output
    }
}
