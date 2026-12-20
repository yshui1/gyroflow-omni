// SPDX-License-Identifier: GPL-3.0-or-later
// Ported from the NiYien Gyroflow fork (github.com/NiYien/gyroflow, gyro_source/optical_translation.rs)

//! Translation stabilization: the shake of the camera's position, which no gyroscope measures.
//!
//! What a step, a bump or a swaying hand does to the picture beyond turning it depends on how far away things are, so
//! it can't be taken out of all of the picture at once. The analysis (`synchronization::optical_motion::translation`)
//! measures, from the tracked points and with the motion data's rotation taken out, how the picture of one layer of depth
//! moves: sideways, up and down, and nearer or farther (its expansion). Here that motion, together with the rotation the
//! smoothing left in, is the whole movement of that layer on screen, and what's shake of it - its deviation from its own
//! local straight line - is taken out: by a shift and, for the movement along the lens axis, a scale of the picture,
//! within a budget (`MAX_SHIFT`, `MAX_AXIAL_SHIFT`). Things at other depths keep their parallax against that layer.
//!
//! The samples are measured against particular orientations, in a particular context (`measured_on`), like the rotation
//! correction (`OpticalCorrection`); the curve planned from them also depends on the smoothed path, so it's planned
//! again after every smoothing (`GyroSource::planned_translation`).
//!
//! Everything here is in the output picture's normalized plane (x right, y down), before the video rotation

mod planning;

use nalgebra::{ Matrix3, Vector2, Vector3 };
use super::Quat64;

pub const VERSION: u32 = 1;

/// The most the picture is shifted, in short sides of the source frame: half of it without any softening
const MAX_SHIFT: f64 = 0.08;
/// The most it's scaled for the movement along the lens axis
const MAX_AXIAL_SHIFT: f64 = 0.04;
/// The smoothness is at most this many times the age of the tracks: a movement slower than a track lives can't be told
/// from the errors of chaining short ones
const TRACK_AGE_K: f64 = 2.0;

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct OpticalTranslationSettings {
    /// Choose the reference layer and the smoothness from the analysis; `reference` and `smoothness_s` are kept but unused
    pub auto: bool,
    /// The layer held steady, as a multiple of the inverse depth of the far part of the picture: 0 is infinitely far (the
    /// movement isn't compensated at all), 1 the distant scenery, more is nearer
    pub reference: f64,
    /// Movements faster than about this are shake, seconds
    pub smoothness_s: f64,
    /// Compensate the movement along the lens axis too
    pub along_axis: bool,
}
impl Default for OpticalTranslationSettings {
    fn default() -> Self { Self { auto: true, reference: 1.0, smoothness_s: 1.0, along_axis: true } }
}

/// Translation stabilization as the user set it
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TranslationStabilization {
    pub enabled: bool,
    pub settings: OpticalTranslationSettings,
}

/// What was measured between a frame and the sample before it, in the source camera's axes (x right, y down)
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct TranslationSample {
    /// Video time of the middle of the frame's readout, and the frame (the motion data of its part is the one to read)
    pub timestamp_us: i64,
    pub frame: u32,
    /// Samples of one unbroken run of tracked frames
    pub segment: u32,
    /// Samples sharing a fixed unit of depth, within a segment
    pub depth_segment: u32,
    pub track_age_s: f32,
    pub focal_length_over_short_side: f32,
    /// Motion and expansion of the layer with relative inverse depth one, on the image plane
    pub layer_motion: [f32; 2],
    pub layer_scale_rate: f32,
    /// The expansion visible in the picture, measured without any model of depth; absent when nothing supports one
    pub observed_scale_rate: Option<f32>,
    /// Relative inverse depth of the far part of the picture, and of the layer most of it follows (0: none)
    pub far_beta: f32,
    pub auto_beta: f32,
    /// Confidence in the fit, 0 to 1
    pub weight: f32,
}
impl TranslationSample {
    fn geometry(&self) -> Option<planning::Geometry> {
        let focal_ratio = self.focal_length_over_short_side as f64;
        (focal_ratio.is_finite() && focal_ratio > 0.0).then(|| planning::Geometry { world_to_camera: Matrix3::identity(), focal_ratio })
    }
}

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct OpticalTranslation {
    pub version: u32,
    pub enabled: bool,
    pub settings: OpticalTranslationSettings,
    pub samples: Vec<TranslationSample>,
    /// `optical_correction::checksum` of the orientations it was measured against, any optical correction included
    pub quats_checksum: u64,
    /// And of the rest it was measured with, see `OpticalCorrection::context_checksum`
    pub context_checksum: u64,
    /// Frame pairs measured, and how many of them something was measured in
    pub pairs: usize,
    pub measured_pairs: usize,
    /// Whether the motion data is the one it was measured on, as of the last integration (`GyroSource`)
    #[serde(skip)]
    pub applies: bool,
    #[serde(skip)]
    curve: Vec<CurvePoint>,
    #[serde(skip)]
    layer_paths: Vec<LayerPath>,
    #[serde(skip)]
    effective_smoothness_s: f64,
    #[serde(skip)]
    axial_support: f64,
}

/// Where the smoothing left the camera at a sample: the output camera's orientation, and the rotation from the source
/// camera's axes to its
#[derive(Clone, Copy, Debug)]
pub struct PathPoint {
    pub output: Quat64,
    pub source_to_output: Quat64,
}
impl Default for PathPoint {
    fn default() -> Self { Self { output: Quat64::identity(), source_to_output: Quat64::identity() } }
}

#[derive(Clone, Debug)]
struct CurvePoint {
    timestamp_us: i64,
    segment: u32,
    shift: Vector3<f64>,
}

/// All of the reference layer's own movement over a segment, for what it does within a frame's readout
#[derive(Clone, Debug)]
struct LayerPath {
    first_ts_us: i64,
    last_ts_us: i64,
    /// Knot times in seconds from `first_ts_us`, and cubic coefficients per interval: `a + u·(b + u·(c + u·d))`
    times_s: Vec<f64>,
    coeffs_x: Vec<[f64; 4]>,
    coeffs_y: Vec<[f64; 4]>,
}

/// What one frame is compensated by, see `OpticalTranslation::at_frame`
#[derive(Clone, Copy, Debug)]
pub struct FrameTranslation<'a> {
    shift: Vector2<f64>,
    scale: f64,
    /// The layer's path through the frame, and where on it the frame itself is: the rows' shifts are against that
    path: Option<(&'a LayerPath, Vector2<f64>)>,
    delta_limit: f64,
}

// The neighbours' estimate uses the time scale of the reference layer's filter (`filtered_beta`)
const NEIGHBOUR_SIGMA_S: f64 = 0.25;
const NEIGHBOUR_RADIUS_S: f64 = 0.75;

/// The most a shift standing in for a turn of the camera may quickly stretch the picture's edges against its middle (rms),
/// and the most of a quick turn it may stand in for at all, however long the lens: in short sides of the frame
const MAX_STRETCH: f64 = 0.002;
const MAX_TURN_SHIFT: f64 = 0.008;
/// What's quick: a stretch that takes longer than about this isn't seen as one, seconds
const QUICK_SIGMA_S: f64 = 0.25;
/// How long to either side that's judged over
const TURN_WINDOW_S: f64 = 1.0;

/// The axial compensation is checked against the picture over this long to either side, and eased in and out over it
const AXIAL_WINDOW_S: f64 = 0.5;
/// ... and isn't where the picture's expansion couldn't be told for more than this share of it
const AXIAL_MAX_UNSEEN: f64 = 0.25;

// Automatic smoothness: the strongest one whose request leaves the budget for at most this share of the segment's time
const AUTO_SIGMA_MIN_S: f64 = 0.1;
const AUTO_SIGMA_MAX_S: f64 = 10.0;
const AUTO_SIGMA_STEPS_PER_DECADE: f64 = 10.0;
const AUTO_OVER_BUDGET_TIME: f64 = 0.3;

fn median(values: &mut [f64]) -> f64 {
    if values.is_empty() { return 0.0; }
    values.sort_by(f64::total_cmp);
    let middle = values.len() / 2;
    if values.len() % 2 == 0 { values[middle - 1] * 0.5 + values[middle] * 0.5 } else { values[middle] }
}

fn time_difference_s(a: i64, b: i64) -> f64 {
    (a as i128 - b as i128) as f64 / 1e6
}

/// Time a sample stands for: half the span to its neighbours, or one for a lone sample
fn sample_duration(times: &[f64], j: usize) -> f64 {
    let n = times.len();
    if n == 1 { 1.0 } else { (times[(j + 1).min(n - 1)] - times[j.saturating_sub(1)]) * 0.5 }
}

/// A depth smoothed over the samples of its depth unit around it; `log` averages log depths, so a switch between layers
/// fades evenly in depth
fn filtered_beta(segment: &[TranslationSample], beta: impl Fn(&TranslationSample) -> f32, log: bool) -> Vec<f64> {
    let n = segment.len();
    let times: Vec<_> = segment.iter().map(|s| time_difference_s(s.timestamp_us, segment[0].timestamp_us)).collect();
    let mut output = vec![0.0; n];
    for i in 0..n {
        let left = times.partition_point(|t| *t < times[i] - 0.75);
        let right = times.partition_point(|t| *t <= times[i] + 0.75);
        let (mut sum, mut weights) = (0.0, 0.0);
        for j in left..right {
            let s = &segment[j];
            if s.depth_segment != segment[i].depth_segment { continue; }
            let value = beta(s);
            if !value.is_finite() || value <= 0.0 || !s.weight.is_finite() || s.weight <= 0.0 { continue; }
            let duration = sample_duration(&times, j);
            let weight = (-0.5 * ((times[j] - times[i]) / 0.25).powi(2)).exp() * s.weight.clamp(0.0, 1.0) as f64 * duration;
            sum += weight * if log { (value as f64).ln() } else { value as f64 };
            weights += weight;
        }
        if weights > 0.0 { output[i] = if log { (sum / weights).exp() } else { sum / weights }; }
    }
    output
}

/// The motion each pair adds. Confidence says how far a pair's own measurement can be trusted, not how much the layer
/// moved: a trusted pair keeps its measurement, an untrusted one takes the weighted estimate of its neighbours, and
/// confidence mixes the two in between. The estimate is pulled toward no motion by a prior that weighs like a trusted
/// pair at two sigma, so where none is near, the motion fades to zero instead of carrying a distant velocity
fn blend_motion(segment: &[TranslationSample], measured: &[Vector3<f64>]) -> Vec<Vector3<f64>> {
    let times: Vec<_> = segment.iter().map(|s| time_difference_s(s.timestamp_us, segment[0].timestamp_us)).collect();
    let durations: Vec<_> = (0..segment.len()).map(|j| sample_duration(&times, j)).collect();
    let prior = (-2.0_f64).exp();
    segment.iter().enumerate().map(|(i, sample)| {
        let confidence = sample.weight as f64;
        // Exactly the measurement, so fully trusted analyses build the same curve as before.
        if confidence == 1.0 { return measured[i]; }
        let left = times.partition_point(|t| *t < times[i] - NEIGHBOUR_RADIUS_S);
        let right = times.partition_point(|t| *t <= times[i] + NEIGHBOUR_RADIUS_S);
        let (mut sum, mut weights) = (Vector3::zeros(), 0.0);
        for j in (left..right).filter(|j| *j != i) {
            let weight = (-0.5 * ((times[j] - times[i]) / NEIGHBOUR_SIGMA_S).powi(2)).exp() * segment[j].weight as f64 * durations[j];
            if weight > 0.0 {
                sum += measured[j] * weight;
                weights += weight;
            }
        }
        let estimate = sum / (weights + prior * durations[i]);
        measured[i] * confidence + estimate * (1.0 - confidence)
    }).collect()
}

/// Position minus its Gaussian-weighted local straight line (least squares over ±3σ, taken at the sample), so a constant
/// velocity stays as it is. Where the range ends the line is fitted to the side there is. `None` when cancelled
fn high_pass(times: &[f64], positions: &[Vector3<f64>], sigma: f64, cancelled: &dyn Fn() -> bool) -> Option<Vec<Vector3<f64>>> {
    let radius = 3.0 * sigma;
    let mut request = Vec::with_capacity(times.len());
    for i in 0..times.len() {
        if cancelled() { return None; }
        let left = times.partition_point(|time| *time < times[i] - radius);
        let right = times.partition_point(|time| *time <= times[i] + radius);
        // Weighted moments about this sample, of the positions relative to it
        let (mut s0, mut s1, mut s2) = (0.0, 0.0, 0.0);
        let (mut m0, mut m1) = (Vector3::zeros(), Vector3::zeros());
        for j in left..right {
            let dt = times[j] - times[i];
            let weight = (-0.5 * (dt / sigma).powi(2)).exp();
            let relative = positions[j] - positions[i];
            s0 += weight;
            s1 += weight * dt;
            s2 += weight * dt * dt;
            m0 += relative * weight;
            m1 += relative * (weight * dt);
        }
        let det = s0 * s2 - s1 * s1;
        // A lone sample has no line: its weighted mean is itself
        let line = if det > 0.0 { (m0 * s2 - m1 * s1) / det } else { m0 / s0 };
        request.push(-line);
    }
    Some(request)
}

/// What to take out of the picture: the shake of the layer's own movement `layer`, and of the rotation the smoothing left
/// in, `turn`, only what a shift can stand in for.
///
/// A shift moves all of the picture alike, and a turn of the camera moves its edges more than its middle, the wider the lens
/// the more. Where the smoothing leaves only slow rotation in, the two are the same to the eye, and taking both out together
/// holds the picture still. Where it leaves the quick shake (a low smoothness, for it to stay in), shifting against it would
/// hold the middle still and let the edges stretch and the roll show around it, stiller than it was asked for and worse
/// to look at. That part is the smoothing's to take out or leave.
///
/// What stays in of the turn can be what the operator did against the movement, keeping the subject in place. Without the
/// movement it would show: as much of the movement stays in as makes the least of the two together. `quick` is the quick
/// part of the turn (`QUICK_SIGMA_S`)
fn wanted(times: &[f64], layer: &[Vector3<f64>], turn: &[Vector3<f64>], quick: &[Vector3<f64>], geometry: &[planning::Geometry]) -> Vec<Vector3<f64>> {
    let n = times.len();
    let windows: Vec<_> = (0..n).map(|i| times.partition_point(|t| *t < times[i] - TURN_WINDOW_S)..times.partition_point(|t| *t <= times[i] + TURN_WINDOW_S)).collect();
    // Eased over the window, so none of it is seen changing
    let eased = |v: Vec<f64>| -> Vec<f64> { windows.iter().map(|w| v[w.clone()].iter().sum::<f64>() / w.len() as f64).collect() };
    let share = eased((0..n).map(|i| {
        let w = windows[i].clone();
        let rms = (w.clone().map(|j| quick[j].xy().norm_squared()).sum::<f64>() / w.len() as f64).sqrt() * geometry[i].focal_ratio;
        // How much farther a turn moves the edge of a 16:9 picture than its middle, as a share
        let stretch = (8.0 / 9.0 / geometry[i].focal_ratio).powi(2);
        let limit = (MAX_STRETCH / stretch).min(MAX_TURN_SHIFT);
        // Past that it's soon left alone: a pan that keeps the subject in place has some quick turning in it, what a low
        // smoothness leaves in has several times that
        if rms > limit { (limit / rms).powi(2) } else { 1.0 }
    }).collect());
    let gain: [Vec<f64>; 2] = std::array::from_fn(|axis| eased((0..n).map(|i| {
        let (mut both, mut energy) = (0.0, 0.0);
        for j in windows[i].clone() {
            both += turn[j][axis] * (1.0 - share[j]) * layer[j][axis];
            energy += layer[j][axis].powi(2);
        }
        if energy > 0.0 { (1.0 + both / energy).clamp(0.0, 1.0) } else { 1.0 }
    }).collect()));
    (0..n).map(|i| Vector3::new(
        layer[i].x * gain[0][i] + turn[i].x * share[i],
        layer[i].y * gain[1][i] + turn[i].y * share[i],
        layer[i].z
    )).collect()
}

/// How much of the axial compensation the visible expansion supports at each sample: the least that any second around it
/// does, and nothing where the expansion couldn't be seen or contradicts it, easing from one to the other so the change
/// itself isn't seen. The depths behind the compensation can be misled by something near that moves; what most of the
/// picture visibly does can't
fn axial_support(samples: &[TranslationSample], times: &[f64], request: &[Vector3<f64>], sigma: f64, cancelled: &dyn Fn() -> bool) -> Option<Vec<f64>> {
    let n = samples.len();
    if n < 3 { return Some(vec![0.0; n]); }
    let window = |i: usize, radius: f64| times.partition_point(|t| *t < times[i] - radius)..times.partition_point(|t| *t <= times[i] + radius);
    // A pair it couldn't be told in goes on as the ones around it did: taken for a stop, it would be a step in a steady
    // approach, far larger than any shake
    let mut position = 0.0;
    let observed: Vec<Vector3<f64>> = samples.iter().enumerate().map(|(i, s)| {
        position += if i == 0 { 0.0 } else { s.observed_scale_rate.map(|v| v as f64).unwrap_or_else(|| {
            let (sum, count) = samples[window(i, 2.0 * AXIAL_WINDOW_S)].iter().filter_map(|s| s.observed_scale_rate).fold((0.0, 0.0), |a, v| (a.0 + v as f64, a.1 + 1.0));
            if count > 0.0 { sum / count } else { 0.0 }
        }) };
        Vector3::new(0.0, 0.0, position)
    }).collect();
    // Both in the same band, a short one, so what's wrong somewhere says nothing about the rest of the clip
    let band = sigma.min(AXIAL_WINDOW_S);
    let (target, request) = (high_pass(times, &observed, band, cancelled)?, high_pass(times, request, band, cancelled)?);
    let local: Vec<f64> = (0..n).map(|i| {
        let (mut covariance, mut energy, mut unseen, mut seconds) = (0.0, 0.0, 0.0, 0.0);
        for j in window(i, AXIAL_WINDOW_S) {
            let duration = sample_duration(times, j);
            // (`high_pass` gives what's to be taken out: the sign is the same for both)
            covariance += duration * target[j].z * request[j].z;
            energy += duration * request[j].z.powi(2);
            seconds += duration;
            // The first sample has nothing before it to have grown from
            if j > 0 && samples[j].observed_scale_rate.is_none() { unseen += duration; }
        }
        if unseen > seconds * AXIAL_MAX_UNSEEN { 0.0 } else if energy > f64::EPSILON { (covariance / energy).clamp(0.0, 1.0) } else { 1.0 }
    }).collect();
    if cancelled() { return None; }
    let least: Vec<f64> = (0..n).map(|i| local[window(i, AXIAL_WINDOW_S)].iter().copied().fold(1.0, f64::min)).collect();
    Some((0..n).map(|i| {
        let (mut sum, mut weights) = (0.0, 0.0);
        for j in window(i, AXIAL_WINDOW_S) {
            let w = sample_duration(times, j) * (0.5 + 0.5 * (std::f64::consts::PI * (times[j] - times[i]) / AXIAL_WINDOW_S).cos());
            sum += w * least[j];
            weights += w;
        }
        if weights > 0.0 { sum / weights } else { least[i] }
    }).collect())
}

/// Share of the segment's time in which the request leaves the budget, measured like `planning::constrain`
fn over_budget_time(times: &[f64], request: &[Vector3<f64>], geometry: &[planning::Geometry], budget: f64) -> f64 {
    let (mut over, mut total) = (0.0, 0.0);
    for i in 0..times.len() {
        let duration = sample_duration(times, i);
        if request[i].xy().norm() * geometry[i].focal_ratio > budget { over += duration; }
        total += duration;
    }
    if total > 0.0 { over / total } else { 0.0 }
}

/// Smoothness in seconds and its share of time over the budget. Tried from weak to strong, up to the first that overruns.
/// By the movement across the picture alone: the one along the lens axis, which shows less, only gets what that allows
fn auto_sigma(times: &[f64], geometry: &[planning::Geometry], cap: f64, request: &dyn Fn(f64) -> Option<Vec<Vector3<f64>>>) -> Option<(f64, f64)> {
    let upper = cap.min(AUTO_SIGMA_MAX_S);
    let mut chosen = None;
    for step in 0.. {
        let sigma = (AUTO_SIGMA_MIN_S * 10.0_f64.powf(step as f64 / AUTO_SIGMA_STEPS_PER_DECADE)).min(upper).max(0.001);
        let over = over_budget_time(times, &request(sigma)?, geometry, MAX_SHIFT * 0.5);
        if over > AUTO_OVER_BUDGET_TIME && chosen.is_some() { break; }
        chosen = Some((sigma, over));
        if over > AUTO_OVER_BUDGET_TIME || sigma >= upper { break; }
    }
    chosen
}

fn soft_limit(x: f64, limit: f64) -> f64 {
    let half = limit / 2.0;
    if x <= half { x } else { half + half * ((x - half) / half).tanh() }
}

fn eval_cubic(c: &[f64; 4], u: f64) -> f64 {
    c[0] + u * (c[1] + u * (c[2] + u * c[3]))
}

/// A C2 not-a-knot cubic spline through strictly increasing `times` (linear for 2 points, quadratic for 3)
fn fit_not_a_knot_cubic_1d(times: &[f64], values: &[f64]) -> Option<Vec<[f64; 4]>> {
    let n = times.len();
    if n < 2 || n != values.len() { return None; }
    if values.iter().any(|v| !v.is_finite()) { return None; }
    let mut h = Vec::with_capacity(n - 1);
    let mut d = Vec::with_capacity(n - 1);
    for i in 0..n - 1 {
        let hi = times[i + 1] - times[i];
        if !(hi.is_finite() && hi > 0.0) { return None; }
        let di = (values[i + 1] - values[i]) / hi;
        if !di.is_finite() { return None; }
        h.push(hi);
        d.push(di);
    }
    if n == 2 {
        return Some(vec![[values[0], d[0], 0.0, 0.0]]);
    }
    let s: Vec<f64> = if n == 3 {
        let s1 = (h[1] * d[0] + h[0] * d[1]) / (h[0] + h[1]);
        vec![2.0 * d[0] - s1, s1, 2.0 * d[1] - s1]
    } else {
        let mut lower = vec![0.0; n];
        let mut diag = vec![0.0; n];
        let mut upper = vec![0.0; n];
        let mut rhs = vec![0.0; n];
        diag[0] = h[1];
        upper[0] = h[0] + h[1];
        rhs[0] = (h[1] * (3.0 * h[0] + 2.0 * h[1]) * d[0] + h[0] * h[0] * d[1]) / (h[0] + h[1]);
        for i in 1..n - 1 {
            lower[i] = h[i];
            diag[i] = 2.0 * (h[i - 1] + h[i]);
            upper[i] = h[i - 1];
            rhs[i] = 3.0 * (h[i] * d[i - 1] + h[i - 1] * d[i]);
        }
        let (a, b, da, db) = (h[n - 3], h[n - 2], d[n - 3], d[n - 2]);
        lower[n - 1] = a + b;
        diag[n - 1] = a;
        rhs[n - 1] = (b * b * da + a * (2.0 * a + 3.0 * b) * db) / (a + b);
        for i in 1..n {
            if !diag[i - 1].is_finite() || diag[i - 1].abs() <= 1e-18 { return None; }
            let factor = lower[i] / diag[i - 1];
            diag[i] -= factor * upper[i - 1];
            rhs[i] -= factor * rhs[i - 1];
        }
        if !diag[n - 1].is_finite() || diag[n - 1].abs() <= 1e-18 { return None; }
        let mut slopes = vec![0.0; n];
        slopes[n - 1] = rhs[n - 1] / diag[n - 1];
        for i in (0..n - 1).rev() {
            slopes[i] = (rhs[i] - upper[i] * slopes[i + 1]) / diag[i];
        }
        slopes
    };
    if s.iter().any(|v| !v.is_finite()) { return None; }
    let mut coeffs = Vec::with_capacity(n - 1);
    for i in 0..n - 1 {
        let hi = h[i];
        let c = (3.0 * d[i] - 2.0 * s[i] - s[i + 1]) / hi;
        let k = (s[i] + s[i + 1] - 2.0 * d[i]) / (hi * hi);
        if !(c.is_finite() && k.is_finite()) { return None; }
        coeffs.push([values[i], s[i], c, k]);
    }
    Some(coeffs)
}

impl LayerPath {
    fn eval(&self, ts_us: f64) -> Vector2<f64> {
        const MAX_END_EXTRAP_S: f64 = 0.05;
        let t = (ts_us - self.first_ts_us as f64) / 1e6;
        let last_t = *self.times_s.last().expect("segment has at least 2 knots");
        if t < 0.0 {
            let u = t.max(-MAX_END_EXTRAP_S);
            return Vector2::new(
                self.coeffs_x[0][0] + self.coeffs_x[0][1] * u,
                self.coeffs_y[0][0] + self.coeffs_y[0][1] * u,
            );
        }
        if t > last_t {
            let last = self.coeffs_x.len() - 1;
            let h = last_t - self.times_s[last];
            let u = (t - last_t).min(MAX_END_EXTRAP_S);
            let extrap = |c: &[f64; 4]| {
                let end_val = eval_cubic(c, h);
                let slope = c[1] + h * (2.0 * c[2] + 3.0 * h * c[3]);
                end_val + slope * u
            };
            return Vector2::new(extrap(&self.coeffs_x[last]), extrap(&self.coeffs_y[last]));
        }
        let idx = self.times_s.partition_point(|&tk| tk <= t).saturating_sub(1).min(self.coeffs_x.len() - 1);
        let u = t - self.times_s[idx];
        Vector2::new(eval_cubic(&self.coeffs_x[idx], u), eval_cubic(&self.coeffs_y[idx], u))
    }
}

/// Unusable fits carry no motion and no confidence; the rest keep a confidence within [0, 1]
fn clean(mut s: TranslationSample) -> TranslationSample {
    s.observed_scale_rate = s.observed_scale_rate.filter(|v| v.is_finite());
    if s.layer_motion.iter().all(|v| v.is_finite()) && s.layer_scale_rate.is_finite() && s.far_beta.is_finite() && s.far_beta > 0.0 && s.weight.is_finite() {
        s.weight = s.weight.clamp(0.0, 1.0);
    } else {
        s.layer_motion = [0.0; 2];
        s.layer_scale_rate = 0.0;
        s.far_beta = 0.0;
        s.weight = 0.0;
    }
    s
}

/// Motion of the previous output's centre ray in the current output's plane
fn retained_rotation(previous: &Quat64, current: &Quat64) -> Vector2<f64> {
    let ray = current.inverse() * previous * Vector3::new(0.0, 0.0, -1.0);
    if !ray.iter().all(|v| v.is_finite()) || ray.z >= -1e-9 { return Vector2::zeros(); }
    Vector2::new(-ray.x / ray.z, ray.y / ray.z)
}

impl OpticalTranslation {
    pub fn new(samples: Vec<TranslationSample>, settings: OpticalTranslationSettings) -> Self {
        Self { version: VERSION, enabled: true, samples, settings, ..Default::default() }
    }

    /// Whether it was measured against these orientations, in this context
    pub fn measured_on(&self, quats_checksum: u64, context_checksum: u64) -> bool {
        self.version == VERSION && self.quats_checksum == quats_checksum && self.context_checksum == context_checksum
    }
    /// Whether it compensates anything
    pub fn is_active(&self) -> bool {
        self.enabled && self.applies && !self.curve.is_empty()
    }
    /// The smoothness in force, seconds: chosen by the analysis, or the one set, as far as the tracks allow it
    pub fn effective_smoothness_s(&self) -> f64 { self.effective_smoothness_s }

    /// How much of the movement along the lens axis the picture agreed with, 0 to 1 over the clip
    pub fn axial_support(&self) -> f64 { self.axial_support }

    /// Of everything the compensation depends on but the smoothed path, which has a key of its own
    pub fn hash_into(&self, hasher: &mut impl std::hash::Hasher) {
        hasher.write_u8(self.enabled as u8 | (self.applies as u8) << 1);
        if !self.enabled || !self.applies { return; }
        hasher.write_u32(self.version);
        hasher.write_u8(self.settings.auto as u8 | (self.settings.along_axis as u8) << 1);
        hasher.write_u64(self.settings.reference.to_bits());
        hasher.write_u64(self.settings.smoothness_s.to_bits());
        hasher.write_u64(self.quats_checksum);
        hasher.write_u64(self.context_checksum);
        hasher.write_usize(self.samples.len());
        for s in &self.samples {
            hasher.write_i64(s.timestamp_us);
            for v in [s.layer_motion[0], s.layer_motion[1], s.layer_scale_rate, s.far_beta, s.auto_beta, s.weight] { hasher.write_u32(v.to_bits()); }
        }
    }

    /// Plans the compensation for a smoothed path: `path` has a point for each of the samples. The old plan stays when
    /// `cancelled`, and this returns false
    pub fn plan(&mut self, path: &[PathPoint], cancelled: &dyn Fn() -> bool) -> bool {
        let began = std::time::Instant::now();
        let (mut curve, mut layer_paths, mut smoothness, mut axial) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let geometry: Option<Vec<_>> = self.samples.iter().map(TranslationSample::geometry).collect();
        let Some(geometry) = geometry.filter(|_| path.len() == self.samples.len()) else {
            self.curve.clear();
            self.layer_paths.clear();
            return true;
        };
        let samples: Vec<_> = self.samples.iter().copied().map(clean).collect();
        let settings = self.settings;
        let finite = |v: f64, default: f64| if v.is_finite() { v } else { default };
        let reference = if settings.auto { 1.0 } else { finite(settings.reference, 0.0) };
        let mut start = 0;
        while start < samples.len() {
            if cancelled() { return false; }
            let end = start + samples[start..].iter().take_while(|s| s.segment == samples[start].segment).count();
            let (segment, geometry, path) = (&samples[start..end], &geometry[start..end], &path[start..end]);
            start = end;
            if segment.len() == 1 {
                curve.push(CurvePoint { timestamp_us: segment[0].timestamp_us, segment: segment[0].segment, shift: Vector3::zeros() });
                continue;
            }
            let times: Vec<f64> = segment.iter().map(|s| time_difference_s(s.timestamp_us, segment[0].timestamp_us)).collect();
            // The ±3σ window within half the segment: beyond it the local line is one line through all of it, and motion
            // slower than the segment is long can't be told from the camera's own movement
            let length_cap = times[times.len() - 1] / 6.0;
            let age_cap = TRACK_AGE_K * median(&mut segment.iter().map(|s| s.track_age_s as f64).filter(|a| a.is_finite() && *a >= 0.0).collect::<Vec<_>>());
            let sigma_cap = length_cap.min(age_cap);

            // The reference layer's motion of each pair, in the output's axes, then what untrusted pairs take from their
            // neighbours: compared in image units, as their depths may not share one
            let has_dominant = settings.auto && segment.iter().any(|s| s.auto_beta > 0.0 && s.weight > 0.0);
            let depths = if has_dominant { filtered_beta(segment, |s| s.auto_beta, true) } else { filtered_beta(segment, |s| s.far_beta, false) };
            let measured: Vec<Vector3<f64>> = segment.iter().zip(&depths).zip(path).map(|((s, depth), p)| {
                let gain = reference * depth;
                let m = p.source_to_output * Vector3::new(s.layer_motion[0] as f64, -s.layer_motion[1] as f64, 0.0);
                Vector3::new(m.x, -m.y, s.layer_scale_rate as f64) * gain
            }).collect();
            let motion = blend_motion(segment, &measured);

            let (mut at, mut turned) = (Vector3::zeros(), Vector3::zeros());
            let (mut layer, mut turn) = (Vec::with_capacity(segment.len()), Vec::with_capacity(segment.len()));
            for (i, m) in motion.iter().enumerate() {
                if i > 0 {
                    let rotation = retained_rotation(&path[i - 1].output, &path[i].output);
                    turned += Vector3::new(rotation.x, rotation.y, 0.0);
                    at += Vector3::new(m.x, m.y, if settings.along_axis { m.z } else { 0.0 });
                }
                layer.push(at);
                turn.push(turned);
            }
            let along = |axis: usize| fit_not_a_knot_cubic_1d(&times, &layer.iter().map(|p| p[axis]).collect::<Vec<_>>());
            if let (Some(coeffs_x), Some(coeffs_y)) = (along(0), along(1)) {
                layer_paths.push(LayerPath { first_ts_us: segment[0].timestamp_us, last_ts_us: segment[segment.len() - 1].timestamp_us, times_s: times.clone(), coeffs_x, coeffs_y });
            }

            let Some(quick) = high_pass(&times, &turn, QUICK_SIGMA_S, cancelled) else { return false };
            let request = |sigma: f64| Some(wanted(&times, &high_pass(&times, &layer, sigma, cancelled)?, &high_pass(&times, &turn, sigma, cancelled)?, &quick, geometry));
            let sigma = if settings.auto {
                let Some((sigma, _)) = auto_sigma(&times, geometry, sigma_cap, &request) else { return false };
                sigma
            } else {
                finite(settings.smoothness_s, 1.0).min(sigma_cap)
            }.max(0.001);
            smoothness.push(sigma);

            let Some(request) = request(sigma) else { return false };
            // The ends are as free as the rest: an analyzed range is what gets rendered, there's nothing past it to meet
            let fixed = vec![false; segment.len()];
            let shifts = match planning::constrain(&times, &request, geometry, &fixed, sigma, MAX_SHIFT * 0.5, MAX_AXIAL_SHIFT * 0.5, settings.along_axis, cancelled) {
                Ok((shifts, _)) => shifts,
                Err(e) if e.reason == planning::SolveError::Cancelled => return false,
                // `at_frame` keeps each frame within the limits by itself
                Err(e) => { ::log::warn!("Translation stabilization: the plan of {} samples failed ({:?}), limited frame by frame", segment.len(), e.reason); request }
            };
            let from = curve.len();
            curve.extend(segment.iter().zip(shifts).map(|(s, shift)| CurvePoint { timestamp_us: s.timestamp_us, segment: s.segment, shift }));
            if settings.along_axis {
                let shifts: Vec<_> = curve[from..].iter().map(|p| p.shift).collect();
                let Some(support) = axial_support(segment, &times, &shifts, sigma, cancelled) else { return false };
                for (point, support) in curve[from..].iter_mut().zip(&support) { point.shift.z *= support; }
                axial.extend(support);
            }
        }
        self.curve = curve;
        self.layer_paths = layer_paths;
        self.effective_smoothness_s = median(&mut smoothness);
        self.axial_support = axial.iter().sum::<f64>() / axial.len().max(1) as f64;
        ::log::debug!("Translation stabilization: planned {} samples in {:.1} ms, smoothness {:.2} s", samples.len(), began.elapsed().as_secs_f64() * 1000.0, self.effective_smoothness_s);
        true
    }

    /// The motion (x right, y down) and expansion of the picture to take out at a moment of the video. Outside of the
    /// analyzed ranges the nearest end's
    fn shift_at(&self, timestamp_ms: f64) -> Vector3<f64> {
        let t = timestamp_ms * 1000.0;
        if !t.is_finite() || self.curve.is_empty() { return Vector3::zeros(); }
        let right = self.curve.partition_point(|p| p.timestamp_us as f64 <= t);
        if right == 0 { return self.curve[0].shift; }
        let a = &self.curve[right - 1];
        let Some(b) = self.curve.get(right) else { return a.shift };
        let f = (t - a.timestamp_us as f64) / (b.timestamp_us - a.timestamp_us) as f64;
        if a.segment != b.segment { return if f <= 0.5 { a.shift } else { b.shift }; }
        a.shift * (1.0 - f) + b.shift * f
    }

    /// The compensation of the frame at `timestamp_ms` (the middle of its readout), within the limits for a lens whose
    /// focal length is `focal_ratio` short sides of the frame. `None` when there's nothing to compensate
    pub fn at_frame(&self, timestamp_ms: f64, focal_ratio: f64) -> Option<FrameTranslation<'_>> {
        if !self.is_active() || !(focal_ratio.is_finite() && focal_ratio > 0.0) { return None; }
        let shift = self.shift_at(timestamp_ms);
        let limit = MAX_SHIFT / focal_ratio;
        let n = shift.xy().norm();
        let xy = if n > 0.0 { shift.xy() * (soft_limit(n, limit) / n) } else { Vector2::zeros() };
        let z = if self.settings.along_axis { shift.z.signum() * soft_limit(shift.z.abs(), MAX_AXIAL_SHIFT) } else { 0.0 };
        let t = timestamp_ms * 1000.0;
        let path = self.layer_paths[..self.layer_paths.partition_point(|s| s.first_ts_us as f64 - 1.0 <= t)].last()
            .filter(|s| t <= s.last_ts_us as f64 + 1.0)
            .map(|s| (s, s.eval(t)));
        Some(FrameTranslation { shift: xy, scale: 1.0 - z, path, delta_limit: limit * 0.5 })
    }

    /// The largest shift of any frame, as a share of the source frame's short side
    pub fn max_shift(&self) -> f64 {
        if !self.is_active() { return 0.0; }
        self.samples.iter().zip(&self.curve).filter_map(|(s, p)| {
            let ratio = s.focal_length_over_short_side as f64;
            self.at_frame(p.timestamp_us as f64 / 1000.0, ratio).map(|f| f.shift.norm() * ratio)
        }).fold(0.0, f64::max)
    }

    #[cfg(test)]
    pub(crate) fn with_curve(points: &[(i64, [f64; 3])]) -> Self {
        Self {
            version: VERSION, enabled: true, applies: true,
            samples: points.iter().map(|p| TranslationSample { timestamp_us: p.0, focal_length_over_short_side: 1.0, ..Default::default() }).collect(),
            curve: points.iter().map(|p| CurvePoint { timestamp_us: p.0, segment: 0, shift: Vector3::from(p.1) }).collect(),
            ..Default::default()
        }
    }
}

impl FrameTranslation<'_> {
    /// What a row read out at `row_time_ms` is shifted by, and the scale of the frame. The reference layer moved on
    /// between the rows, at whatever speed it did (its steady movement too): that part is the rows' own
    pub fn at_row(&self, row_time_ms: f64) -> (Vector2<f64>, f64) {
        let mut shift = self.shift;
        if let Some((path, at_frame)) = self.path {
            let delta = path.eval(row_time_ms * 1000.0) - at_frame;
            let n = delta.norm();
            if n.is_finite() && n > 0.0 { shift += delta * (soft_limit(n, self.delta_limit) / n); }
        }
        (shift, self.scale)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn sample(t: f64) -> TranslationSample {
        TranslationSample { timestamp_us: (t * 1e6).round() as i64, focal_length_over_short_side: 1.0, track_age_s: 100.0, weight: 1.0, far_beta: 1.0, auto_beta: 1.0, ..Default::default() }
    }
    /// Samples of a layer that's at `position` (x, y, log size) at each moment, at 30 fps
    fn moving(seconds: f64, position: impl Fn(f64) -> [f64; 3]) -> Vec<TranslationSample> {
        (0..=(seconds * 30.0) as usize).map(|i| {
            let t = i as f64 / 30.0;
            let (a, b) = (position(if i > 0 { t - 1.0 / 30.0 } else { t }), position(t));
            TranslationSample {
                layer_motion: [(b[0] - a[0]) as f32, (b[1] - a[1]) as f32],
                layer_scale_rate: (b[2] - a[2]) as f32, observed_scale_rate: Some((b[2] - a[2]) as f32),
                ..sample(t)
            }
        }).collect()
    }
    fn still(samples: &[TranslationSample]) -> Vec<PathPoint> { vec![PathPoint::default(); samples.len()] }
    fn planned(samples: Vec<TranslationSample>, settings: OpticalTranslationSettings) -> OpticalTranslation {
        let path = still(&samples);
        let mut t = OpticalTranslation::new(samples, settings);
        t.applies = true;
        assert!(t.plan(&path, &|| false));
        t
    }
    fn manual() -> OpticalTranslationSettings { OpticalTranslationSettings { auto: false, ..Default::default() } }
    fn walk(t: f64) -> [f64; 3] { [0.5 * t + 0.01 * (TAU * 3.0 * t).sin(), 0.008 * (TAU * 2.0 * t).sin(), 0.2 * t + 0.005 * (TAU * 2.5 * t).sin()] }

    #[test]
    fn shake_is_taken_out_on_all_three_axes_and_steady_movement_is_left_alone() {
        for settings in [manual(), Default::default()] {
            let t = planned(moving(10.0, walk), settings);
            for i in 90..210 {
                let s = i as f64 / 30.0;
                let got = t.shift_at(s * 1000.0);
                let want = [0.01 * (TAU * 3.0 * s).sin(), 0.008 * (TAU * 2.0 * s).sin(), 0.005 * (TAU * 2.5 * s).sin()];
                for k in 0..3 { assert!((got[k] - want[k]).abs() < 5e-4, "axis {k} at {s}: {} for {}", got[k], want[k]); }
            }
        }
    }

    #[test]
    fn the_rotation_the_smoothing_left_in_counts_as_movement_on_screen() {
        // Nothing but a slightly swinging output camera: its shake is compensated like the layer's, in the same direction
        let samples = moving(10.0, |_| [0.0; 3]);
        let angle = |s: &TranslationSample| 0.0004 * (TAU * 1.5 * s.timestamp_us as f64 / 1e6).sin();
        let path: Vec<_> = samples.iter().map(|s| PathPoint { output: Quat64::from_euler_angles(angle(s), 0.0, 0.0), ..Default::default() }).collect();
        let mut t = OpticalTranslation::new(samples.clone(), manual());
        t.applies = true;
        t.plan(&path, &|| false);
        for s in &samples[90..210] {
            // Pitching up by `a` moves the scene down by it
            assert!((t.shift_at(s.timestamp_us as f64 / 1000.0).y - angle(s)).abs() < 2e-5);
        }
    }

    /// A low smoothness leaves the turning in for a reason: the picture isn't held still against it
    #[test]
    fn a_lot_of_rotation_left_in_is_left_in() {
        let layer = |t: f64| [0.01 * (TAU * 2.0 * t).sin(), 0.0, 0.0];
        let swinging = |amount: f64, phase: f64, samples: &[TranslationSample]| -> Vec<PathPoint> {
            samples.iter().map(|s| PathPoint { output: Quat64::from_euler_angles(0.0, amount * (TAU * 2.0 * s.timestamp_us as f64 / 1e6 + phase).sin(), 0.0), ..Default::default() }).collect()
        };
        let x = |path: &dyn Fn(&[TranslationSample]) -> Vec<PathPoint>, ratio: f32, layer: &dyn Fn(f64) -> [f64; 3]| -> f64 {
            let samples: Vec<_> = moving(10.0, layer).into_iter().map(|s| TranslationSample { focal_length_over_short_side: ratio, ..s }).collect();
            let path = path(&samples);
            let mut t = OpticalTranslation::new(samples, manual());
            t.applies = true;
            t.plan(&path, &|| false);
            t.curve[60..240].iter().map(|p| p.shift.x.abs()).fold(0.0, f64::max)
        };
        let none = |_: f64| [0.0; 3];
        // Much turning on a wide lens: hardly shifted against. A little: all of it
        let much = x(&|s| swinging(0.05, 0.0, s), 0.9, &none);
        assert!(much < 0.004, "{much}");
        let little = x(&|s| swinging(0.0004, 0.0, s), 0.9, &none);
        assert!((little - 0.0004).abs() < 4e-5, "{little}");
        // ... and all of a slow one, however far: no one sees the edges stretch over seconds
        let slow = |s: &[TranslationSample]| s.iter().map(|s| PathPoint { output: Quat64::from_euler_angles(0.0, 0.01 * (TAU * 0.15 * s.timestamp_us as f64 / 1e6).sin(), 0.0), ..Default::default() }).collect::<Vec<_>>();
        let slowly = x(&slow, 0.9, &none);
        assert!(slowly > 0.003, "{slowly}");
        // A long lens stretches less, so more of it can be
        assert!(x(&|s| swinging(0.05, 0.0, s), 2.0, &none) * 2.0 > 1.2 * much * 0.9);
        // The movement itself still goes, with turning in no relation to it
        let moved = x(&|s| swinging(0.05, TAU / 4.0, s), 0.9, &layer);
        assert!(moved > 0.008 && moved < 0.014, "{moved}");
        // Turned against the movement, to keep the subject in place: taking the movement out would bring the turning out.
        // (Yawing left moves the scene to the right, so one against the other is the opposite sign of the layer's)
        let (with, against) = (x(&|s| swinging(0.05, 0.0, s), 0.9, &layer), x(&|s| swinging(-0.05, 0.0, s), 0.9, &layer));
        assert!(with.min(against) < 0.005 && with.max(against) > 0.009, "{with} {against}");
    }

    #[test]
    fn the_layers_motion_is_turned_to_the_outputs_axes() {
        // The camera lay on its side and the output is level: what moved sideways in the source moves vertically
        let samples = moving(10.0, |t| [0.01 * (TAU * 3.0 * t).sin(), 0.0, 0.0]);
        let path = vec![PathPoint { source_to_output: Quat64::from_euler_angles(0.0, 0.0, TAU / 4.0), ..Default::default() }; samples.len()];
        let mut t = OpticalTranslation::new(samples, manual());
        t.applies = true;
        t.plan(&path, &|| false);
        let got = t.shift_at(4100.0);
        let moved = 0.01 * (TAU * 3.0 * 4.1).sin();
        assert!(got.x.abs() < 1e-9 && (got.y + moved).abs() < 5e-4, "{got:?} for {moved}");
    }

    #[test]
    fn the_axial_compensation_needs_the_picture_to_agree_around_it() {
        let samples = moving(20.0, walk);
        let supported = planned(samples.clone(), Default::default());
        assert!(supported.axial_support() > 0.98, "{}", supported.axial_support());
        let off = planned(samples.clone(), OpticalTranslationSettings { along_axis: false, ..Default::default() });
        assert!(off.curve.iter().all(|p| p.shift.z == 0.0) && off.at_frame(5000.0, 1.0).unwrap().scale == 1.0);
        // Asking for it takes nothing from the rest
        assert!(supported.curve.iter().zip(&off.curve).all(|(a, b)| (a.shift.xy() - b.shift.xy()).norm() < 1e-6));
        let kept = |t: &OpticalTranslation, range: std::ops::Range<usize>| t.curve[range.clone()].iter().zip(&supported.curve[range]).map(|(a, b)| (a.shift.z - b.shift.z).abs()).fold(0.0, f64::max);

        // One pair it couldn't be told in changes little; a second of them switches it off there, and only there
        let mut one = samples.clone();
        one[300].observed_scale_rate = None;
        assert!(kept(&planned(one, Default::default()), 0..600) < 1.5e-3);
        let mut unseen = samples.clone();
        for s in &mut unseen[285..315] { s.observed_scale_rate = None; }
        let mut against = samples.clone();
        for s in &mut against[285..315] { s.observed_scale_rate = s.observed_scale_rate.map(|v| 0.4 / 30.0 - v); }
        for samples in [unseen, against] {
            let t = planned(samples, Default::default());
            assert!(t.curve[290..310].iter().all(|p| p.shift.z.abs() < 1e-4));
            assert!(kept(&t, 0..200) < 1e-3 && kept(&t, 400..600) < 1e-3);
            // Eased out of, not cut
            assert!(t.curve.windows(2).all(|w| (w[1].shift.z - w[0].shift.z).abs() < 4e-3));
        }
    }

    #[test]
    fn it_stays_within_its_limits() {
        for amplitude in [0.03, 0.3, 3.0] {
            let t = planned(moving(10.0, |t| [amplitude * (TAU * 2.0 * t).sin(), 0.0, amplitude * (TAU * 1.0 * t).sin()]), manual());
            assert!(t.max_shift() <= MAX_SHIFT + 1e-12);
            for i in 0..1000 {
                let frame = t.at_frame(i as f64 * 10.0, 2.0).unwrap();
                assert!(frame.shift.norm() * 2.0 <= MAX_SHIFT + 1e-12 && (frame.scale - 1.0).abs() <= MAX_AXIAL_SHIFT + 1e-12);
                let (row, _) = frame.at_row(i as f64 * 10.0 + 20.0);
                assert!((row - frame.shift).norm() * 2.0 <= MAX_SHIFT * 0.5 + 1e-12);
            }
        }
    }

    #[test]
    fn rows_follow_the_layers_movement_through_the_readout() {
        let t = planned(moving(10.0, |t| [0.3 * t, 0.0, 0.0]), manual());
        let frame = t.at_frame(5000.0, 1.0).unwrap();
        for dt in [-10.0, 0.0, 10.0] {
            let (shift, scale) = frame.at_row(5000.0 + dt);
            assert!((shift.x - 0.3 * dt / 1000.0).abs() < 1e-5 && shift.y.abs() < 1e-9 && scale == 1.0, "{dt}: {shift:?}");
        }
    }

    #[test]
    fn settings_choose_the_layer_and_the_smoothness() {
        let at = |t: &OpticalTranslation| t.shift_at(4100.0).x;
        let samples = moving(10.0, |t| [0.005 * (TAU * 3.0 * t).sin(), 0.0, 0.0]);
        let one = at(&planned(samples.clone(), manual()));
        assert!((at(&planned(samples.clone(), OpticalTranslationSettings { reference: 2.0, ..manual() })) / one - 2.0).abs() < 1e-3);
        assert_eq!(at(&planned(samples.clone(), OpticalTranslationSettings { reference: 0.0, ..manual() })), 0.0);
        // The analysis's own layer, whatever the manual values are
        let nearer: Vec<_> = samples.iter().map(|s| TranslationSample { auto_beta: 1.5, ..*s }).collect();
        assert!((at(&planned(nearer, OpticalTranslationSettings { reference: 0.0, ..Default::default() })) / one - 1.5).abs() < 3e-2);
        // Only as smooth as the tracks live long enough for
        let short: Vec<_> = samples.iter().map(|s| TranslationSample { track_age_s: 0.2, ..*s }).collect();
        assert!((planned(short, manual()).effective_smoothness_s() - 0.4).abs() < 1e-6);
        assert_eq!(planned(samples, manual()).effective_smoothness_s(), 1.0);
    }

    #[test]
    fn the_automatic_smoothness_is_the_strongest_that_fits_the_budget() {
        let times: Vec<f64> = (0..1500).map(|i| i as f64 / 25.0).collect();
        let positions: Vec<Vector3<f64>> = times.iter().map(|t| Vector3::new(0.2 * (TAU * 0.2 * t).sin() + 0.1 * t, 0.0, 0.0)).collect();
        let geometry = vec![planning::Geometry { world_to_camera: Matrix3::identity(), focal_ratio: 1.0 }; times.len()];
        let auto = |positions: &[Vector3<f64>], cap| auto_sigma(&times, &geometry, cap, &|sigma| high_pass(&times, positions, sigma, &|| false)).unwrap();
        let (sigma, over) = auto(&positions, 100.0);
        assert!(sigma > 0.3 && sigma < 0.8 && over <= AUTO_OVER_BUDGET_TIME, "{sigma} {over}");
        let scaled = |k: f64| positions.iter().map(|p| p * k).collect::<Vec<_>>();
        assert_eq!(auto(&scaled(0.01), 100.0).0, AUTO_SIGMA_MAX_S);
        assert_eq!(auto(&scaled(0.01), 2.5).0, 2.5);
        assert_eq!(auto(&scaled(1000.0), 100.0).0, AUTO_SIGMA_MIN_S);
    }

    #[test]
    fn segments_do_not_leak_into_each_other() {
        let mut samples = moving(10.0, walk);
        for s in &mut samples[150..] { s.segment = 1; }
        let (a, b) = (samples[..150].to_vec(), samples[150..].to_vec());
        let both = planned(samples, manual());
        let apart: Vec<_> = [a, b].into_iter().flat_map(|s| planned(s, manual()).curve).collect();
        for (x, y) in both.curve.iter().zip(&apart) { assert!((x.shift - y.shift).norm() < 1e-9); }
    }

    #[test]
    fn unusable_samples_and_degenerate_input_never_reach_the_picture() {
        let mut samples = moving(10.0, walk);
        samples[100].layer_motion = [f32::NAN, f32::INFINITY];
        samples[101].weight = f32::NAN;
        samples[102].far_beta = -1.0;
        let t = planned(samples, Default::default());
        assert!(t.curve.iter().all(|p| p.shift.iter().all(|v| v.is_finite())));
        for samples in [vec![], moving(0.0, walk), moving(0.04, walk), vec![TranslationSample::default(); 3]] {
            let t = planned(samples, Default::default());
            if let Some(f) = t.at_frame(0.0, 1.0) { assert!(f.at_row(5.0).0.iter().all(|v| v.is_finite())); }
        }
    }

    /// The kernel reads the source where the points' path says it lands, shifted, scaled and turned with the video, at every
    /// row of a rolling shutter; and an upside-down framebuffer gets the same picture
    #[test]
    fn the_render_and_the_points_path_agree() {
        use crate::stabilization::{ ComputeParams, FrameTransform, Stabilization, undistort_points_with_rolling_shutter };
        for (video_rotation, readout) in [(0.0, 0.0), (0.0, 20.0), (90.0, 20.0)] {
            let stab = crate::StabilizationManager::default();
            stab.init_from_video_data(1000.0, 25.0, 25, (1920, 1080));
            stab.set_output_size(1920, 1080);
            stab.lens.write().load_from_json_value(&serde_json::json!({
                "calib_dimension": { "w": 1920, "h": 1080 }, "distortion_model": "opencv_fisheye",
                "fisheye_params": { "camera_matrix": [[1400.0, 0.0, 950.0], [0.0, 1410.0, 545.0], [0.0, 0.0, 1.0]], "distortion_coeffs": [0.1, 0.02, 0.0, 0.0] }
            }));
            stab.params.write().frame_readout_time = readout;
            stab.params.write().video_rotation = video_rotation;
            {
                let mut gyro = stab.gyro.write();
                gyro.duration_ms = 1000.0;
                let turn = |k: f64| (0..=1000i64).map(|ms| (ms * 1000, Quat64::from_euler_angles(k * ms as f64 / 1000.0, -k * 0.5, k * 0.3))).collect::<super::super::TimeQuat>();
                gyro.quaternions = std::sync::Arc::new(turn(0.1));
                gyro.smoothed_quaternions = std::sync::Arc::new(turn(0.01));
                let mut t = OpticalTranslation::with_curve(&[(0, [0.01, -0.02, 0.01]), (1_000_000, [0.02, 0.01, -0.02])]);
                let times = vec![0.0, 1.0];
                t.layer_paths = vec![LayerPath { first_ts_us: 0, last_ts_us: 1_000_000, times_s: times.clone(),
                    coeffs_x: fit_not_a_knot_cubic_1d(&times, &[0.0, 0.2]).unwrap(), coeffs_y: fit_not_a_knot_cubic_1d(&times, &[0.0, -0.1]).unwrap() }];
                gyro.optical_translation = Some(std::sync::Arc::new(t));
            }
            let mut params = ComputeParams::from_manager(&stab);
            let (frame, ts) = (12, params.timestamp_at_frame(12));
            let source = [(960.0, 540.0), (300.0, 200.0), (1700.0, 900.0), (400.0, 1000.0)];
            let place = |params: &ComputeParams| undistort_points_with_rolling_shutter(&source, ts, Some(frame), params, 1.0, true, false);
            let placed = place(&params);
            let transform = FrameTransform::at_timestamp(&params, ts, frame);
            let mut kp = transform.kernel_params;
            (kp.width, kp.height, kp.output_width, kp.output_height) = (1920, 1080, 1920, 1080);
            (kp.source_rect, kp.source_bounds, kp.output_rect) = ([0, 0, 1920, 1080], [0, 0, 1920, 1080], [0, 0, 1920, 1080]);
            let (out_c, out_f) = (Vector2::new(960.0f32, 540.0), Vector2::new(kp.f[0] / kp.fov, kp.f[1] / kp.fov));
            for (from, to) in source.iter().zip(&placed) {
                let ray = Stabilization::output_ray(Vector2::new(to.0, to.1), &kp, &params.distortion_model, None, &out_c, &out_f).unwrap().0;
                let row = if readout > 0.0 { from.1 as usize } else { 0 };
                let read = Stabilization::rotate_and_distort(ray, row, &kp, &transform.matrices, &params.distortion_model, None, &[]).unwrap();
                assert!((read.0 - from.0).hypot(read.1 - from.1) < 0.05, "{video_rotation} {readout}: {from:?} -> {to:?} -> {read:?}");
            }
            // It does something, and only where it's asked to
            params.apply_optical_translation = false;
            let without = place(&params);
            assert!(placed.iter().zip(&without).all(|(a, b)| (a.0 - b.0).hypot(a.1 - b.1) > 5.0), "{placed:?} {without:?}");
            params.apply_optical_translation = true;
            params.framebuffer_inverted = true;
            let flipped = FrameTransform::at_timestamp(&params, ts, frame);
            if readout == 0.0 {
                let (a, b) = (transform.matrices[0], flipped.matrices[0]);
                for (i, sign) in [1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0].iter().enumerate() { assert!((a[i] - b[i] * sign).abs() < 1e-6, "{i}: {a:?} {b:?}"); }
            }
        }
    }

    #[test]
    fn a_project_keeps_the_measurement_and_a_cancelled_plan_changes_nothing() {
        let mut a = planned(moving(10.0, walk), manual());
        let text = crate::util::compress_to_base91_cbor(&a).unwrap();
        let mut b: OpticalTranslation = crate::util::decompress_from_base91_cbor(&text).unwrap();
        assert_eq!((a.samples.clone(), a.settings, a.version), (b.samples.clone(), b.settings, b.version));
        assert!(!b.applies && !b.is_active());
        b.applies = true;
        let path = still(&b.samples);
        b.plan(&path, &|| false);
        let before = a.shift_at(5000.0);
        assert_eq!(before, b.shift_at(5000.0));
        a.settings.reference = 2.0;
        assert!(!a.plan(&path, &|| true));
        assert_eq!(before, a.shift_at(5000.0));
    }
}
