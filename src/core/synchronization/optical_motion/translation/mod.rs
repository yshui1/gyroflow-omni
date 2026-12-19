// SPDX-License-Identifier: GPL-3.0-or-later
// Ported from the NiYien Gyroflow fork (github.com/NiYien/gyroflow, synchronization/optical_analysis), measured here
// from the kept tracks, against the corrected motion data

//! The shake of the camera's position, measured from the tracks of an analysis (`gyro_source::optical_translation`).
//!
//! With the rotation the motion data has between two frames taken out, what's left of a point's movement is the camera's
//! own times the point's inverse depth. `solver` finds both, the depths carried along the tracks from pair to pair. That
//! alone says nothing in pixels - its scale is arbitrary - so `layer` fits what the points in the picture did to a layer
//! of one depth: the motion and the expansion the compensation takes out. Points on things that move on their own are
//! left out of both (`moving`).
//!
//! It's measured after the optical correction, against the orientations with it, so what the correction took for a
//! rotation isn't compensated once more as a movement. Frames are compared about 25 times a second, however fast they were
//! recorded: closer ones show too little parallax

mod layer;
mod moving;
mod similarity;
mod solver;

use std::collections::HashMap;
use std::ops::ControlFlow;
use std::sync::Arc;
use nalgebra::Vector3;
use super::{ CHUNK, Derived, Measuring, Observation, OpticalMeasurements, Pair };
use crate::gyro_source::{ GyroSource, TranslationSample };
use crate::stabilization::FrameTransform;
use solver::{ PairPoint, TranslationSolver };

/// Time scale (Gaussian sigma) the automatic reference pools the dominant layer of neighbouring samples over
const DOMINANT_SIGMA_S: f64 = 1.0;
/// Its range, in multiples of the median inverse depth
const DOMINANT_RANGE: (f64, f64) = (0.02, 50.0);
/// How often frames are compared, per second
const PAIRS_PER_SECOND: f64 = 25.0;

#[derive(Default)]
pub struct TranslationMeasurements {
    pub samples: Vec<TranslationSample>,
    pub pairs: usize,
    pub measured_pairs: usize,
}

/// Measures the translation from the tracks `m` kept (but the ones taken out), against the orientations of `gyro`: the
/// ones the render uses. "Cancelled" once `cancelled`
pub fn measure(m: &OpticalMeasurements, gyro: GyroSource, cancelled: impl Fn() -> bool) -> Result<TranslationMeasurements, String> {
    if gyro.quaternions.len() < 2 { return Err("No motion data".into()); }
    let mut setup = m.tracks.setup.clone();
    setup.params.gyro = Arc::new(parking_lot::RwLock::new(gyro));
    setup.from_video = false;
    let step = (setup.params.scaled_fps / PAIRS_PER_SECOND).round().max(1.0) as usize;
    let mut state = State { measuring: Measuring::new(setup, m.excluded.clone()), ..Default::default() };

    let (mut run, mut pairs): (Vec<Pair>, Vec<Pair>) = (Vec::new(), Vec::new());
    let mut seq = 0;
    let mut stopped = false;
    m.tracks.for_each_pair(|pair| {
        if run.last().is_some_and(|l: &Pair| l.b.index != pair.a.index) { run.clear(); }
        run.push(pair);
        if run.len() == step {
            pairs.push(joined(std::mem::take(&mut run), seq));
            seq += 1;
        }
        if pairs.len() >= CHUNK { stopped = !state.measure(&std::mem::take(&mut pairs), &cancelled); }
        if stopped { ControlFlow::Break(()) } else { ControlFlow::Continue(()) }
    });
    if stopped || !state.measure(&pairs, &cancelled) { return Err("Cancelled".into()); }
    Ok(state.finish(seq))
}

/// One pair of the first and the last frame of a run of pairs, with the tracks that are in all of them
fn joined(mut run: Vec<Pair>, seq: usize) -> Pair {
    let Some(last) = run.pop() else { unreachable!("a run has at least a pair") };
    if run.is_empty() { return Pair { seq, ..last }; }
    let first = run.swap_remove(0);
    let from: HashMap<u32, [f32; 2]> = first.obs.iter().map(|o| (o.id, o.a)).collect();
    let obs = last.obs.iter().filter_map(|o| from.get(&o.id).map(|a| Observation { id: o.id, a: *a, b: o.b })).collect();
    Pair { seq, a: first.a, b: last.b, obs }
}

#[derive(Default)]
struct State {
    measuring: Measuring,
    solver: TranslationSolver,
    moving: moving::MovingPoints,
    segment: u32,
    depth_segment: u32,
    samples: Vec<TranslationSample>,
    /// Of each sample: the median inverse depth its units are of, and the dominant layer's gain, see `layer::LayerMotion`
    median_depths: Vec<f64>,
    dominant: Vec<[f64; 2]>,
}

impl State {
    /// The next pairs; false when cancelled
    fn measure(&mut self, pairs: &[Pair], cancelled: &dyn Fn() -> bool) -> bool {
        if cancelled() { return false; }
        if pairs.is_empty() { return true; }
        let derived = self.measuring.derive(pairs);
        let params = &self.measuring.setup.params.clone();
        let focal_px = self.measuring.setup.focal_px.max(1.0);
        let Some(moving) = self.moving.find(params, pairs, &derived, focal_px, cancelled) else { return false };
        let mut points: HashMap<usize, Vec<&Derived>> = HashMap::new();
        for d in &derived { points.entry(d.seq).or_default().push(d); }

        for pair in pairs {
            if cancelled() { return false; }
            let points: Vec<PairPoint> = points.remove(&pair.seq).unwrap_or_default().into_iter()
                .filter(|d| !moving.contains(&(pair.b.index, d.id)))
                .map(|d| PairPoint { id: d.id, p: d.p, r: d.r })
                .collect();
            let start_us = (pair.a.mid_ms * 1000.0).round() as i64;
            // The start, or another range or part of the video: nothing carries over
            if self.samples.last().is_none_or(|s| s.timestamp_us != start_us) {
                if !self.samples.is_empty() { self.segment += 1; }
                self.solver.reset();
                self.push(TranslationSample { timestamp_us: start_us, frame: pair.a.index as u32, focal_length_over_short_side: focal_ratio(params, pair.a.index, pair.a.timestamp_ms), ..Default::default() }, Default::default());
            }
            let result = self.solver.step(&points, 1.0 / focal_px, pair.b.mid_ms / 1000.0);
            if result.new_segment { self.depth_segment += 1; }
            let centre = [(params.width as f32 / 2.0, params.height as f32 / 2.0)];
            let transform = FrameTransform::at_timestamp_for_points(params, &centre, pair.b.timestamp_ms, Some(pair.b.index), true);
            let layer = layer::fit(&points, &result, &(transform.2 * transform.3[0]), (params.output_width, params.output_height));
            self.push(TranslationSample {
                timestamp_us: (pair.b.mid_ms * 1000.0).round() as i64,
                frame: pair.b.index as u32,
                track_age_s: result.track_age_s as f32,
                focal_length_over_short_side: focal_ratio(params, pair.b.index, pair.b.timestamp_ms),
                observed_scale_rate: layer::observed_scale(&points, focal_px),
                ..Default::default()
            }, layer);
        }
        true
    }

    fn push(&mut self, sample: TranslationSample, layer: layer::LayerMotion) {
        self.samples.push(TranslationSample {
            segment: self.segment,
            depth_segment: self.depth_segment,
            layer_motion: [layer.motion.x as f32, layer.motion.y as f32],
            layer_scale_rate: layer.scale_rate as f32,
            far_beta: layer.far_beta as f32,
            weight: layer.weight as f32,
            ..sample
        });
        self.median_depths.push(layer.median_inv_depth);
        self.dominant.push(layer.dominant);
    }

    fn finish(self, pairs: usize) -> TranslationMeasurements {
        let Self { mut samples, median_depths, mut dominant, .. } = self;
        // One constant unit of depth per solve, its typical median: a changing distribution of what's in the picture must
        // not rescale each frame's motion
        let mut start = 0;
        while start < samples.len() {
            let key = (samples[start].segment, samples[start].depth_segment);
            let end = start + samples[start..].iter().take_while(|s| (s.segment, s.depth_segment) == key).count();
            let (mut sum, mut weight) = (0.0, 0.0);
            for i in start..end {
                if median_depths[i].is_finite() && median_depths[i] > 0.0 && samples[i].weight > 0.0 {
                    let duration = if end - start == 1 { 1.0 } else { (samples[(i + 1).min(end - 1)].timestamp_us - samples[i.saturating_sub(1).max(start)].timestamp_us) as f64 };
                    let w = duration * samples[i].weight as f64;
                    sum += w * median_depths[i].ln();
                    weight += w;
                }
            }
            if weight > 0.0 {
                let unit = (sum / weight).exp();
                for (s, d) in samples[start..end].iter_mut().zip(&mut dominant[start..end]) {
                    for v in &mut s.layer_motion { *v = (*v as f64 * unit) as f32; }
                    s.layer_scale_rate = (s.layer_scale_rate as f64 * unit) as f32;
                    s.far_beta = (s.far_beta as f64 / unit) as f32;
                    *d = [d[0] * unit, d[1] * unit * unit];
                }
            }
            start = end;
        }
        // Each sample's automatic layer: the dominant one of the samples around it, pooled, so a stretch of video decides
        let pooled: Vec<f32> = (0..samples.len()).map(|i| {
            let (mut numerator, mut denominator) = (0.0, 0.0);
            let mut add = |j: usize| -> bool {
                let (a, b) = (&samples[j], &samples[i]);
                let dt = (a.timestamp_us - b.timestamp_us) as f64 / 1e6;
                if (a.segment, a.depth_segment) != (b.segment, b.depth_segment) || dt.abs() > 3.0 * DOMINANT_SIGMA_S { return false; }
                let [n, d] = dominant[j];
                if n.is_finite() && d.is_finite() && d > 0.0 {
                    let w = (-0.5 * (dt / DOMINANT_SIGMA_S).powi(2)).exp() * a.weight as f64;
                    numerator += w * n;
                    denominator += w * d;
                }
                true
            };
            add(i);
            for j in (0..i).rev() { if !add(j) { break; } }
            for j in i + 1..samples.len() { if !add(j) { break; } }
            if denominator > 0.0 { (numerator / denominator).clamp(DOMINANT_RANGE.0, DOMINANT_RANGE.1) as f32 } else { 0.0 }
        }).collect();
        for (s, beta) in samples.iter_mut().zip(pooled) { s.auto_beta = beta; }
        TranslationMeasurements { measured_pairs: samples.iter().filter(|s| s.weight > 0.0).count(), pairs, samples }
    }
}

fn focal_ratio(params: &crate::stabilization::ComputeParams, frame: usize, timestamp_ms: f64) -> f32 {
    let (mut camera_matrix, _, _, sh, sv, ..) = FrameTransform::get_lens_data_at_timestamp(params, timestamp_ms, false);
    FrameTransform::effective_camera_matrix(params, frame, &mut camera_matrix);
    FrameTransform::focal_over_short_side(params, &camera_matrix, (sh, sv)) as f32
}

/// A position in the normalized image plane (x right, y down) of a ray in the quaternions' axes
fn plane(ray: Vector3<f64>) -> Option<nalgebra::Vector2<f64>> {
    (ray.iter().all(|v| v.is_finite()) && ray.z < -1e-9).then(|| nalgebra::Vector2::new(-ray.x / ray.z, ray.y / ray.z))
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::{ Frame, Setup, TracksBuilder, frame_timing, measurement_params };
    use crate::{ StabilizationManager, gyro_source::{ OpticalTranslation, OpticalTranslationSettings, Quat64, TimeQuat } };
    use std::f64::consts::TAU;

    const F: f64 = 500.0;
    const SIZE: (u32, u32) = (960, 540);

    /// Deterministic noise in [-1, 1]
    struct Random(u64);
    impl Random {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.0
        }
    }

    struct Scene {
        fps: f64,
        seconds: f64,
        depths: &'static [f64],
        /// Share of the points on something that moves on its own
        moving: f64,
        readout_ms: f64,
    }
    impl Default for Scene {
        fn default() -> Self { Self { fps: 30.0, seconds: 5.0, depths: &[5.0], moving: 0.0, readout_ms: 0.0 } }
    }
    /// Where the camera is (quaternion axes: x right, y up, z back) and how it's turned
    fn position(t: f64) -> Vector3<f64> {
        Vector3::new(0.1 * t + 0.03 * (TAU * 2.1 * t).sin(), 0.04 * (TAU * 1.7 * t).sin(), -0.12 * t + 0.05 * (TAU * 1.3 * t).sin())
    }
    fn orientation(t: f64) -> Quat64 {
        Quat64::from_euler_angles(0.02 * (TAU * 1.1 * t).sin(), 0.03 * (TAU * 0.7 * t).sin(), 0.01 * (TAU * 1.9 * t).sin())
    }

    impl Scene {
        fn manager(&self) -> StabilizationManager {
            let stab = StabilizationManager::default();
            let frames = (self.seconds * self.fps) as usize;
            stab.init_from_video_data(self.seconds * 1000.0, self.fps, frames, (1920, 1080));
            stab.set_output_size(1920, 1080);
            stab.lens.write().load_from_json_value(&serde_json::json!({
                "calib_dimension": { "w": 1920, "h": 1080 }, "distortion_model": "opencv_standard",
                "fisheye_params": { "camera_matrix": [[F * 2.0, 0.0, 960.0], [0.0, F * 2.0, 540.0], [0.0, 0.0, 1.0]], "distortion_coeffs": [0.0, 0.0, 0.0, 0.0] }
            }));
            stab.params.write().frame_readout_time = self.readout_ms;
            let mut gyro = stab.gyro.write();
            gyro.duration_ms = self.seconds * 1000.0;
            let quats: TimeQuat = (0..=(self.seconds * 1000.0) as i64).map(|ms| (ms * 1000, orientation(ms as f64 / 1000.0))).collect();
            gyro.file_metadata = crate::gyro_source::FileMetadata { quaternions: quats.clone(), ..Default::default() }.into();
            gyro.quaternions = Arc::new(quats);
            drop(gyro);
            stab
        }
        /// The tracks of an analysis that followed the scene's points perfectly, but for a little noise
        fn analyzed(&self, stab: &StabilizationManager) -> OpticalMeasurements {
            let params = measurement_params(stab);
            let frames = (self.seconds * self.fps) as usize;
            let mut random = Random(7);
            let count = 600;
            let world: Vec<Vector3<f64>> = (0..count).map(|i| {
                let depth = self.depths[i % self.depths.len()];
                // Wide and deep enough that the moving camera always has some in front of it
                Vector3::new(random.next() * depth * 1.05, random.next() * depth * 0.58, -depth)
            }).collect();
            let timing: Vec<Frame> = (0..frames).map(|i| frame_timing(&params, i, params.timestamp_at_frame(i as i32), SIZE.1)).collect();
            let moving = (count as f64 * self.moving) as usize;
            // Independent of the solver's equations: the world projected at the time of each point's own row
            let seen: Vec<Vec<Option<[f32; 2]>>> = timing.iter().map(|frame| (0..count).map(|i| {
                let mut v = SIZE.1 as f64 / 2.0;
                let mut u = 0.0;
                for _ in 0..3 {
                    let t = (frame.start_ms + frame.per_px_ms * v) / 1000.0;
                    let mut point = world[i];
                    if i < moving { point = Vector3::new(position(t).x + 0.6 * (TAU * 0.4 * t).sin() + (i % 20) as f64 * 0.03 - 0.3, 0.4 * (TAU * 0.9 * t).cos() + (i / 20) as f64 * 0.03 - 0.1, position(t).z - 3.0); }
                    let d = orientation(t).inverse() * (point - position(t));
                    if d.z > -0.2 { return None; }
                    (u, v) = (SIZE.0 as f64 / 2.0 - F * d.x / d.z, SIZE.1 as f64 / 2.0 + F * d.y / d.z);
                }
                (u > 2.0 && v > 2.0 && u < SIZE.0 as f64 - 2.0 && v < SIZE.1 as f64 - 2.0)
                    .then(|| [(u + 0.02 * random.next()) as f32, (v + 0.02 * random.next()) as f32])
            }).collect()).collect();
            let mut tracks = TracksBuilder::default();
            // A track that was lost is another one when it's found again
            let mut ids: Vec<u32> = (0..count as u32).collect();
            let mut next = count as u32;
            for f in 1..frames {
                let mut obs = Vec::new();
                for i in 0..count {
                    match (seen[f - 1][i], seen[f][i]) {
                        (Some(a), Some(b)) => obs.push(Observation { id: ids[i], a, b }),
                        (Some(_), None) => { ids[i] = next; next += 1; },
                        _ => { }
                    }
                }
                obs.sort_by_key(|o| o.id);
                tracks.push(timing[f - 1], timing[f], obs, SIZE);
            }
            OpticalMeasurements {
                tracks: Arc::new(tracks.finish(Setup { params, horizontal_readout: false, track_size: SIZE, focal_px: F, from_video: false })),
                ..Default::default()
            }
        }
        fn measured(&self) -> TranslationMeasurements {
            let stab = self.manager();
            let gyro = stab.gyro.read().clone();
            measure(&self.analyzed(&stab), gyro, || false).unwrap()
        }
    }
    fn correlation(a: &[f64], b: &[f64]) -> (f64, f64) {
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let (ma, mb) = (mean(a), mean(b));
        let (mut ab, mut aa, mut bb) = (0.0, 0.0, 0.0);
        for (x, y) in a.iter().zip(b) { ab += (x - ma) * (y - mb); aa += (x - ma).powi(2); bb += (y - mb).powi(2); }
        (ab / (aa * bb).sqrt(), ab / bb)
    }
    /// The layer's motion of every pair against what it really was at `depth`: correlation and gain, for x, y and expansion
    fn against_truth(m: &TranslationMeasurements, depth: f64) -> [(f64, f64); 3] {
        let from = m.samples.len() / 8;
        std::array::from_fn(|axis| {
            let (mut got, mut want) = (Vec::new(), Vec::new());
            for s in m.samples.windows(2).skip(from) {
                let (a, b) = (s[0].timestamp_us as f64 / 1e6, s[1].timestamp_us as f64 / 1e6);
                let distance = depth + position((a + b) / 2.0).z;
                let moved = orientation(b).inverse() * (position(b) - position(a)) / distance;
                let beta = s[1].auto_beta as f64;
                // The scene moves against the camera, and grows as the camera nears it
                got.push([s[1].layer_motion[0] as f64, s[1].layer_motion[1] as f64, s[1].layer_scale_rate as f64][axis] * beta);
                want.push([-moved.x, moved.y, -moved.z][axis]);
            }
            correlation(&got, &want)
        })
    }

    #[test]
    fn a_layer_is_measured_as_it_moved_on_all_three_axes() {
        for scene in [Scene::default(), Scene { readout_ms: 15.0, ..Default::default() }, Scene { fps: 100.0, ..Default::default() }] {
            let m = scene.measured();
            eprintln!("{} of {} pairs measured", m.measured_pairs, m.pairs);
            // About 25 a second whatever the frame rate
            let rate = m.pairs as f64 / scene.seconds;
            assert!(rate > 20.0 && rate < 36.0, "{rate}");
            let axes = against_truth(&m, 5.0);
            eprintln!("fps {} readout {}: correlation, gain {axes:.3?}", scene.fps, scene.readout_ms);
            for (c, gain) in axes { assert!(c > 0.98 && (gain - 1.0).abs() < 0.08, "{axes:?}"); }
        }
    }

    #[test]
    fn something_moving_on_its_own_is_not_taken_for_the_camera() {
        let axes = against_truth(&Scene { moving: 0.25, ..Default::default() }.measured(), 5.0);
        eprintln!("a quarter of the points moving: {axes:.3?}");
        for (c, gain) in axes { assert!(c > 0.95 && (gain - 1.0).abs() < 0.15, "{axes:?}"); }
    }

    #[test]
    fn every_range_is_a_segment_of_its_own() {
        let scene = Scene { seconds: 4.0, ..Default::default() };
        let stab = scene.manager();
        let m = scene.analyzed(&stab);
        // The tracks with the frames 50 to 60 missing
        let mut cut = TracksBuilder::default();
        m.tracks.for_each_pair(|p| { if !(50..60).contains(&p.a.index) { cut.push(p.a, p.b, p.obs, SIZE); } ControlFlow::Continue(()) });
        let cut = OpticalMeasurements { tracks: Arc::new(cut.finish(m.tracks.setup.clone())), ..Default::default() };
        let gyro = stab.gyro.read().clone();
        let got = measure(&cut, gyro.clone(), || false).unwrap();
        assert_eq!(got.samples.iter().map(|s| s.segment).max(), Some(1));
        assert!(got.samples.windows(2).all(|w| w[0].timestamp_us < w[1].timestamp_us));
        assert_eq!(measure(&cut, gyro, || true).err().as_deref(), Some("Cancelled"));
    }

    #[test]
    fn the_compensation_takes_most_of_the_shake_out_of_the_picture() {
        let scene = Scene::default();
        let stab = scene.manager();
        let m = scene.analyzed(&stab);
        let gyro = stab.gyro.read().clone();
        let measured = measure(&m, gyro, || false).unwrap();
        let quats_checksum = super::super::optical_correction::checksum(&stab.gyro.read().quaternions);
        let context_checksum = super::super::context_checksum(&measurement_params(&stab));
        stab.smoothing.write().set_current(2);
        // How far each frame's points are off their own smooth path in the stabilized picture, px
        let shake = || -> (f64, f64) {
            stab.recompute_blocking();
            let params = crate::stabilization::ComputeParams::from_manager(&stab);
            let mut paths: HashMap<u32, Vec<(f64, f64)>> = HashMap::new();
            m.tracks.for_each_pair(|p| {
                let pts: Vec<(f32, f32)> = p.obs.iter().map(|o| (o.b[0] / SIZE.0 as f32, o.b[1] / SIZE.1 as f32)).collect();
                for (o, at) in p.obs.iter().zip(super::super::to_output(&params, p.b.index, &pts)) {
                    if let Some(at) = at { paths.entry(o.id).or_default().push((at.0 as f64 * 1920.0, at.1 as f64 * 1080.0)); }
                }
                ControlFlow::Continue(())
            });
            let (mut x, mut y, mut n) = (0.0, 0.0, 0.0);
            for path in paths.values().filter(|p| p.len() > 40) {
                for w in path.windows(31) {
                    let mean = w.iter().fold((0.0, 0.0), |s, p| (s.0 + p.0 / 31.0, s.1 + p.1 / 31.0));
                    x += (w[15].0 - mean.0).powi(2); y += (w[15].1 - mean.1).powi(2); n += 1.0;
                }
            }
            ((x / n).sqrt(), (y / n).sqrt())
        };
        let before = shake();
        let mut t = OpticalTranslation::new(measured.samples, OpticalTranslationSettings::default());
        (t.quats_checksum, t.context_checksum) = (quats_checksum, context_checksum);
        stab.set_optical_translation(Some(t));
        let after = shake();
        eprintln!("shake on screen, px rms: {before:.2?} -> {after:.2?}");
        assert!(after.0 < before.0 * 0.35 && after.1 < before.1 * 0.35, "{before:?} -> {after:?}");
        // Measured on other motion data: not applied
        stab.gyro.write().set_offset(0, 30.0);
        stab.recompute_blocking();
        assert!(!stab.gyro.read().optical_translation.as_ref().unwrap().is_active());
    }
}
