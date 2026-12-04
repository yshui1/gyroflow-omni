// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright © 2026 Adrian <adrian.eddy at gmail>

//! A generic lens profile: a lens nobody calibrated, sized from its focal length and the width of the sensor area the
//! clip records, spherical or anamorphic.
//!
//! An anamorphic lens's quoted focal length is the one of its spherical axis; across the squeeze axis it images the
//! field of a lens `squeeze` times shorter. The profile is laid out like one Gyroflow calibrated on an anamorphic clip
//! (`squeezed_layout`): on the de-squeezed frame, `calib_dimension` the recorded size times `input_*_stretch`, with
//! `fx = fy`. The core scales it to the recorded frame by `width / calib_width * stretch`: in the de-squeezed frame
//! where the app renders with the stretch, the recorded pixels where a host de-squeezes after the effect (stretch 1).
//!
//! Both axes are the recorded sensor's, before the video rotation:
//! - [`SqueezeDirection::Horizontal`]: the anamorphic lens upright on an upright camera (the usual case), or turned with a
//!   camera on its side, which gives a portrait frame with vertical flares.
//! - [`SqueezeDirection::Vertical`]: a lens that squeezes vertically on an upright camera (vertical anamorphic), or a
//!   Vertiscope setup: the camera turned 90° for a portrait frame and the lens turned back on its mount, so its squeeze
//!   stays horizontal in the scene. Either way the sensor sees a vertical squeeze; the video rotation turns the frame.

use serde::{ Deserialize, Serialize };
use crate::lens_profile::{ CameraParams, Dimensions, LensProfile };

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SqueezeDirection {
    /// Along the recorded sensor's width
    #[default]
    Horizontal,
    /// Along the recorded sensor's height (vertical anamorphic, Vertiscope)
    Vertical,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GenericLens {
    /// The lens's focal length in mm; of the spherical axis for an anamorphic lens
    pub focal_mm: f64,
    /// The width of the sensor area the clip records, in mm
    pub sensor_width_mm: f64,
    /// The corner distortion against an ideal lens (a fraction, negative = barrel), `None` = typical for the focal length
    pub corner: Option<f64>,
    /// The anamorphic squeeze, 1 for a spherical lens
    pub squeeze: f64,
    pub direction: SqueezeDirection,
}

impl Default for GenericLens {
    fn default() -> Self {
        Self { focal_mm: 50.0, sensor_width_mm: 36.0, corner: None, squeeze: 1.0, direction: SqueezeDirection::Horizontal }
    }
}

impl GenericLens {
    /// The squeeze, 1 when it's not a valid one (below 1, not finite)
    pub fn valid_squeeze(&self) -> f64 {
        if self.squeeze.is_finite() && self.squeeze >= 1.0 { self.squeeze } else { 1.0 }
    }

    pub fn is_anamorphic(&self) -> bool { self.valid_squeeze() > 1.0 + 1e-6 }

    /// The de-squeeze of the recorded frame (horizontal, vertical): the profile's `input_horizontal_stretch` and
    /// `input_vertical_stretch`
    pub fn stretch(&self) -> (f64, f64) {
        let s = self.valid_squeeze();
        match self.direction {
            SqueezeDirection::Horizontal => (s, 1.0),
            SqueezeDirection::Vertical   => (1.0, s),
        }
    }

    /// The focal length in recorded pixels (fx, fy) for a recording `width` pixels wide: the spherical axis's from the
    /// pixel pitch, the squeeze axis's `squeeze` times shorter
    pub fn focal_px(&self, width: usize) -> (f64, f64) {
        let f = width as f64 * self.focal_mm / self.sensor_width_mm;
        let (sx, sy) = self.stretch();
        (f / sx, f / sy)
    }

    /// The profile for a recording `width` x `height`: an ideal rectilinear lens in Gyroflow's (OpenCV fisheye) model,
    /// with the barrel of `rectilinear_coeffs`
    pub fn profile(&self, width: usize, height: usize) -> LensProfile {
        let (w, h) = (width as f64, height as f64);
        let (fx, fy) = self.focal_px(width);
        let (sx, sy) = self.stretch();
        // The corner's angle off the axis, in the de-squeezed frame the distortion is radial in
        let tan_corner = (w / 2.0 / fx).hypot(h / 2.0 / fy);
        let barrel = self.corner.unwrap_or_else(|| typical_barrel(self.focal_mm));
        let (calib_dimension, camera_matrix) = squeezed_layout(width, height, (fx * sx, fy * sy), (sx, sy));

        let mut profile = LensProfile::default();
        profile.lens_model = if self.is_anamorphic() {
            format!("Generic anamorphic {} mm {}x {}", self.focal_mm, round2(self.valid_squeeze()),
                match self.direction { SqueezeDirection::Horizontal => "horizontal", SqueezeDirection::Vertical => "vertical" })
        } else {
            format!("Generic profile {} mm", self.focal_mm)
        };
        profile.note = format!("Uncalibrated: {:.2} mm sensor width, {}", self.sensor_width_mm,
            self.corner.map_or("typical distortion".to_owned(), |c| format!("corner distortion {:+.1} %", c * 100.0)));
        profile.calib_dimension = calib_dimension.clone();
        profile.orig_dimension = calib_dimension;
        profile.input_horizontal_stretch = sx;
        profile.input_vertical_stretch = sy;
        profile.focal_length = Some(self.focal_mm);
        profile.fisheye_params = CameraParams {
            camera_matrix,
            distortion_coeffs: rectilinear_coeffs(tan_corner, barrel).to_vec(),
            ..Default::default()
        };
        profile.init();
        profile.finalize();
        profile
    }
}

fn round2(v: f64) -> f64 { (v * 100.0).round() / 100.0 }

/// The 35 mm equivalent of a focal length of `focal_px` pixels on a recording `width` x `height`: the diagonal field of
/// view of a 36x24 mm frame
pub fn equivalent_35mm(focal_px: f64, width: usize, height: usize) -> f64 {
    focal_px * (36.0f64).hypot(24.0) / (width as f64).hypot(height as f64).max(1.0)
}

/// The focal length the clip's lens metadata starts with: in millimetres, and in pixels of a recording `width` wide
/// where the metadata has them or the sensor's pixel pitch and capture area (Sony) to work them out
pub fn metadata_start_focal(md: &crate::gyro_source::FileMetadata, width: usize) -> Option<(f64, Option<f64>)> {
    let val = md.lens_params.values().find(|v| v.valid_focal_length().is_some())?;
    let mm = val.valid_focal_length()? as f64;
    let px = val.valid_pixel_focal_length().map(|f| f.0 as f64).or_else(|| {
        let (pp, crop) = (val.pixel_pitch?, val.capture_area_size?);
        if pp.0 == 0 || crop.0 <= 0.0 { return None; }
        Some(mm / ((pp.0 as f64 / 1_000_000.0) * crop.0 as f64) * width as f64)
    }).filter(|f| f.is_finite() && *f > 0.0);
    Some((mm, px))
}

/// The calibration size and camera matrix of a lens of focal length `focal_px` (fx, fy: in the de-squeezed frame, in
/// recorded pixels times the stretch) on a recording `width` x `height` de-squeezed by `stretch`, laid out like a
/// calibration on the de-squeezed frame. Its size is rounded to whole pixels; the focal lengths are scaled with it, so
/// the core's `width / calib_width * stretch` gives back `focal_px` exactly, and the centre is the calibration's
pub fn squeezed_layout(width: usize, height: usize, focal_px: (f64, f64), stretch: (f64, f64)) -> (Dimensions, Vec<[f64; 3]>) {
    let (w, h) = (width as f64 * stretch.0, height as f64 * stretch.1);
    let calib = Dimensions { w: (w.round() as usize).max(1), h: (h.round() as usize).max(1) };
    let (rx, ry) = (calib.w as f64 / w, calib.h as f64 / h);
    let matrix = vec![[focal_px.0 * rx, 0.0, calib.w as f64 / 2.0], [0.0, focal_px.1 * ry, calib.h as f64 / 2.0], [0.0, 0.0, 1.0]];
    (calib, matrix)
}

/// The camera matrix's focal lengths (fx, fy) the core uses for a recording `width` x `height` with `profile`, with
/// its stretch applied (the app) or not (a host that de-squeezes after the effect), as `FrameTransform` scales them
pub fn effective_focal_px(profile: &LensProfile, width: usize, height: usize, apply_stretch: bool) -> (f64, f64) {
    let m = &profile.fisheye_params.camera_matrix;
    let (sx, sy) = if apply_stretch { (profile.input_horizontal_stretch, profile.input_vertical_stretch) } else { (1.0, 1.0) };
    (m[0][0] * width as f64 / profile.calib_dimension.w as f64 * sx,
     m[1][1] * height as f64 / profile.calib_dimension.h as f64 * sy)
}

/// The corner distortion typical of a rectilinear lens of `focal_mm`, a fraction against the ideal lens at the corner:
/// the median of 111 SIGMA fp profiles in Gyroflow's lens database (2026-10-07). Under 15 mm -1.8 %, 15-24 mm -3.0 %,
/// 24-35 mm -3.3 %, 35-60 mm -1.1 %, from 60 mm -0.2 % (the spread under 24 mm is wide: a calibrated profile does better)
pub fn typical_barrel(focal_mm: f64) -> f64 {
    match focal_mm {
        f if f < 15.0 => -0.018,
        f if f < 24.0 => -0.030,
        f if f < 35.0 => -0.033,
        f if f < 60.0 => -0.011,
        _ => -0.002,
    }
}

/// The OpenCV fisheye coefficients of a rectilinear lens whose corner, at `tan_corner` (the tangent of its angle off
/// the axis), lands `barrel` (a fraction) off where an ideal lens puts it
pub fn rectilinear_coeffs(tan_corner: f64, barrel: f64) -> [f64; 4] {
    // tan(θ) = θ (1 + θ²/3 + 2θ⁴/15 + 17θ⁶/315 + 62θ⁸/2835 ...)
    let mut k = [1.0 / 3.0, 2.0 / 15.0, 17.0 / 315.0, 62.0 / 2835.0];
    let t = tan_corner.atan();
    if !(t.is_finite() && t > 0.0) { return k; }
    let ideal = t * (1.0 + k[0] * t.powi(2) + k[1] * t.powi(4) + k[2] * t.powi(6) + k[3] * t.powi(8));
    k[0] += barrel * ideal / t.powi(3);
    k
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Image radius in normalized coordinates of a ray `theta` off the axis, in the OpenCV fisheye model
    fn radius(k: &[f64], theta: f64) -> f64 {
        let t2 = theta * theta;
        theta * (1.0 + k[0] * t2 + k[1] * t2 * t2 + k[2] * t2.powi(3) + k[3] * t2.powi(4))
    }

    #[test]
    fn spherical_is_isotropic() {
        let lens = GenericLens { focal_mm: 80.0, corner: Some(0.0), ..Default::default() };
        let p = lens.profile(3840, 2160);
        let m = &p.fisheye_params.camera_matrix;
        assert!((m[0][0] - 3840.0 * 80.0 / 36.0).abs() < 1e-9);
        assert_eq!(m[0][0], m[1][1]);
        assert_eq!((p.input_horizontal_stretch, p.input_vertical_stretch), (1.0, 1.0));
        // No corner distortion: the corner where tan(θ) puts it
        let tan_corner = (1920.0f64).hypot(1080.0) / m[0][0];
        assert!((radius(&p.fisheye_params.distortion_coeffs, tan_corner.atan()) - tan_corner).abs() < 1e-5, "the tangent series to four terms");
    }

    #[test]
    fn horizontal_squeeze_shortens_fx() {
        let lens = GenericLens { focal_mm: 50.0, squeeze: 1.5, direction: SqueezeDirection::Horizontal, ..Default::default() };
        let p = lens.profile(5760, 3840);
        let f = 5760.0 * 50.0 / 36.0;
        // Recorded pixels (a host de-squeezes after the effect), and the de-squeezed frame (the app)
        let (fx, fy) = effective_focal_px(&p, 5760, 3840, false);
        assert!((fy - f).abs() < 1e-9 && (fx - f / 1.5).abs() < 1e-9, "{fx} {fy}");
        let (fx, fy) = effective_focal_px(&p, 5760, 3840, true);
        assert!((fx - f).abs() < 1e-9 && (fy - f).abs() < 1e-9, "{fx} {fy}");
        assert_eq!((p.input_horizontal_stretch, p.input_vertical_stretch), (1.5, 1.0));
        // Laid out like a calibration on the de-squeezed frame
        assert_eq!((p.calib_dimension.w, p.calib_dimension.h), (8640, 3840));
        let m = &p.fisheye_params.camera_matrix;
        assert_eq!((m[0][2], m[1][2]), (4320.0, 1920.0));
        assert!(p.lens_model.contains("1.5x horizontal"));
    }

    /// Vertiscope / vertical anamorphic: the squeeze is along the recorded height
    #[test]
    fn vertical_squeeze_shortens_fy() {
        let lens = GenericLens { focal_mm: 35.0, squeeze: 1.33, direction: SqueezeDirection::Vertical, ..Default::default() };
        let p = lens.profile(3840, 2160);
        let f = 3840.0 * 35.0 / 36.0;
        // 2160 x 1.33 = 2872.8 rounds to 2873: the focal lengths still come out exact
        assert_eq!((p.calib_dimension.w, p.calib_dimension.h), (3840, 2873));
        let (fx, fy) = effective_focal_px(&p, 3840, 2160, false);
        assert!((fx - f).abs() < 1e-9 && (fy - f / 1.33).abs() < 1e-9, "{fx} {fy}");
        assert_eq!((p.input_horizontal_stretch, p.input_vertical_stretch), (1.0, 1.33));
    }

    /// The barrel is measured at the corner of the de-squeezed frame: the same lens squeezed along either axis of a
    /// square frame has the same coefficients
    #[test]
    fn distortion_follows_the_desqueezed_corner() {
        let h = GenericLens { focal_mm: 40.0, squeeze: 2.0, direction: SqueezeDirection::Horizontal, corner: Some(-0.05), ..Default::default() };
        let v = GenericLens { direction: SqueezeDirection::Vertical, ..h };
        let (ph, pv) = (h.profile(3000, 3000), v.profile(3000, 3000));
        assert_eq!(ph.fisheye_params.distortion_coeffs, pv.fisheye_params.distortion_coeffs);
        // The corner lands 5 % inside where the ideal lens (the tangent series) puts it
        let (fx, fy) = effective_focal_px(&ph, 3000, 3000, false);
        let tan_corner = (1500.0 / fx).hypot(1500.0 / fy);
        let r = radius(&ph.fisheye_params.distortion_coeffs, tan_corner.atan());
        let ideal = radius(&[1.0 / 3.0, 2.0 / 15.0, 17.0 / 315.0, 62.0 / 2835.0], tan_corner.atan());
        assert!((r / ideal - 0.95).abs() < 1e-9);
    }

    /// The app's distortion-free profile of a 35 mm equivalent focal length, squeezed: the de-squeezed frame the app
    /// renders has the spherical axis's focal length both ways
    #[test]
    fn focal_length_profile_squeezed() {
        let f = 24.0 * (3840.0f64).hypot(2160.0) / (36.0f64).hypot(24.0);
        let spherical = LensProfile::from_focal_length(3840, 2160, 24.0).unwrap();
        assert_eq!((spherical.calib_dimension.w, spherical.calib_dimension.h), (3840, 2160));
        assert!((spherical.fisheye_params.camera_matrix[0][0] - f).abs() < 1e-9);
        for (direction, stretch) in [(SqueezeDirection::Horizontal, (1.33, 1.0)), (SqueezeDirection::Vertical, (1.0, 1.33))] {
            let p = LensProfile::from_focal_length_squeezed(3840, 2160, 24.0, 1.33, direction).unwrap();
            assert_eq!((p.input_horizontal_stretch, p.input_vertical_stretch), stretch);
            let (fx, fy) = effective_focal_px(&p, 3840, 2160, true);
            assert!((fx - f).abs() < 1e-9 && (fy - f).abs() < 1e-9, "{direction:?} {fx} {fy}");
            let (fx, fy) = effective_focal_px(&p, 3840, 2160, false);
            assert!((fx - f / stretch.0).abs() < 1e-9 && (fy - f / stretch.1).abs() < 1e-9, "{direction:?} {fx} {fy}");
            assert!(p.fisheye_params.distortion_coeffs.iter().all(|k| *k == 0.0));
        }
    }

    #[test]
    fn invalid_squeeze_is_spherical() {
        for squeeze in [0.0, 0.5, f64::NAN, f64::INFINITY] {
            let lens = GenericLens { squeeze, ..Default::default() };
            assert!(!lens.is_anamorphic());
            assert_eq!(lens.stretch(), (1.0, 1.0));
        }
    }
}
