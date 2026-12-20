// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright © 2021-2022 Adrian <adrian.eddy at gmail>

use std::cmp::Ordering;
use std::collections::{ HashSet, HashMap, BTreeMap };
use crate::LensProfile;
use std::path::PathBuf;
use std::io::Read;

#[cfg(any(target_os = "android", target_os = "ios", feature = "bundle-lens-profiles"))]
static LENS_PROFILES_STATIC: &[u8] = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../resources/camera_presets/profiles.cbor.gz"));

#[allow(dead_code)]
enum DataSource {
    String(String),
    SerdeValue(serde_json::Value)
}

/// A loaded lens profile file: its path as loaded, the number of components of its path in the lens profile folder it was
/// loaded from, and the key of the file's own profile in the map
#[derive(Clone)]
struct ProfileFile {
    path: String,
    depth: usize,
    key: String,
}

#[derive(Default)]
pub struct LensProfileDatabase {
    preset_map: HashMap<String, String>,
    map: HashMap<String, LensProfile>,
    // In the order they were loaded
    files: Vec<ProfileFile>,
    loaded_callbacks: Vec<Box<dyn FnOnce(&Self) + Send + Sync + 'static>>,
    list_for_ui: Vec<(String, String, String, bool, f64, i32, String)>,
    pub loaded: bool,
    pub version: u32,
}

#[cfg(test)]
mod zoom_profile_tests {
    use super::*;
    use crate::camera_identifier::CameraIdentifier;

    #[test]
    fn zoom_profile_exports_and_matches_local_recording_mode() {
        let calibration = |label: i32, recorded: i32, fx: f64| LensProfile::from_value(serde_json::json!({
            "camera_brand": "Sony", "camera_model": "ILCE-9M3",
            "lens_model": format!("E 28-75mm F2.8 A063 {label}.00 mm"),
            "identifier": format!("sony-ilce-9m3-e28-75mmf2.8a063-{recorded}.00mm-3840x2160@23976"),
            "calib_dimension": { "w": 3840, "h": 2160 },
            "calibrator_version": "1.7.0", "focal_length": label, "fps": 23.976,
            "fisheye_params": {
                "camera_matrix": [[fx, 0.0, 1920.0], [0.0, fx, 1080.0], [0.0, 0.0, 1.0]],
                "distortion_coeffs": [0.25, 0.0, 0.0, 0.0]
            }
        })).unwrap();
        let wide = calibration(28, 28, 3100.0);
        let middle = calibration(50, 49, 5200.0);
        let tele = calibration(75, 75, 7800.0);
        assert_eq!(middle.zoom_anchor_focal_length(), Some(49.0));
        assert!(LensProfile::from_zoom_anchors(vec![(28.0, wide.clone()), (28.0, middle.clone())]).is_err());
        let mut other_mode = tele.clone();
        other_mode.fps = 59.94;
        assert!(LensProfile::from_zoom_anchors(vec![(28.0, wide.clone()), (75.0, other_mode)]).is_err());

        let combined = LensProfile::from_zoom_anchors(vec![(75.0, tele), (49.0, middle), (28.0, wide)]).unwrap();
        let zoom_id = combined.identifier.clone();
        let mut combined = LensProfile::from_json(&combined.get_json().unwrap()).unwrap();
        let mut db = LensProfileDatabase::default();
        combined.resolve_interpolations(&db);
        assert_eq!(combined.zoom_focal_range(), Some((28.0, 75.0)));
        assert_eq!(combined.get_interpolated_lens_at(40.0).fisheye_params.camera_matrix[0][0], 4300.0);

        let local = std::path::Path::new("local/lens_profiles");
        combined.path_to_file = local.join("zoom.json").to_string_lossy().into_owned();
        db.map.insert(zoom_id.clone(), combined);
        let exact = calibration(40, 40, 4400.0);
        let mut camera = CameraIdentifier {
            brand: "Sony".into(), model: "ILCE-9M3".into(), lens_model: "E 28-75mm F2.8 A063".into(),
            video_width: 3840, video_height: 2160, fps: 23976, identifier: exact.identifier.clone(),
            ..Default::default()
        };
        assert_eq!(db.autoload_id_from(&camera, Some((40.0, 40.0)), local), Some(zoom_id.clone()));
        db.map.insert(exact.identifier.clone(), exact);
        assert_eq!(db.autoload_id_from(&camera, Some((40.0, 40.0)), local), Some(camera.identifier.clone()));
        assert_eq!(db.autoload_id_from(&camera, Some((40.0, 74.0)), local), Some(zoom_id));
        assert_eq!(db.autoload_id_from(&camera, Some((40.0, 80.0)), local), Some(camera.identifier.clone()));
        camera.fps = 59940;
        camera.identifier = "other-mode".into();
        assert_eq!(db.autoload_id_from(&camera, Some((40.0, 74.0)), local), None);
    }

    #[test]
    fn sony_zoom_lens_matches_a_profile_without_the_series_suffix() {
        let profile = LensProfile::from_value(serde_json::json!({
            "camera_brand": "Sony", "camera_model": "ILME-FX5",
            "lens_model": "E 17-40mm F1.8 DC", "camera_setting": "FFc 3.8K",
            "calib_dimension": {"w": 3840, "h": 2160}, "fps": 23.976,
            "interpolations": {"17": {"focal_length": 17.0}, "40": {"focal_length": 40.0}}
        })).unwrap();
        let local = std::path::Path::new("local/lens_profiles");
        let mut db = LensProfileDatabase::default();
        let mut profile = profile;
        profile.resolve_interpolations(&db);
        profile.path_to_file = local.join("sigma.json").to_string_lossy().into_owned();
        db.map.insert("sigma".into(), profile);
        let mut camera = CameraIdentifier {
            brand: "Sony".into(), model: "ILME-FX5".into(),
            lens_model: "17-40mm F1.8 DC | Art 025".into(),
            video_width: 3840, video_height: 2160, fps: 23976, identifier: "fx5-sigma-17".into(),
            ..Default::default()
        };
        assert_eq!(db.autoload_id_from(&camera, Some((17.0, 40.0)), local).as_deref(), Some("sigma"));
        camera.lens_model = "17-40mm F1.8 DG | Art 025".into();
        assert_eq!(db.autoload_id_from(&camera, Some((17.0, 40.0)), local), None);
    }

    fn profile(id: &str, size: (usize, usize), f: (f64, f64), stretch: f64, anchors: &[(f64, f64)]) -> LensProfile {
        let matrix = |fx: f64, fy: f64| serde_json::json!([[fx, 0.0, size.0 as f64 / 2.0], [0.0, fy, size.1 as f64 / 2.0], [0.0, 0.0, 1.0]]);
        let mut p = LensProfile::from_value(serde_json::json!({
            "camera_brand": "Sony", "camera_model": "ILME-FX5", "identifier": id, "calib_dimension": { "w": size.0, "h": size.1 },
            "calibrator_version": "1.7.1", "fps": 23.976, "input_horizontal_stretch": stretch,
            "fisheye_params": { "camera_matrix": matrix(f.0, f.1), "distortion_coeffs": [0.2, 0.0, 0.0, 0.0] },
            "interpolations": anchors.iter().map(|(mm, f)| (mm.to_string(), serde_json::json!({ "focal_length": mm, "camera_matrix": matrix(*f, *f), "distortion_coeffs": [0.2, 0.0, 0.0, 0.0] }))).collect::<serde_json::Map<_, _>>()
        })).unwrap();
        p.resolve_interpolations(&LensProfileDatabase::default());
        p
    }

    /// FX5, 3840x2160 at 23.976, with a Sigma 17-40: the profile calibrated in the 4440 pixels wide mode is no X-OCN's of 3840
    #[test]
    fn a_profile_of_another_sensor_area_isnt_fitting() {
        let zoom = profile("zoom", (3840, 2160), (2022.7, 2023.3), 1.0, &[(17.0, 2022.7), (21.7, 2662.2), (40.0, 4246.2)]);
        let recorded = |position: f64, px: f64| RecordedLens { position: Some(position), focal_px: Some(px), size: (3840, 2160), fps: 23.976, ..Default::default() };
        assert!(recorded(17.7, 2186.1).is_fitted_by(&zoom, ""), "its own mode, 17.7 mm");
        assert!(!recorded(17.0, 2430.6).is_fitted_by(&zoom, ""), "X-OCN, 17 mm");
        assert!(recorded(21.7, 2700.0).is_fitted_by(&zoom, "") && !recorded(17.0, 2700.0).is_fitted_by(&zoom, ""), "at the zoom's position");
        // An anamorphic one, by its spherical axis: an FX5 with a Blazar 50 mm 1.55x
        let talon = profile("talon", (7738, 3328), (6804.4, 7469.3), 1.55, &[]);
        assert!(RecordedLens { position: Some(50.0), focal_px: Some(6945.6), size: (4992, 3328), fps: 23.976, ..Default::default() }.is_fitted_by(&talon, ""));
        // Nothing to go by
        assert!(RecordedLens { size: (3840, 2160), ..Default::default() }.is_fitted_by(&zoom, ""));
        assert!(RecordedLens { focal_px: Some(2430.6), ..Default::default() }.is_fitted_by(&zoom, ""));
    }

    /// The camera's own lens first, but for an anamorphic profile. A focal length alone is no lens
    #[test]
    fn the_cameras_lens_goes_first_unless_the_profile_is_anamorphic() {
        use crate::gyro_source::{ FileMetadata, LensParams };
        let metadata = |calibrated_by: &str, distortion: Vec<f64>| FileMetadata {
            lens_profile: Some(serde_json::json!({ "calibrated_by": calibrated_by })),
            lens_params: [(0, LensParams { focal_length: Some(17.5), pixel_focal_length: Some((2430.6, 2430.6)), distortion_coefficients: distortion, ..Default::default() })].into(),
            ..Default::default()
        };
        let camera = CameraIdentifier { brand: "Sony".into(), model: "ILME-FX5".into(), lens_model: "Lens".into(), video_width: 3840, video_height: 2160, fps: 23976, identifier: "lens".into(), ..Default::default() };
        let pick = |p: LensProfile, md: &FileMetadata| {
            let mut db = LensProfileDatabase::default();
            db.map.insert("lens".into(), p);
            db.autoload_for(&camera, &RecordedLens::new(md, (3840, 2160), 23.976)).is_some()
        };
        let spherical = || profile("lens", (3840, 2160), (2400.0, 2400.0), 1.0, &[]);
        let anamorphic = || profile("lens", (5760, 2160), (2400.0, 2400.0), 1.5, &[]);
        let other_area = || profile("lens", (3840, 2160), (2022.7, 2022.7), 1.0, &[]);
        let (sony, focal_only, none) = (metadata("Sony", vec![0.1; 4]), metadata("Not calibrated", vec![]), FileMetadata::default());
        assert!(sony.has_builtin_lens() && !focal_only.has_builtin_lens() && !none.has_builtin_lens());
        assert!(metadata("Not calibrated", vec![0.1; 4]).has_builtin_lens(), "a curve in some of the frames");
        assert!(!pick(spherical(), &sony) && pick(anamorphic(), &sony));
        assert!(pick(spherical(), &focal_only) && pick(anamorphic(), &focal_only) && !pick(other_area(), &focal_only));
        assert!(pick(spherical(), &none) && pick(other_area(), &none));
    }
}
impl Clone for LensProfileDatabase {
    fn clone(&self) -> Self {
        Self { map: self.map.clone(), preset_map: self.preset_map.clone(), files: self.files.clone(), loaded: self.loaded, ..Default::default() }
    }
}

/// What a recording says of its lens, for the choice of a profile for it (`LensProfileDatabase::autoload_for`)
#[derive(Clone, Debug, Default)]
pub struct RecordedLens {
    /// The camera's own data is a lens (`FileMetadata::has_builtin_lens`)
    pub builtin: bool,
    pub zoom_range: Option<(f64, f64)>,
    /// The position of the zoom a zoom profile is read at, and the focal length in pixels, as the recording starts
    pub position: Option<f64>,
    pub focal_px: Option<f64>,
    pub size: (usize, usize),
    pub fps: f64,
}
impl RecordedLens {
    pub fn new(md: &crate::gyro_source::FileMetadata, size: (usize, usize), fps: f64) -> Self {
        let focal = crate::generic_lens::metadata_start_focal(md, size.0);
        Self {
            builtin: md.has_builtin_lens(),
            zoom_range: md.recorded_zoom_range(),
            position: md.lens_positions.values().copied().find(|x| x.is_finite() && *x > 0.0).or(focal.map(|x| x.0)),
            focal_px: focal.and_then(|x| x.1),
            size, fps
        }
    }

    /// Whether `profile` is one of this recording mode, as far as the focal length tells: modes of the same size and
    /// frame rate may record different areas of the sensor (the FX5's 4K: 4440 pixels across, 3840 in X-OCN), which
    /// neither the profile nor its identifier says. Calibrations are within a few percent of the camera's focal length,
    /// an anamorphic one (by its spherical axis) was 7.5 % off, and the areas differ by 12 % and more
    pub fn is_fitted_by(&self, profile: &LensProfile, camera_id: &str) -> bool {
        const TOLERANCE: f64 = 1.1;
        let Some(recorded) = self.focal_px.filter(|x| *x > 0.0) else { return true; };
        if self.size.0 == 0 || self.size.1 == 0 { return true; }
        let mut p = profile.clone();
        p.adapt_to_video(self.size, self.fps, camera_id);
        let calib = p.calib_dimension.clone();
        if p.has_interpolations() && let Some(position) = self.position { p = p.get_interpolated_lens_at(position); }
        if p.calib_dimension.w == 0 || p.calib_dimension.h == 0 { p.calib_dimension = calib; }
        if p.calib_dimension.w == 0 || p.calib_dimension.h == 0 || p.fisheye_params.camera_matrix.len() < 2 { return true; }
        let (fx, fy) = crate::generic_lens::effective_focal_px(&p, self.size.0, self.size.1, false);
        let ratio = fx.max(fy) / recorded;
        !(ratio.is_finite() && ratio > 0.0) || (ratio < TOLERANCE && ratio > 1.0 / TOLERANCE)
    }
}

impl LensProfileDatabase {
    /// The profile to load for a recording by itself. The camera's own lens data goes first, X-OCN's too, except over an
    /// anamorphic profile of this exact camera, lens and mode: the camera knows nothing of the squeeze. Without it, the
    /// profile of the lens and mode, or a zoom profile that covers it. None that's of another area of the sensor
    pub fn autoload_for(&self, camera: &crate::camera_identifier::CameraIdentifier, recorded: &RecordedLens) -> Option<String> {
        let id = if recorded.builtin { self.autoload_anamorphic_id(camera) } else { self.autoload_id(camera, recorded.zoom_range) }?;
        if let Some(profile) = self.map.get(&id) && !recorded.is_fitted_by(profile, &camera.get_identifier_for_autoload()) {
            log::warn!("Lens profile {id} isn't loaded: its focal length is another recording mode's ({:?} px recorded)", recorded.focal_px);
            return None;
        }
        Some(id)
    }
    pub fn get_path() -> PathBuf {
        // return std::fs::canonicalize("D:/lens_review/").unwrap_or_default();

        let candidates = [
            #[cfg(any(target_os = "macos", target_os = "ios"))]
            PathBuf::from("../Resources/camera_presets/"),
            PathBuf::from("./resources/camera_presets/"),
            PathBuf::from("./camera_presets/"),
            PathBuf::from("./lens_profiles/")
        ];
        let exe = std::env::current_exe().unwrap_or_default();
        let exe_parent = exe.parent();
        for path in &candidates {
            if let Ok(path) = std::fs::canonicalize(&path) {
                if path.exists() {
                    return path;
                }
            }
            if let Ok(path) = std::fs::canonicalize(exe_parent.map(|x| x.join(&path)).unwrap_or_default()) {
                if path.exists() {
                    return path;
                }
            }
        }
        if let Ok(path) = std::fs::canonicalize(exe_parent.map(|x| x.join("./camera_presets/")).unwrap_or_default()) {
            if !path.exists() {
                let _ = std::fs::create_dir_all(&path);
            }
            return path;
        }

        log::warn!("Unknown lens directory: {:?}, exe: {:?}", candidates[0], exe_parent);

        std::fs::canonicalize(&candidates[0]).unwrap_or_default()
    }

    pub fn load_all(&mut self) {
        log::info!("Lens profiles directory: {:?}", Self::get_path());

        let _time = std::time::Instant::now();

        // `relative` is the file's path in the lens profile folder
        let mut load = |data: DataSource, f_name: &str, relative: &str| {
            if f_name.ends_with(".gyroflow") {
                let mut profile = LensProfile::default();
                profile.name = std::path::Path::new(f_name).file_stem().map(|x| x.to_string_lossy().to_string()).unwrap_or_default();
                profile.path_to_file = f_name.to_string();
                profile.checksum = Some(format!("{:08x}", crc32fast::hash(profile.path_to_file.as_bytes())));
                self.map.insert(f_name.to_string(), profile);
                match data {
                    DataSource::String(v)     => { self.preset_map.insert(f_name.to_string(), v); }
                    DataSource::SerdeValue(v) => { self.preset_map.insert(f_name.to_string(), serde_json::to_string(&v).unwrap()); }
                }
                return;
            }
            let parsed = match data {
                DataSource::String(x)     => LensProfile::from_json(&x),
                DataSource::SerdeValue(x) => LensProfile::from_value(x)
            };
            match parsed {
                Ok(mut v) => {
                    v.path_to_file = f_name.to_string();
                    for mut profile in v.get_all_matching_profiles() {
                        let key = if !profile.identifier.is_empty() {
                            profile.identifier.clone()
                        } else {
                            f_name.to_string()
                        };
                        if self.map.contains_key(&key) {
                            if !self.loaded {
                                log::warn!("Lens profile already present: {}, path_to_file: {} from {}", key, f_name, self.map.get(&key).unwrap().path_to_file);

                                // let prof = std::fs::read(&f_name).unwrap();
                                // let mut prof: serde_json::Value = serde_json::from_slice(&prof).unwrap();
                                // *prof.get_mut("identifier").unwrap() = serde_json::Value::String(String::new());
                                // std::fs::write(f_name, serde_json::to_string_pretty(&prof).unwrap()).unwrap();
                            }
                        } else {
                            (|| -> Option<()> {
                                let to_checksum = format!("{}|{}{}|{:.8}{:.8}|{:.8}{:.8}|{:.8}{:.8}{:.8}{:.8}",
                                    profile.identifier,

                                    profile.calib_dimension.w,
                                    profile.calib_dimension.h,

                                    profile.fisheye_params.camera_matrix.get(0)?.get(0)?,
                                    profile.fisheye_params.camera_matrix.get(1)?.get(1)?,
                                    profile.fisheye_params.camera_matrix.get(0)?.get(2)?,
                                    profile.fisheye_params.camera_matrix.get(1)?.get(2)?,

                                    profile.fisheye_params.distortion_coeffs.get(0).unwrap_or(&0.0),
                                    profile.fisheye_params.distortion_coeffs.get(1).unwrap_or(&0.0),
                                    profile.fisheye_params.distortion_coeffs.get(2).unwrap_or(&0.0),
                                    profile.fisheye_params.distortion_coeffs.get(3).unwrap_or(&0.0)
                                );

                                profile.checksum = Some(format!("{:08x}", crc32fast::hash(to_checksum.as_bytes())));
                                Some(())
                            })();
                            if !profile.is_copy {
                                let depth = relative.split('/').filter(|x| !x.is_empty()).count();
                                self.files.push(ProfileFile { path: f_name.to_string(), depth, key: key.clone() });
                            }
                            self.map.insert(key, profile);
                        }
                    }
                },
                Err(e) => {
                    log::error!("Error parsing lens profile: {}: {:?}", f_name, e);
                }
            }
        };

        let mut bundle_loaded = false;

        let mut load_from_dir = |dir: PathBuf| {
            walkdir::WalkDir::new(&dir).into_iter().for_each(|e| {
                if let Ok(entry) = e {
                    let f_name = entry.path().to_string_lossy().replace('\\', "/");
                    if f_name.ends_with(".json") || f_name.ends_with(".gyroflow") {
                        if let Ok(data) = std::fs::read_to_string(&f_name) {
                            let relative = entry.path().strip_prefix(&dir).map(|x| x.to_string_lossy().replace('\\', "/")).unwrap_or_else(|_| f_name.clone());
                            load(DataSource::String(data), &f_name, &relative);
                        }
                    }
                    if !bundle_loaded && f_name.ends_with(".cbor.gz") {
                        if let Ok(data) = std::fs::read(&f_name) {
                            let mut e = flate2::read::GzDecoder::new(std::io::Cursor::new(data));
                            let mut decompressed = Vec::new();
                            if let Ok(_) = e.read_to_end(&mut decompressed) {
                                if let Ok(array) = ciborium::from_reader::<Vec<(String, serde_json::Value)>, _>(std::io::Cursor::new(decompressed)) {
                                    bundle_loaded = true;
                                    for (f_name, profile) in array {
                                        if f_name == "__version" { self.version = profile.as_u64().unwrap_or(0) as u32; continue; }
                                        if f_name.starts_with("__") { continue; }
                                        load(DataSource::SerdeValue(profile), &f_name, &f_name);
                                    }
                                }
                            }
                        }
                    }
                }
            });
        };

        let preferred_path = crate::settings::data_dir().join("lens_profiles");
        if preferred_path.exists() && std::fs::read_dir(&preferred_path).map(|x| x.count()).unwrap_or(0) > 0 {
            ::log::info!("Loading lens profiles from {}", preferred_path.display());
            load_from_dir(preferred_path);
        }

        #[cfg(any(target_os = "android", target_os = "ios", feature = "bundle-lens-profiles"))]
        if !bundle_loaded {
            let mut e = flate2::read::GzDecoder::new(LENS_PROFILES_STATIC);
            let mut decompressed = Vec::new();
            if let Ok(_) = e.read_to_end(&mut decompressed) {
                if let Ok(array) = ciborium::from_reader::<Vec<(String, serde_json::Value)>, _>(std::io::Cursor::new(decompressed)) {
                    for (f_name, profile) in array {
                        if f_name == "__version" { self.version = profile.as_u64().unwrap_or(0) as u32; continue; }
                        if f_name.starts_with("__") { continue; }
                        load(DataSource::SerdeValue(profile), &f_name, &f_name);
                    }
                }
            }
        }

        #[cfg(not(any(target_os = "android", target_os = "ios", feature = "bundle-lens-profiles")))]
        {
            load_from_dir(Self::get_path());
        }

        let copy = self.clone();
        for (_, v) in self.map.iter_mut() {
            v.resolve_interpolations(&copy);
        }

        ::log::info!("Loaded {} lens profiles in {:.3}ms", self.map.len(), _time.elapsed().as_micros() as f64 / 1000.0);
        self.loaded = true;
    }

    pub fn set_from_db(&mut self, b: Self) {
        self.map = b.map;
        self.preset_map = b.preset_map;
        self.files = b.files;
        self.loaded = b.loaded;
        self.version = b.version;
        if self.loaded {
            let cbs: Vec<_> = self.loaded_callbacks.drain(..).collect();
            for cb in cbs {
                cb(&self);
            }
        }
    }

    pub fn get_all_filenames(&self) -> Vec<String> {
        self.map.values().map(|x| {
            let mut path = x.path_to_file.clone();
            path = path.replace('\\', "/");
            if let Some(pos) = path.find("camera_presets/") {
                path = path[pos + 15..].to_string();
            }
            path
        }).collect()
    }

    pub fn prepare_list_for_ui(&mut self) {
        // (name, path_to_file, crc32, official, rating, aspect_ratio*1000, author)
        let mut set = HashSet::with_capacity(self.map.len());
        let mut checksum_map = HashMap::with_capacity(self.map.len());
        self.list_for_ui = Vec::with_capacity(self.map.len());
        // In key order, so profiles of the same name get the same " by …" and " - 2" every time
        let mut entries: Vec<_> = self.map.iter().collect();
        entries.sort_unstable_by(|a, b| a.0.cmp(b.0));
        for (k, v) in entries {
            if v.path_to_file.ends_with(".gyroflow") {
                self.list_for_ui.push((v.name.clone(), k.clone(), v.checksum.clone().unwrap_or_default(), v.official, v.rating.clone().unwrap_or_default(), 0, v.calibrated_by.clone()));
            } else if !v.camera_brand.is_empty() && !v.camera_model.is_empty() {
                if !v.is_copy {
                    let mut name = v.get_display_name();
                    let mut new_name = name.clone();
                    if set.contains(&new_name) {
                        if let Some((kk, vv, _, _, _, _, _)) = self.list_for_ui.iter_mut().find(|(k, _, _, _, _, _, _)| *k == new_name) {
                            set.remove(kk);
                            *kk = format!("{} by {}", *kk, self.map[vv].calibrated_by);
                            set.insert(kk.clone());
                        }
                        name = format!("{} by {}", name, v.calibrated_by);
                        new_name = name.clone();
                    }
                    let mut i = 2;
                    while set.contains(&new_name) {
                        new_name = format!("{} - {}", name, i);
                        i += 1;
                    }
                    set.insert(new_name.clone());

                    let hstretch = if v.input_horizontal_stretch > 0.01 { v.input_horizontal_stretch } else { 1.0 };
                    let vstretch = if v.input_vertical_stretch   > 0.01 { v.input_vertical_stretch   } else { 1.0 };

                    let aspect_ratio = (((v.calib_dimension.w as f64 / hstretch) / (v.calib_dimension.h.max(1) as f64 / vstretch)) * 1000.0).round() as i32;
                    self.list_for_ui.push((new_name, k.clone(), v.checksum.clone().unwrap_or_default(), v.official, v.rating.clone().unwrap_or_default(), aspect_ratio, v.calibrated_by.clone()));
                }
            } else {
                log::debug!("Unknown camera model: {:?}", v);
            }
            if let Some(dup) = checksum_map.get(&v.checksum) {
                log::error!("Duplicated lens profile! {} vs {}", dup, v.path_to_file);
            } else {
                checksum_map.insert(v.checksum.clone(), v.path_to_file.clone());
            }
        }
        self.list_for_ui.sort_by(|a, b| a.0.to_ascii_lowercase().cmp(&b.0.to_ascii_lowercase()));
    }

    pub fn search(&self, text: &str, favorites: &HashSet<String>, aspect_ratio: i32, aspect_ratio_swapped: i32) -> Vec<(String, String, String, bool, f64, i32, String)> {
        let text = text.to_ascii_lowercase()
            .replace("bmpcc4k",  "blackmagic pocket cinema camera 4k")
            .replace("bmpcc6k",  "blackmagic pocket cinema camera 6k")
            .replace("bmpcc",    "blackmagic pocket cinema camera")
            .replace("gopro5",   "hero5 black") .replace("gopro 5",  "hero5 black")
            .replace("gopro6",   "hero6 black") .replace("gopro 6",  "hero6 black")
            .replace("gopro7",   "hero7 black") .replace("gopro 7",  "hero7 black")
            .replace("gopro8",   "hero8 black") .replace("gopro 8",  "hero8 black")
            .replace("gopro9",   "hero9 black") .replace("gopro 9",  "hero9 black")
            .replace("gopro10",  "hero10 black").replace("gopro 10", "hero10 black")
            .replace("gopro11",  "hero11 black").replace("gopro 11", "hero11 black")
            .replace("gopro12",  "hero11 black").replace("gopro 12", "hero11 black")
            .replace("gopro13",  "hero11 black").replace("gopro 13", "hero11 black")
            .replace("session5", "hero5 session") .replace("session 5", "hero5 session")
            .replace("a73",      "a7iii")
            .replace("a74",      "a7iv")
            .replace("a75",      "a7v")
            .replace("a7r3",     "a7riii")
            .replace("a7r4",     "a7riv")
            .replace("a7r5",     "a7rv")
            .replace("a7s2",     "a7sii")
            .replace("a7s3",     "a7siii")
            .replace(",", " ")
            .replace(";", " ");

        let words = text.split_ascii_whitespace().map(str::trim).filter(|x| !x.is_empty()).collect::<Vec<_>>();
        if words.is_empty() {
            return Vec::new();
        }

        let mut filtered = self.list_for_ui.iter().filter(|(name, _, _, _, _, _, author)| {
            let name = name.to_ascii_lowercase();
            let author = author.to_ascii_lowercase();
            for word in &words {
                if !name.contains(word) && !author.contains(word) {
                    return false;
                }
            }
            return true;
        }).collect::<Vec<_>>();

        filtered.sort_by(|a, b| {
            // Is preset or favorited
            let a_priority = a.1.ends_with(".gyroflow") || favorites.contains(&a.2);
            let b_priority = b.1.ends_with(".gyroflow") || favorites.contains(&b.2);
            if a_priority && !b_priority { return Ordering::Less; }
            if b_priority && !a_priority { return Ordering::Greater; }

            // Check aspect match
            let a_priority2 = a.5 != 0 && aspect_ratio == a.5;
            let b_priority2 = b.5 != 0 && aspect_ratio == b.5;
            if a_priority2 && !b_priority2 { return Ordering::Less; }
            if b_priority2 && !a_priority2 { return Ordering::Greater; }

            // Check swapped aspect match
            let a_priority3 = a.5 != 0 && aspect_ratio_swapped == a.5;
            let b_priority3 = b.5 != 0 && aspect_ratio_swapped == b.5;
            if a_priority3 && !b_priority3 { return Ordering::Less; }
            if b_priority3 && !a_priority3 { return Ordering::Greater; }

            a.0.cmp(&b.0)
        });

        filtered.into_iter().take(200).cloned().collect()
    }

    pub fn set_profile_ratings(&mut self, json: &str) {
        if let Ok(serde_json::Value::Object(v)) = serde_json::from_str(json) as serde_json::Result<serde_json::Value> {
            let final_ratings: HashMap<String, f64> = v.into_iter().filter_map(|(k, arr)| {
                if let serde_json::Value::Array(arr) = arr {
                    if arr.len() == 3 {
                        let _good = arr[0].as_i64().unwrap_or_default();
                        let _bad = arr[1].as_i64().unwrap_or_default();
                        let final_rating = arr[2].as_f64().unwrap_or_default();
                        return Some((k, final_rating));
                    }
                }
                None
            }).collect();

            for (_, v) in self.map.iter_mut() {
                if let Some(crc) = &v.checksum {
                    v.rating = final_ratings.get(crc).copied();
                }
            }
        }
    }

    pub fn on_loaded<F: FnOnce(&Self) + Send + Sync + 'static>(&mut self, cb: F) {
        if self.loaded {
            cb(self);
        } else {
            self.loaded_callbacks.push(Box::new(cb));
        }
    }
    pub fn contains_id(&self, id: &str) -> bool {
        self.map.contains_key(id)
    }
    pub fn autoload_id(&self, camera: &crate::camera_identifier::CameraIdentifier, focal_range: Option<(f64, f64)>) -> Option<String> {
        self.autoload_id_from(camera, focal_range, &crate::settings::data_dir().join("lens_profiles"))
    }
    /// The profile of `camera`'s exact identifier (camera, lens, focal length, size and frame rate), when it's an anamorphic
    /// one: autoloaded even over a clip's built-in lens metadata, which describes no squeeze
    pub fn autoload_anamorphic_id(&self, camera: &crate::camera_identifier::CameraIdentifier) -> Option<String> {
        let id = camera.get_identifier_for_autoload();
        let p = self.map.get(&id)?;
        let stretched = |s: f64| s > 0.01 && (s - 1.0).abs() > 1e-3;
        (stretched(p.input_horizontal_stretch) || stretched(p.input_vertical_stretch)).then_some(id)
    }
    pub fn autoload_zoom_id(&self, camera: &crate::camera_identifier::CameraIdentifier, focal_range: Option<(f64, f64)>) -> Option<String> {
        self.autoload_zoom_id_from(camera, focal_range, &crate::settings::data_dir().join("lens_profiles"))
    }
    fn autoload_id_from(&self, camera: &crate::camera_identifier::CameraIdentifier, focal_range: Option<(f64, f64)>, local: &std::path::Path) -> Option<String> {
        let id = camera.get_identifier_for_autoload();
        if id.is_empty() { return None; }
        let exact = self.map.contains_key(&id).then_some(id);
        if exact.is_some() && focal_range.is_none_or(|(min, max)| max <= min * 1.002) {
            return exact;
        }
        self.autoload_zoom_id_from(camera, focal_range, local).or(exact)
    }

    fn autoload_zoom_id_from(&self, camera: &crate::camera_identifier::CameraIdentifier, focal_range: Option<(f64, f64)>, local: &std::path::Path) -> Option<String> {
        let (min, max) = focal_range?;
        if camera.lens_model.trim().is_empty() {
            return None;
        }
        let lens_name = |name: &str| {
            let name = name.trim().to_ascii_lowercase();
            let name = if camera.brand.eq_ignore_ascii_case("Sony") {
                name.strip_prefix("e ").or_else(|| name.strip_prefix("tamron ")).unwrap_or(&name)
            } else { &name };
            name.split_whitespace().collect::<String>()
        };
        let camera_lens = lens_name(&camera.lens_model);
        self.map.iter().filter_map(|(key, p)| {
            let profile_lens = lens_name(&p.lens_model);
            // Some Sony lens names have a series suffix in the metadata that older profiles omit.
            let short_name_match = camera.brand.eq_ignore_ascii_case("Sony")
                && (camera_lens.split_once('|').is_some_and(|(base, _)| base == profile_lens)
                    || profile_lens.split_once('|').is_some_and(|(base, _)| base == camera_lens));
            if !p.has_interpolations() || !std::path::Path::new(&p.path_to_file).starts_with(local)
                || !p.camera_brand.eq_ignore_ascii_case(&camera.brand) || !p.camera_model.eq_ignore_ascii_case(&camera.model)
                || (profile_lens != camera_lens && !short_name_match)
                || (p.calib_dimension.w, p.calib_dimension.h) != (camera.video_width, camera.video_height)
                || (p.fps * 1000.0).round() as usize != camera.fps
                || (!p.camera_setting.is_empty() && !camera.camera_setting.is_empty()
                    && !p.camera_setting.eq_ignore_ascii_case(&camera.camera_setting)) {
                return None;
            }
            let (start, end) = p.zoom_focal_range()?;
            (min >= start - 0.0001 && max <= end + 0.0001).then_some((short_name_match, end - start, key))
        }).min_by(|(alias_a, a, ka), (alias_b, b, kb)| alias_a.cmp(alias_b).then(a.total_cmp(b)).then(ka.cmp(kb)))
            .map(|(_, _, key)| key.clone())
    }
    pub fn get_preset_by_id(&self, id: &str) -> Option<String> {
        self.preset_map.get(id).cloned()
    }
    pub fn get_by_id(&self, id: &str) -> Option<&LensProfile> {
        self.map.get(id)
    }
    /// The profile a file's lens profile reference names (.gcsv `lensprofile`, Gyroflow protobuf `lens_profile`): the
    /// profile of that identifier or key, else that of a lens profile file (not a preset) by its path in the lens profile
    /// folder or by the end of that path (`Brand/name.json`, `Brand/name`, `name`), with or without the extension. That's
    /// the file's own profile, not one of its compatible settings. Of several files, the one with the fewest folders the
    /// reference doesn't give, then the one loaded first, as for identifiers. No part of a name matches, so a lens name that
    /// names no profile, like "unknown" from a RED camera, finds none
    pub fn find(&self, filename_or_id: &str) -> Option<&LensProfile> {
        if filename_or_id.trim().is_empty() { return None; }
        if let Some(l) = self.map.get(filename_or_id) { return Some(l); }
        let path = filename_or_id.replace('\\', "/");
        if let Some(l) = self.map.get(&path) { return Some(l); }

        let wanted: Vec<&str> = path.split('/').filter(|x| !x.is_empty() && *x != ".").collect();
        let (name, folders) = wanted.split_last()?;
        self.files.iter().filter_map(|file| {
            let mut components = file.path.rsplit('/').filter(|x| !x.is_empty());
            let file_name = components.next()?;
            if file_name != *name && file_name.strip_suffix(".json") != Some(*name) { return None; }
            for folder in folders.iter().rev() {
                if components.next()? != *folder { return None; }
            }
            Some((file.depth.saturating_sub(wanted.len()), file))
        }).min_by_key(|(unmatched_folders, _)| *unmatched_folders).and_then(|(_, file)| self.map.get(&file.key))
    }

    // -------------------------------------------------------------------
    // ---------------------- Maintenance functions ----------------------
    // -------------------------------------------------------------------

    pub fn list_all_metadata(&self) {
        fn q(s: &String) -> String { serde_json::to_string(&serde_json::Value::String(s.clone())).unwrap() }
        // fn qf(s: &Option<f64>) -> String { serde_json::to_string::<Option<f64>>(&s.clone().into()).unwrap() }
        // fn qb(s: bool) -> String { serde_json::to_string(&serde_json::Value::Bool(s)).unwrap() }

        let mut lines = Vec::new();
        let path = Self::get_path().to_string_lossy().replace('\\', "/");
        let mut coeffs_map = BTreeMap::new();
        for (_k, v) in &self.map {
            if !v.is_copy {
                let coeffs = format!("{:?}", v.fisheye_params.distortion_coeffs);
                if coeffs_map.contains_key(&coeffs) {
                    println!("Duplicate profile:\n{}\n{}\n", coeffs_map[&coeffs], v.path_to_file.replace(&path, ""))
                }
                coeffs_map.insert(coeffs, v.path_to_file.replace(&path, ""));
                lines.push(format!("[{:<50}, {:<50}, {:<50}, {:<80}, {}],", q(&v.camera_brand), q(&v.camera_model), q(&v.lens_model), q(&v.camera_setting), q(&v.path_to_file.replace(&path, ""))));
            }
        }
        lines.sort_by(|a, b| a.to_lowercase().trim().cmp(&b.to_lowercase().trim()));
        let mut out: String = "[\n".into();
        for l in lines {
            out.push_str(&l);
            out.push('\n');
        }
        out.push(']');
        std::fs::write(path + "/_metadata.json", out).unwrap();
    }

    pub fn process_adjusted_metadata(&self) {
        let mut path = Self::get_path();
        path.push("_metadata.json");
        let content = std::fs::read(path).unwrap();
        let content: serde_json::Value = serde_json::from_slice(&content).unwrap();

        for x in content.as_array().unwrap() {
            let x: Vec<String> = x.as_array().unwrap().into_iter().map(|v| v.as_str().unwrap().to_string()).collect();
            let (brand, model, lens_model, camera_setting, fname) = (&x[0], &x[1], &x[2], &x[3], &x[4]);

            let mut old_path = Self::get_path();
            if fname.is_empty() { continue; }
            old_path.push(&fname[1..]);

            let mut cam_setting = LensProfile::cleanup_name(camera_setting.clone()).trim().to_string();

            if let Ok(prof) = std::fs::read(&old_path) {
                let parsed = LensProfile::from_json(&String::from_utf8_lossy(&prof)).unwrap();
                if parsed.calibrated_by == "Eddy" {
                    // These are solid, skip any changes
                    continue;
                }

                cam_setting = cam_setting
                    .replace(&format!("{}x{}", parsed.calib_dimension.w, parsed.calib_dimension.h), "")
                    .replace(&format!("{}p", parsed.calib_dimension.h), "")
                    .replace(&parsed.get_aspect_ratio(), "")
                    .replace(parsed.get_size_str(), "")
                    .replace("1080", "")
                    .replace("2160", "")
                    .replace("C4K", "")
                    .replace("UHD", "");
                if parsed.fps > 0.0 {
                    cam_setting = cam_setting
                        .replace(&format!("{:.0}p", parsed.fps), "")
                        .replace(&format!("{:.2}p", parsed.fps), "")
                        .replace(&format!("{:.3}p", parsed.fps), "")
                        .replace(&format!("{:.0}fps", parsed.fps), "")
                        .replace(&format!("{:.2}fps", parsed.fps), "")
                        .replace(&format!("{:.3}fps", parsed.fps), "")
                        .replace(&format!("{:.0} fps", parsed.fps), "")
                        .replace(&format!("{:.2} fps", parsed.fps), "")
                        .replace(&format!("{:.3} fps", parsed.fps), "")
                        .replace(&format!("{:.0}P", parsed.fps), "")
                        .replace(&format!("{:.2}P", parsed.fps), "")
                        .replace(&format!("{:.3}P", parsed.fps), "")
                        .replace(&format!("{:.0}FPS", parsed.fps), "")
                        .replace(&format!("{:.2}FPS", parsed.fps), "")
                        .replace(&format!("{:.3}FPS", parsed.fps), "")
                        .replace(&format!("{:.0} FPS", parsed.fps), "")
                        .replace(&format!("{:.2} FPS", parsed.fps), "")
                        .replace(&format!("{:.3} FPS", parsed.fps), "");
                }
                cam_setting = cam_setting.trim().to_string();

                let mut prof: serde_json::Value = serde_json::from_slice(&prof).unwrap();
                *prof.get_mut("camera_brand")  .unwrap() = serde_json::Value::String(brand.clone());
                *prof.get_mut("camera_model")  .unwrap() = serde_json::Value::String(model.clone());
                *prof.get_mut("lens_model")    .unwrap() = serde_json::Value::String(lens_model.clone());
                *prof.get_mut("camera_setting").unwrap() = serde_json::Value::String(cam_setting);

                let parsed = LensProfile::from_json(&serde_json::to_string_pretty(&prof).unwrap()).unwrap();
                *prof.get_mut("name").unwrap() = serde_json::Value::String(parsed.get_name());
                let mut calibrated_by = prof.get("calibrated_by").and_then(|x| x.as_str().map(|x| x.to_string())).unwrap_or_default();
                if !calibrated_by.chars().all(|c| c.is_ascii()) {
                    // println!("Non-ascii author: {}", calibrated_by);
                    calibrated_by.clear();
                }

                let new_prof = serde_json::to_string_pretty(&prof).unwrap();
                //dbg!(new_prof);
                let mut new_filename = parsed.get_name().chars().filter(|c| c.is_ascii()).collect::<String>()
                    .replace("\n", "")
                    .replace("|", "_")
                    .replace("*", "_")
                    .replace(":", "_")
                    .replace("<", "")
                    .replace("\"", "")
                    .replace(">", "")
                    .replace("/", "")
                    .replace("\\", "")
                    .trim().to_string();

                let mut new_path = old_path.with_file_name(format!("{}.json", new_filename));
                let mut i = 2;
                if new_path != old_path {
                    if !calibrated_by.is_empty() && new_path.exists() {
                        new_filename.push_str(" - ");
                        new_filename.push_str(&calibrated_by);
                        new_path = old_path.with_file_name(format!("{}.json", new_filename));
                    }
                    while new_path.exists() {
                        new_path = old_path.with_file_name(format!("{} - {}.json", new_filename, i));
                        i += 1;
                    }
                }

                if std::fs::write(&new_path, new_prof).is_ok() {
                    if new_path != old_path {
                        if std::fs::remove_file(&old_path).is_err() {
                            println!("Remove error {:?}", old_path);
                        }
                    }
                } else {
                    println!("Write error {:?}", new_path);
                }
            }
        }
    }
}
