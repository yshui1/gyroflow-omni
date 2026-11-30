// The motion of the scene left in the stabilized output: features tracked between consecutive frames of a raw dump of
// gray frames (`xocn-dump`), each mapped through the whole stabilization (lens, smoothed rotation, rolling shutter, in-body
// stabilization undone) into the output frame. Per second: the median shift of a frame's features against the one
// before (what's left of the shake, over the tracker's two frames) and the spread around it (what isn't one shift: jello, parallax, lens errors).
// cargo run --release --features use-opencv --example stab_residual -- <clip> <lens profile> <frames.raw> <video w> <video h> <fps> [readout ms]
#[cfg(not(feature = "use-opencv"))]
fn main() { eprintln!("needs --features use-opencv"); }

#[cfg(feature = "use-opencv")]
fn main() {
    use gyroflow_core::{ StabilizationManager, filesystem, telemetry_parser::util::VideoMetadata };
    use gyroflow_core::calibration::gyro_scene;
    use gyroflow_core::stabilization::{ ComputeParams, undistort_points_with_rolling_shutter };
    use gyroflow_core::synchronization::optical_motion::KltDevice;
    use std::io::Read;
    let args: Vec<String> = std::env::args().collect();
    let (clip, lens, raw) = (&args[1], &args[2], &args[3]);
    let (vw, vh): (usize, usize) = (args[4].parse().unwrap(), args[5].parse().unwrap());
    let fps: f64 = { let r: Vec<f64> = args[6].split('/').map(|x| x.parse().unwrap()).collect(); if r.len() == 2 { r[0] / r[1] } else { r[0] } };
    let readout: Option<f64> = args.get(7).and_then(|x| x.parse().ok());

    let mut data = Vec::new();
    std::fs::File::open(raw).unwrap().read_to_end(&mut data).unwrap();
    let header = |o: usize, i: usize| i32::from_le_bytes(data[o + i * 4..o + i * 4 + 4].try_into().unwrap());
    let (tw, th) = (header(0, 1) as u32, header(0, 2) as u32);
    let frame_bytes = 12 + (tw * th) as usize;
    let frames = data.len() / frame_bytes;

    let stab = StabilizationManager::default();
    let url = filesystem::path_to_url(clip);
    let mut file = std::fs::File::open(clip).unwrap();
    let size = file.metadata().unwrap().len();
    let md = VideoMetadata { width: vw, height: vh, fps, duration_s: frames as f64 / fps, rotation: 0 };
    stab.load_video_file(&mut file, size, &url, Some(md), false).unwrap();
    stab.load_lens_profile(lens).unwrap();
    // LENS_F=fx,fy: the profile's focal lengths, in its calibration pixels
    if let Ok(f) = std::env::var("LENS_F") {
        let v: Vec<f64> = f.split(',').map(|x| x.parse().unwrap()).collect();
        let mut l = stab.lens.write();
        if l.fisheye_params.camera_matrix.len() >= 2 { l.fisheye_params.camera_matrix[0][0] = v[0]; l.fisheye_params.camera_matrix[1][1] = v[1]; }
        drop(l);
        stab.invalidate_zooming();
    }
    println!("lens f {:?}", stab.lens.read().fisheye_params.camera_matrix.iter().take(2).map(|r| r.clone()).collect::<Vec<_>>());
    println!("readout from the clip/profile: {:.3} ms", stab.params.read().frame_readout_time);
    if let Some(r) = readout { stab.params.write().frame_readout_time = r; }
    let (sw, sh) = ((vw as f64 * stab.lens.read().input_horizontal_stretch).round() as usize, vh);
    stab.set_output_size(sw, sh);
    // SMOOTHING=<index>: 0 none, 1 default, 2 optimal, 3 plain, 4 fixed
    if let Some(i) = std::env::var("SMOOTHING").ok().and_then(|x| x.parse().ok()) { stab.set_smoothing_method(i); }
    println!("smoothing: {}", stab.smoothing.read().current().get_name());
    stab.recompute_blocking();

    let mut tracker = gyro_scene::SceneTracker::new(KltDevice::Gpu(None), (tw, th), fps);
    for i in 0..frames {
        let o = i * frame_bytes;
        let frame = header(o, 0) as usize;
        tracker.feed(frame, (frame as f64 / fps * 1_000_000.0).round() as i64, &data[o + 12..o + frame_bytes]);
    }
    let params = ComputeParams::from_manager(&stab);
    let (kx, ky) = (vw as f32 / tw as f32, vh as f32 / th as f32);
    let map = |frame: usize, pts: &[(f32, f32)]| -> Vec<(f32, f32)> {
        let pts: Vec<(f32, f32)> = pts.iter().map(|p| (p.0 * kx, p.1 * ky)).collect();
        undistort_points_with_rolling_shutter(&pts, frame as f64 * 1000.0 / fps, Some(frame), &params, 1.0, false, false)
    };
    let med = |mut v: Vec<f32>| -> f32 { if v.is_empty() { return f32::NAN; } v.sort_by(|a, b| a.total_cmp(b)); v[v.len() / 2] };
    // per frame pair: median shift vector and the median distance of the features from it, in output px (de-squeezed)
    let mut per: Vec<(usize, f32, f32, f32)> = Vec::new();
    for p in tracker.pairs.iter().filter(|p| p.frames.1 > p.frames.0) {
        let (a, b) = (map(p.frames.0, &p.a), map(p.frames.1, &p.b));
        let d: Vec<(f32, f32)> = a.iter().zip(&b).filter(|(a, b)| a.0.is_finite() && b.0.is_finite() && a.0 > -1e5 && b.0 > -1e5).map(|(a, b)| (b.0 - a.0, b.1 - a.1)).collect();
        if d.len() < 20 { continue; }
        let (mx, my) = (med(d.iter().map(|x| x.0).collect()), med(d.iter().map(|x| x.1).collect()));
        let spread = med(d.iter().map(|x| ((x.0 - mx).powi(2) + (x.1 - my).powi(2)).sqrt()).collect());
        per.push((p.frames.0, mx, my, spread));
    }
    // the shake: the frame-to-frame shift minus its own 1 s running mean (a slow pan is what the smoothing keeps)
    let n = per.len();
    let win = fps.round() as usize / 2;
    let hp: Vec<(usize, f32, f32, f32)> = (0..n).map(|i| {
        let (lo, hi) = (i.saturating_sub(win), (i + win + 1).min(n));
        let (sx, sy) = per[lo..hi].iter().fold((0.0, 0.0), |s, x| (s.0 + x.1, s.1 + x.2));
        let c = (hi - lo) as f32;
        (per[i].0, per[i].1 - sx / c, per[i].2 - sy / c, per[i].3)
    }).collect();
    println!("sec\tjitter x\tjitter y\tspread (rms over frames, output px of {sw}x{sh})");
    let secs = (frames as f64 / fps).ceil() as usize;
    let rms = |v: &[f32]| (v.iter().map(|x| x * x).sum::<f32>() / v.len().max(1) as f32).sqrt();
    for s in 0..secs {
        let w: Vec<_> = hp.iter().filter(|x| (x.0 as f64 / fps) as usize == s).collect();
        if w.is_empty() { continue; }
        println!("{s}\t{:.2}\t{:.2}\t{:.2}", rms(&w.iter().map(|x| x.1).collect::<Vec<_>>()), rms(&w.iter().map(|x| x.2).collect::<Vec<_>>()), rms(&w.iter().map(|x| x.3).collect::<Vec<_>>()));
    }
    let part = |a: f64, b: f64| { let w: Vec<_> = hp.iter().filter(|x| { let t = x.0 as f64 / fps; t >= a && t < b }).collect();
        (rms(&w.iter().map(|x| x.1).collect::<Vec<_>>()), rms(&w.iter().map(|x| x.2).collect::<Vec<_>>()), rms(&w.iter().map(|x| x.3).collect::<Vec<_>>())) };
    let t = frames as f64 / fps;
    println!("first 10 s: {:?}\nlast 10 s: {:?}\nall: {:?}", part(0.0, 10.0), part(t - 10.0, t), part(0.0, t));
}
