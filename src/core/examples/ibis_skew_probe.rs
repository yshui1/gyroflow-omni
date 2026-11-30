// How much the in-body stabilization's sensor roll is mis-undone on an anamorphic clip: the kernel works in the
// de-squeezed frame (`input_horizontal_stretch`), where a roll of the sensor - rigid in the squeezed sensor's pixels -
// is a rotation plus a shear. Prints the clip's stabilizer metadata and, over a range of frames, the error at the frame's
// corners of undoing the roll rigidly in the de-squeezed frame, against undoing it on the sensor.
// cargo run --release --example ibis_skew_probe -- <clip> <lens profile> <video width> <video height> <fps> [frames]
fn main() {
    use gyroflow_core::{ StabilizationManager, filesystem, telemetry_parser::util::VideoMetadata };
    let args: Vec<String> = std::env::args().collect();
    let (clip, lens) = (&args[1], &args[2]);
    let (vw, vh): (usize, usize) = (args[3].parse().unwrap(), args[4].parse().unwrap());
    let fps: f64 = { let r: Vec<f64> = args[5].split('/').map(|x| x.parse().unwrap()).collect(); if r.len() == 2 { r[0] / r[1] } else { r[0] } };
    let frames: usize = args.get(6).and_then(|x| x.parse().ok()).unwrap_or(300);

    let stab = StabilizationManager::default();
    let url = filesystem::path_to_url(clip);
    let mut file = std::fs::File::open(clip).unwrap();
    let size = file.metadata().unwrap().len();
    let md = VideoMetadata { width: vw, height: vh, fps, duration_s: frames as f64 / fps, rotation: 0 };
    stab.load_video_file(&mut file, size, &url, Some(md), false).unwrap();
    stab.load_lens_profile(lens).unwrap();
    let (h, v) = { let l = stab.lens.read(); (l.input_horizontal_stretch, l.input_vertical_stretch) };
    let (w, ht) = (vw as f64, vh as f64);
    println!("video {vw}x{vh}, lens stretch {h} x {v}, kernel frame {:.0}x{:.0}", w * h, ht * v);

    let gyro = stab.gyro.read();
    let md = gyro.file_metadata.read();
    let Some(is0) = md.camera_stab_at(0) else { println!("no in-body stabilization data"); return; };
    println!("sensor {:?} px, capture area {:?}, pixel pitch {:?} nm, offset {:.3} ms", is0.sensor_size, is0.crop_area, is0.pixel_pitch, is0.offset);
    let is_scale = (w / is0.crop_area.2 as f64 / is0.pixel_pitch.0 as f64, ht / is0.crop_area.3 as f64 / is0.pixel_pitch.1 as f64);
    println!("is_scale (video px per nm) {:.6e} x {:.6e}; squeezed sensor px aspect in video px {:.4}", is_scale.0, is_scale.1, is_scale.0 / is_scale.1);

    // Corners and edge midpoints of the de-squeezed frame, about its centre
    let (hw, hh) = (w * h / 2.0, ht * v / 2.0);
    let pts = [(-hw, -hh), (hw, -hh), (-hw, hh), (hw, hh), (0.0, -hh), (-hw, 0.0)];
    let mut stats = Vec::new();
    for f in 0..frames {
        let Some(is) = md.camera_stab_at(f) else { continue };
        let row = is.crop_area.1 as f64 + is.crop_area.3 as f64 / 2.0;
        let s = is.ibis_spline.interpolate(row + is.offset).unwrap_or_default();
        let a = (s.z / 1000.0).to_radians();
        let (sx_px, sy_px) = (s.x * is_scale.0, s.y * is_scale.1); // squeezed video px
        let (c, sn) = (a.cos(), a.sin());
        let mut err_rot: f64 = 0.0;
        for &(x, y) in &pts {
            // current: rigid rotation in the de-squeezed frame
            let cur = (c * x + sn * y, -sn * x + c * y);
            // sensor: squeeze, rotate, de-squeeze
            let (xs, ys) = (x / h, y / v);
            let sen = ((c * xs + sn * ys) * h, (-sn * xs + c * ys) * v);
            err_rot = err_rot.max(((cur.0 - sen.0).powi(2) + (cur.1 - sen.1).powi(2)).sqrt());
        }
        // horizontal shift: applied as squeezed px in the de-squeezed frame, short by the stretch
        let err_shift = (sx_px * h - sx_px).abs();
        stats.push((f, s.z / 1000.0, sx_px, sy_px, err_rot, err_shift));
    }
    let n = stats.len().max(1) as f64;
    let max = |k: fn(&(usize, f64, f64, f64, f64, f64)) -> f64| stats.iter().map(k).fold(0.0f64, |a, b| a.max(b.abs()));
    let mean = |k: fn(&(usize, f64, f64, f64, f64, f64)) -> f64| stats.iter().map(k).sum::<f64>() / n;
    println!("{} frames with data", stats.len());
    println!("roll deg: mean {:.4}, max |.| {:.4}", mean(|s| s.1), max(|s| s.1));
    println!("shift squeezed px: x max {:.2}, y max {:.2}", max(|s| s.2), max(|s| s.3));
    println!("corner error of the rigid de-squeezed roll (de-squeezed px): mean {:.2}, max {:.2}", mean(|s| s.4), max(|s| s.4));
    println!("x-shift shortfall (de-squeezed px): mean {:.2}, max {:.2}", mean(|s| s.5), max(|s| s.5));
    // frame-to-frame change: what reads as wobble
    let d = |k: fn(&(usize, f64, f64, f64, f64, f64)) -> f64| stats.windows(2).map(|w| (k(&w[1]) - k(&w[0])).abs()).fold(0.0f64, f64::max);
    println!("max frame-to-frame change: roll {:.4} deg, rot corner error {:.2} px, shift shortfall {:.2} px", d(|s| s.1), d(|s| s.4), d(|s| s.5));
    if std::env::var("DUMP").is_ok() {
        for s in &stats { println!("{}\t{:.4}\t{:.2}\t{:.2}\t{:.2}\t{:.2}", s.0, s.1, s.2, s.3, s.4, s.5); }
    }
}
