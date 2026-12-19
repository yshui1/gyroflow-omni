// What's left of the shake in the stabilized picture of a real clip, without and with the translation
// stabilized (`gyro_source::optical_translation`). The translation is measured from every other track and judged by the rest.
// Decodes with the `ffmpeg` in PATH.
// cargo run --release --example translation_probe -- <clip> <w> <h> <fps> <start s> <seconds> [lens profile]
fn main() {
    use gyroflow_core::{ StabilizationManager, filesystem, telemetry_parser::util::VideoMetadata };
    use gyroflow_core::stabilization::ComputeParams;
    use gyroflow_core::synchronization::optical_motion::{ self, OpticalMotionAnalysis };
    use std::collections::{ HashMap, HashSet };
    use std::io::Read;
    use std::sync::{ Arc, atomic::{ AtomicBool, Ordering::SeqCst } };
    use std::time::Instant;

    let args: Vec<String> = std::env::args().collect();
    let clip = &args[1];
    let (vw, vh): (usize, usize) = (args[2].parse().unwrap(), args[3].parse().unwrap());
    let fps: f64 = { let r: Vec<f64> = args[4].split('/').map(|x| x.parse().unwrap()).collect(); if r.len() == 2 { r[0] / r[1] } else { r[0] } };
    let (start, seconds): (f64, f64) = (args[5].parse().unwrap(), args[6].parse().unwrap());
    let total: f64 = std::env::var("DURATION").ok().and_then(|x| x.parse().ok()).unwrap_or(start + seconds);

    let stab = StabilizationManager::default();
    let mut file = std::fs::File::open(clip).unwrap();
    let size = file.metadata().unwrap().len();
    stab.load_video_file(&mut file, size, &filesystem::path_to_url(clip), Some(VideoMetadata { width: vw, height: vh, fps, duration_s: total, rotation: 0 }), false).unwrap();
    if let Some(lens) = args.get(7) { stab.load_lens_profile(lens).unwrap(); }
    // De-squeezed
    let (ow, oh) = { let l = stab.lens.read(); ((vw as f64 * l.input_horizontal_stretch.max(1.0)).round() as usize, (vh as f64 * l.input_vertical_stretch.max(1.0)).round() as usize) };
    stab.set_output_size(ow, oh);
    stab.set_trim_ranges(vec![(start / total, (start + seconds) / total)]);
    if let Some(i) = std::env::var("SMOOTHING").ok().and_then(|x| x.parse().ok()) { stab.set_smoothing_method(i); }
    {
        let gyro = stab.gyro.read();
        let md = gyro.file_metadata.read();
        println!("{:?}: {} orientations, stabilizer data of {} frames, mesh {}, readout {:.2} ms, smoothing {:?}", md.detected_source, gyro.quaternions.len(),
            md.camera_stab_data.len(), md.has_mesh_correction(), stab.params.read().frame_readout_time, stab.smoothing.read().current().get_name());
    }

    let (tw, th) = (960u32, ((vh as f64 * 960.0 / vw as f64 / 2.0).round() * 2.0) as u32);
    let mut analysis = OpticalMotionAnalysis::from_manager(&stab, Arc::new(AtomicBool::new(false))).unwrap();
    let raw = std::env::var("RAW").ok().map(|p| std::fs::read(p).unwrap());
    let (tw, th) = match &raw {
        Some(d) => (u32::from_le_bytes(d[4..8].try_into().unwrap()), u32::from_le_bytes(d[8..12].try_into().unwrap())),
        None => (tw, th)
    };
    let mut ffmpeg = std::process::Command::new("ffmpeg")
        .args(["-v", "error", "-ss", &format!("{start}"), "-i", clip, "-t", &format!("{seconds}"), "-vf", &format!("scale={tw}:{th}"), "-pix_fmt", "gray", "-f", "rawvideo", "-"])
        .args(if raw.is_some() { &["-version"][..] } else { &[] })
        .stdout(std::process::Stdio::piped()).spawn().unwrap();
    let mut out = ffmpeg.stdout.take().unwrap();
    let mut frame = vec![0u8; (tw * th) as usize];
    let first = (start * fps).ceil() as usize;
    let mut count = 0;
    if let Some(d) = &raw {
        for f in d.chunks_exact(12 + (tw * th) as usize).skip(first).take((seconds * fps) as usize) {
            analysis.feed_frame(((first + count) as f64 * 1e6 / fps).round() as i64, tw, th, tw as usize, &f[12..]).unwrap();
            count += 1;
        }
    }
    while raw.is_none() && out.read_exact(&mut frame).is_ok() {
        analysis.feed_frame(((first + count) as f64 * 1e6 / fps).round() as i64, tw, th, tw as usize, &frame).unwrap();
        count += 1;
    }
    drop(out);
    let _ = ffmpeg.kill();
    ffmpeg.wait().unwrap();
    let m = analysis.finish().unwrap();
    let frames: Vec<usize> = (first..first + count).collect();
    let points: Vec<Vec<(u32, f32, f32)>> = frames.iter().map(|f| m.points_at(*f).into_iter().map(|p| (p.0, p.1, p.2)).collect()).collect();
    // Judged by the tracks the translation isn't measured from
    let held_out: HashSet<u32> = points.iter().flatten().map(|p| p.0).filter(|id| id % 2 == 1).collect();
    println!("{count} frames, {} tracks, {} held out", points.iter().flatten().map(|p| p.0).collect::<HashSet<_>>().len(), held_out.len());
    let half = m.remeasure(held_out.clone(), || false).unwrap();
    stab.optical_correction_wanted.store(false, SeqCst);
    stab.set_optical_measurements(half).unwrap();

    let report = |name: &str| {
        let began = Instant::now();
        stab.recompute_blocking();
        let took = began.elapsed().as_secs_f64();
        let params = ComputeParams::from_manager(&stab);
        let placed: Vec<HashMap<u32, (f64, f64)>> = frames.iter().zip(&points).map(|(f, pts)| {
            let pts: Vec<_> = pts.iter().filter(|p| held_out.contains(&p.0)).collect();
            let at = optical_motion::to_output(&params, *f, &pts.iter().map(|p| (p.1, p.2)).collect::<Vec<_>>());
            pts.iter().zip(at).filter_map(|(p, at)| at.map(|a| (p.0, (a.0 as f64 * ow as f64, a.1 as f64 * oh as f64)))).collect()
        }).collect();
        // Where the picture is, from what most of it did between each two frames: shift, and size from how it spread
        let median = |mut v: Vec<f64>| { v.sort_by(f64::total_cmp); v.get(v.len() / 2).copied().unwrap_or(0.0) };
        let mut path = vec![[0.0f64; 3]];
        for w in placed.windows(2) {
            let moved: Vec<_> = w[0].iter().filter_map(|(id, a)| w[1].get(id).map(|b| (*a, *b))).collect();
            let (dx, dy) = (median(moved.iter().map(|(a, b)| b.0 - a.0).collect()), median(moved.iter().map(|(a, b)| b.1 - a.1).collect()));
            let grown = median(moved.iter().filter_map(|(a, b)| {
                let (x, y) = (a.0 - ow as f64 / 2.0, a.1 - oh as f64 / 2.0);
                let r = x.hypot(y);
                (r > oh as f64 * 0.15).then(|| ((b.0 - a.0 - dx) * x + (b.1 - a.1 - dy) * y) / (r * r))
            }).collect());
            let l = path[path.len() - 1];
            path.push([l[0] + dx, l[1] + dy, l[2] + grown]);
        }
        // Off its own straight line over a second either way: sway. Off the mean of its neighbours: jitter
        let off = |half: usize, axis: usize| -> f64 {
            let (mut sum, mut n) = (0.0, 0.0);
            for w in path.windows(2 * half + 1) {
                let mean = w.iter().map(|p| p[axis]).sum::<f64>() / w.len() as f64;
                sum += (w[half][axis] - mean).powi(2); n += 1.0;
            }
            if n > 0.0 { (sum / n as f64).sqrt() } else { f64::NAN }
        };
        let sway = (fps * 0.5).round() as usize;
        let fov = stab.params.read().fovs[first..(first + count).min(stab.params.read().fovs.len())].iter().copied().fold(f64::MAX, f64::min);
        println!("{name:<34} sway x {:6.2} y {:6.2} px, size {:.3}% bob {:.4}% | jitter x {:5.2} y {:5.2} px | zoom {:.1}% | recompute {took:.2} s", off(sway, 0), off(sway, 1), off(sway, 2) * 100.0, off((fps * 0.2).round() as usize, 2) * 100.0, off(1, 0), off(1, 1), 100.0 / fov);
    };
    report("without");
    stab.set_optical_translation_enabled(true);
    let began = Instant::now();
    if stab.optical_translation_unmeasured() { stab.measure_optical_translation().unwrap(); }
    println!("translation measured in {:.2} s", began.elapsed().as_secs_f64());
    let xy = gyroflow_core::gyro_source::OpticalTranslationSettings { along_axis: false, ..Default::default() };
    stab.set_optical_translation_settings(xy);
    report("translation x, y");
    stab.set_optical_translation_settings(Default::default());
    report("translation x, y, z");
    println!("{}", stab.optical_translation_info());
}
