//! Offline VINS runs (EuRoC, session replay): trajectories, `.rrd` and a
//! timing summary.

use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use imu_pipeline::ImuSample;
use slam_core::config::{load_yaml, number};
use slam_core::map::Transform;
use slam_core::pipeline::{PipelinePaths, SlamPipeline, stage_index};
use slam_core::rrd::{CameraModel, RrdEvent, RrdRecorder};
use slam_core::session::Session;
use vins_sys::{Pose, Stage};

/// IMU samples are pushed this far ahead of each image, so the estimator never
/// waits for IMU data while the image push blocks.
const IMU_LOOKAHEAD_NS: i64 = 200_000_000;

pub struct SupportFiles {
    pub vocabulary: PathBuf,
    pub brief_pattern: PathBuf,
}

/// (time ns, pixels, width, height)
type Frame = (i64, Vec<u8>, usize, usize);

/// Gray frame source of an offline run.
trait Frames {
    fn next_frame(&mut self) -> Option<Result<Frame, String>>;
}

pub fn euroc(dataset: &Path, config: &Path, out: &Path, support: &SupportFiles) -> Result<(), String> {
    let mav = dataset.join("mav0");
    let imu = read_euroc_imu(&mav.join("imu0/data.csv"))?;
    let images = read_euroc_images(&mav.join("cam0"))?;
    println!("EuRoC: {} images, {} IMU samples", images.len(), imu.len());
    let mut frames = EurocFrames {
        images: images.into_iter(),
    };
    run_offline(config, out, "vins.rrd", "EuRoC", &imu, &mut frames, support)
}

pub fn replay(
    session_dir: &Path,
    config: Option<&Path>,
    every_frame: bool,
    out: &Path,
    support: &SupportFiles,
) -> Result<(), String> {
    let session = Session::open(session_dir)?;
    let config = config.map_or_else(|| session.run_config_path(), Path::to_path_buf);
    let imu = session.imu.clone();
    let frames: Vec<_> = session
        .frames
        .iter()
        .filter(|frame| every_frame || frame.vins_processed)
        .copied()
        .collect();
    println!(
        "session: {} of {} frames, {} IMU samples",
        frames.len(),
        session.frames.len(),
        imu.len()
    );
    let mut source = SessionFrames {
        session,
        frames: frames.into_iter(),
    };
    run_offline(&config, out, "replay.rrd", "replay", &imu, &mut source, support)
}

struct EurocFrames {
    images: std::vec::IntoIter<(i64, PathBuf)>,
}

impl Frames for EurocFrames {
    fn next_frame(&mut self) -> Option<Result<Frame, String>> {
        let (t_ns, path) = self.images.next()?;
        Some(read_gray_png(&path).map(|(pixels, width, height)| (t_ns, pixels, width, height)))
    }
}

struct SessionFrames {
    session: Session,
    frames: std::vec::IntoIter<slam_core::session::FrameRecord>,
}

impl Frames for SessionFrames {
    fn next_frame(&mut self) -> Option<Result<Frame, String>> {
        let frame = self.frames.next()?;
        let mut pixels = Vec::new();
        Some(
            self.session
                .read_frame(&frame, &mut pixels)
                .map(|()| (frame.t_ns, pixels, self.session.width, self.session.height))
                .map_err(|error| error.to_string()),
        )
    }
}

fn run_offline(
    config: &Path,
    out: &Path,
    rrd_name: &str,
    title: &str,
    imu: &[ImuSample],
    frames: &mut dyn Frames,
    support: &SupportFiles,
) -> Result<(), String> {
    fs::create_dir_all(out).map_err(|e| format!("{}: {e}", out.display()))?;
    let config_text = fs::read_to_string(config).map_err(|e| format!("{}: {e}", config.display()))?;
    let camera = camera_model(&config_text)?;
    let meta = format!(
        "# toy_slam {title}\n\n- config: `{}`\n\n```yaml\n{config_text}\n```\n",
        config.display()
    );
    let recorder = Arc::new(RrdRecorder::start(&out.join(rrd_name), &meta, camera)?);
    let paths = PipelinePaths {
        config: config.to_path_buf(),
        vocabulary: support.vocabulary.clone(),
        brief_pattern: support.brief_pattern.clone(),
    };
    let pipeline = SlamPipeline::start(&paths, Some(Arc::clone(&recorder)))?;

    let started = Instant::now();
    let mut imu_index = 0;
    let mut frame_count = 0usize;
    let mut first_t_ns = None;
    let mut last_t_ns = 0;
    while let Some(frame) = frames.next_frame() {
        let (t_ns, pixels, width, height) = frame?;
        while imu_index < imu.len() && imu[imu_index].t_ns <= t_ns + IMU_LOOKAHEAD_NS {
            pipeline.push_imu(&imu[imu_index]);
            recorder.send(RrdEvent::Imu(imu[imu_index]));
            imu_index += 1;
        }
        pipeline.push_frame(t_ns, &pixels, width, height, width, true);
        first_t_ns.get_or_insert(t_ns);
        last_t_ns = t_ns;
        frame_count += 1;
        if frame_count.is_multiple_of(500) {
            println!("{frame_count} frames, {:.1} s", started.elapsed().as_secs_f64());
        }
    }
    for sample in &imu[imu_index..] {
        pipeline.push_imu(sample);
    }
    pipeline.flush();
    let wall_s = started.elapsed().as_secs_f64();

    let summary = {
        let state = pipeline.state();
        write_tum(
            &out.join("trajectory.tum"),
            state.map.keyframe_poses().map(|(_, t, pose)| (t, pose)),
        )?;
        write_tum(
            &out.join("odometry.tum"),
            state
                .trajectory
                .iter()
                .map(|(t, pose)| (*t, Transform::from_pose(pose))),
        )?;
        let duration_s = (last_t_ns - first_t_ns.unwrap_or(last_t_ns)) as f64 * 1e-9;
        let mut summary = format!(
            "{frame_count} frames, {duration_s:.1} s of data in {wall_s:.1} s ({:.2}× real time)\n\
             state {:?}, {} failures, {} keyframes, {} loops, {} map points\n",
            duration_s / wall_s,
            state.vins_state,
            state.failures,
            state.map.keyframe_count(),
            state.map.loop_count(),
            state.map.point_count()
        );
        for (stage, name) in [
            (Stage::Tracker, "tracker"),
            (Stage::Estimator, "estimator"),
            (Stage::Solver, "solver"),
            (Stage::Marginalization, "marginalization"),
            (Stage::Keyframe, "keyframe + loop detection"),
            (Stage::PoseGraph, "pose graph"),
        ] {
            let stats = &state.timing_stats[stage_index(stage)];
            writeln!(
                summary,
                "  {name:<26} n={:<6} mean {:7.2} ms  p50 {:7.2}  p95 {:7.2}  max {:7.2}",
                stats.count,
                stats.mean_ms(),
                stats.percentile_ms(0.5),
                stats.percentile_ms(0.95),
                stats.max_ms
            )
            .unwrap();
        }
        summary
    };
    drop(pipeline);
    Arc::try_unwrap(recorder)
        .map_err(|_| "recorder still in use".to_string())?
        .stop()?;
    print!("{summary}");
    fs::write(out.join("summary.txt"), &summary).map_err(|e| e.to_string())?;
    println!("wrote {}", out.display());
    Ok(())
}

/// Pinhole approximation from a VINS config, for the `.rrd` frustum.
fn camera_model(config_text: &str) -> Result<CameraModel, String> {
    let doc = load_yaml(config_text)?;
    let projection = &doc["projection_parameters"];
    let get = |key: &str| {
        number(&projection[key])
            .map(|value| value as f32)
            .ok_or_else(|| format!("config: missing projection_parameters/{key}"))
    };
    let (fx, fy, cx, cy) = match doc["model_type"].as_str() {
        Some("KANNALA_BRANDT") => (get("mu")?, get("mv")?, get("u0")?, get("v0")?),
        _ => (get("fx")?, get("fy")?, get("cx")?, get("cy")?),
    };
    let width = number(&doc["image_width"]).ok_or("config: missing image_width")? as f32;
    let height = number(&doc["image_height"]).ok_or("config: missing image_height")? as f32;
    Ok(CameraModel {
        focal: [fx, fy],
        principal_point: [cx, cy],
        resolution: [width, height],
    })
}

/// `t x y z qx qy qz qw`
fn write_tum(path: &Path, poses: impl Iterator<Item = (f64, Transform)>) -> Result<(), String> {
    let write = || -> std::io::Result<()> {
        let mut file = BufWriter::new(File::create(path)?);
        for (t, transform) in poses {
            let Pose { position, rotation } = transform.to_pose();
            let [w, x, y, z] = rotation;
            writeln!(
                file,
                "{t:.9} {} {} {} {x} {y} {z} {w}",
                position[0], position[1], position[2]
            )?;
        }
        file.flush()
    };
    write().map_err(|e| format!("{}: {e}", path.display()))
}

fn csv_rows(path: &Path) -> Result<Vec<Vec<String>>, String> {
    let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut rows = Vec::new();
    for line in BufReader::new(file).lines() {
        let line = line.map_err(|e| format!("{}: {e}", path.display()))?;
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        rows.push(line.split(',').map(|field| field.trim().to_string()).collect());
    }
    Ok(rows)
}

/// `timestamp [ns], w_x, w_y, w_z, a_x, a_y, a_z`
fn read_euroc_imu(path: &Path) -> Result<Vec<ImuSample>, String> {
    csv_rows(path)?
        .iter()
        .map(|row| {
            let values: Vec<f64> = row[1..7]
                .iter()
                .map(|value| {
                    value
                        .parse()
                        .map_err(|_| format!("{}: bad number {value}", path.display()))
                })
                .collect::<Result<_, _>>()?;
            Ok(ImuSample {
                t_ns: row[0]
                    .parse()
                    .map_err(|_| format!("{}: bad timestamp", path.display()))?,
                gyr: [values[0], values[1], values[2]],
                acc: [values[3], values[4], values[5]],
            })
        })
        .collect()
}

fn read_euroc_images(cam: &Path) -> Result<Vec<(i64, PathBuf)>, String> {
    csv_rows(&cam.join("data.csv"))?
        .iter()
        .map(|row| {
            let t_ns = row[0]
                .parse()
                .map_err(|_| format!("bad image timestamp {}", row[0]))?;
            Ok((t_ns, cam.join("data").join(&row[1])))
        })
        .collect()
}

fn read_gray_png(path: &Path) -> Result<(Vec<u8>, usize, usize), String> {
    let error = |e: &dyn std::fmt::Display| format!("{}: {e}", path.display());
    let file = File::open(path).map_err(|e| error(&e))?;
    let mut reader = png::Decoder::new(BufReader::new(file))
        .read_info()
        .map_err(|e| error(&e))?;
    let mut pixels = vec![
        0;
        reader
            .output_buffer_size()
            .ok_or_else(|| error(&"image too large"))?
    ];
    let info = reader.next_frame(&mut pixels).map_err(|e| error(&e))?;
    if info.color_type != png::ColorType::Grayscale || info.bit_depth != png::BitDepth::Eight {
        return Err(error(&"not 8-bit grayscale"));
    }
    pixels.truncate(info.buffer_size());
    Ok((pixels, info.width as usize, info.height as usize))
}
