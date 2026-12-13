//! Run control and UI snapshots, independent of JNI.

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::Ordering;

use serde_json::Value;
use slam_core::config::{Axis, Calibration, ImuMount, VinsSettings, run_config_yaml};
use slam_core::map::{LayerVersions, SlamMap};
use slam_core::pipeline::{PipelinePaths, SlamPipeline, stage_index};
use slam_core::rrd::{CameraModel, RrdRecorder};
use slam_core::session::{SessionFiles, SessionWriter};
use vins_sys::{Stage, VinsState};

use crate::boot_time_ns;
use crate::input::{FRAME_HEIGHT, FRAME_WIDTH, IMU_LOST_NS, Run, Shared, lock};

pub const VOCABULARY_FILE: &str = "brief_k10L6.bin";
pub const BRIEF_PATTERN_FILE: &str = "brief_pattern.yml";
pub const RUN_CONFIG_FILE: &str = "run_config.yaml";

/// Parameters of `Native.startRun`, as JSON.
struct StartRequest {
    calibration: Calibration,
    mount: ImuMount,
    settings: VinsSettings,
    rolling_shutter_tr_s: f64,
    vins_enabled: bool,
    files_dir: PathBuf,
    session_dir: Option<PathBuf>,
    rrd_path: Option<PathBuf>,
    meta_markdown: String,
    meta_json: Value,
    camera_info_json: String,
}

fn parse_request(json: &str) -> Result<StartRequest, String> {
    let value: Value = serde_json::from_str(json).map_err(|e| e.to_string())?;
    let text = |key: &str| {
        value[key]
            .as_str()
            .map(str::to_string)
            .ok_or_else(|| format!("missing {key}"))
    };
    let float = |v: &Value, key: &str| v[key].as_f64().ok_or_else(|| format!("missing {key}"));
    let axis =
        |key: &str| text(key).and_then(|name| Axis::parse(&name).ok_or_else(|| format!("bad {key} {name}")));
    let path = |key: &str| value[key].as_str().map(PathBuf::from);
    let offset = value["camera_in_imu_cm"]
        .as_array()
        .filter(|items| items.len() == 3)
        .ok_or("missing camera_in_imu_cm")?;
    let vins = &value["vins"];
    let defaults = VinsSettings::default();
    let settings = VinsSettings {
        freq: vins["freq"].as_u64().map_or(defaults.freq, |v| v as u32),
        max_cnt: vins["max_cnt"].as_u64().map_or(defaults.max_cnt, |v| v as u32),
        loop_closure: vins["loop_closure"].as_bool().unwrap_or(defaults.loop_closure),
        estimate_td: vins["estimate_td"].as_bool().unwrap_or(defaults.estimate_td),
        rolling_shutter: vins["rolling_shutter"]
            .as_bool()
            .unwrap_or(defaults.rolling_shutter),
        ..defaults
    };
    Ok(StartRequest {
        calibration: Calibration::from_yaml(&text("calibration_yaml")?)?,
        mount: ImuMount {
            imu_x: axis("imu_x")?,
            imu_y: axis("imu_y")?,
            camera_in_imu_cm: [0, 1, 2].map(|i| offset[i].as_f64().unwrap_or(0.0)),
        },
        settings,
        rolling_shutter_tr_s: float(&value, "rolling_shutter_tr_s")?,
        vins_enabled: value["vins_enabled"].as_bool().unwrap_or(true),
        files_dir: path("files_dir").ok_or("missing files_dir")?,
        session_dir: path("session_dir"),
        rrd_path: path("rrd_path"),
        meta_markdown: text("meta_markdown")?,
        meta_json: value["meta_json"].clone(),
        camera_info_json: value["camera_info_json"].as_str().unwrap_or("{}").to_string(),
    })
}

pub fn camera_model(calibration: &Calibration) -> CameraModel {
    let [fx, fy, cx, cy] = calibration.intrinsics.pinhole_approximation().map(|v| v as f32);
    CameraModel {
        focal: [fx, fy],
        principal_point: [cx, cy],
        resolution: [calibration.width as f32, calibration.height as f32],
    }
}

/// Starts a run; the slow parts (vocabulary loading) happen before the run
/// is published to the input thread.
pub fn start_run(shared: &Shared, json: &str) -> Result<CameraModel, String> {
    if lock(&shared.run).is_some() {
        return Err("a run is active".into());
    }
    let request = parse_request(json)?;
    if (
        request.calibration.width as usize,
        request.calibration.height as usize,
    ) != (FRAME_WIDTH, FRAME_HEIGHT)
    {
        return Err(format!(
            "calibration is for {}×{}, the stream is {FRAME_WIDTH}×{FRAME_HEIGHT}",
            request.calibration.width, request.calibration.height
        ));
    }
    let run_config = run_config_yaml(
        &request.calibration,
        &request.mount,
        &request.settings,
        request.rolling_shutter_tr_s,
    )?;
    let config_path = request.files_dir.join(RUN_CONFIG_FILE);
    std::fs::write(&config_path, &run_config).map_err(|e| format!("{}: {e}", config_path.display()))?;
    let camera = camera_model(&request.calibration);

    let meta_markdown = format!(
        "{}\n\n## Calibration ({})\n\n```yaml\n{}```\n\n## Run config\n\n```yaml\n{run_config}```\n",
        request.meta_markdown,
        request.calibration.origin.name(),
        request.calibration.to_yaml("current"),
    );
    let recorder = match &request.rrd_path {
        Some(path) => Some(Arc::new(RrdRecorder::start(path, &meta_markdown, camera)?)),
        None => None,
    };
    let session = match &request.session_dir {
        Some(dir) => {
            let mut meta = request.meta_json.clone();
            if !meta.is_object() {
                meta = Value::Object(Default::default());
            }
            meta["frame_width"] = FRAME_WIDTH.into();
            meta["frame_height"] = FRAME_HEIGHT.into();
            meta["started_boot_ns"] = boot_time_ns().into();
            meta["native"] = format!(
                "toy_slam_native {}, Rerun {}",
                crate::VERSION,
                crate::RERUN_VERSION
            )
            .into();
            let files = SessionFiles {
                camera_info_json: &request.camera_info_json,
                run_config_yaml: &run_config,
                meta_json: &serde_json::to_string_pretty(&meta).unwrap(),
            };
            Some(SessionWriter::start(dir, &files).map_err(|e| format!("{}: {e}", dir.display()))?)
        }
        None => None,
    };
    let pipeline = if request.vins_enabled {
        let paths = PipelinePaths {
            config: config_path,
            vocabulary: request.files_dir.join(VOCABULARY_FILE),
            brief_pattern: request.files_dir.join(BRIEF_PATTERN_FILE),
        };
        Some(SlamPipeline::start(&paths, recorder.clone())?)
    } else {
        None
    };
    *lock(&shared.run) = Some(Run {
        pipeline,
        session,
        recorder,
        started_ns: boot_time_ns(),
        preview: None,
    });
    Ok(camera)
}

pub fn stop_run(shared: &Shared) -> String {
    let Some(run) = lock(&shared.run).take() else {
        return "not running".into();
    };
    let mut parts = Vec::new();
    if let Some(pipeline) = &run.pipeline {
        let state = pipeline.state();
        parts.push(format!(
            "{} keyframes, {} loops, {} failures",
            state.map.keyframe_count(),
            state.map.loop_count(),
            state.failures
        ));
    }
    // The pipeline holds a recorder reference until it is dropped.
    drop(run.pipeline);
    if let Some(session) = run.session {
        let directory = session.directory().display().to_string();
        match session.stop() {
            Ok(summary) => parts.push(format!("session {directory}: {summary}")),
            Err(error) => parts.push(format!("session {directory} failed: {error}")),
        }
    }
    if let Some(recorder) = run.recorder {
        let result = Arc::try_unwrap(recorder)
            .map_err(|_| "recorder still in use".to_string())
            .and_then(RrdRecorder::stop);
        parts.push(match result {
            Ok(()) => ".rrd written".into(),
            Err(error) => format!(".rrd failed: {error}"),
        });
    }
    parts.push(format!(
        "{:.0} s",
        (boot_time_ns() - run.started_ns) as f64 * 1e-9
    ));
    parts.join(", ")
}

pub fn reset_slam(shared: &Shared) {
    if let Some(pipeline) = lock(&shared.run).as_mut().and_then(|run| run.pipeline.as_mut()) {
        pipeline.reset();
    }
}

/// Layout shared with `Native.kt` (`STATUS_*`).
pub fn status(shared: &Shared) -> (Vec<f64>, String) {
    let now_ns = boot_time_ns();
    let counters = &shared.counters;
    let mut values = vec![f64::NAN; STATUS_LEN];
    values[STATUS_RUN] = 0.0;
    values[STATUS_WAITING_FOR_SYNC] = f64::from(u8::from(lock(&shared.fit).is_none()));
    values[STATUS_IMU_LOST] = f64::from(u8::from(
        now_ns - counters.last_imu_sample_ns.load(Ordering::Relaxed) > IMU_LOST_NS,
    ));
    values[STATUS_FRAMES] = counters.frames.load(Ordering::Relaxed) as f64;
    values[STATUS_FRAMES_TO_VINS] = counters.frames_to_vins.load(Ordering::Relaxed) as f64;
    values[STATUS_FRAMES_DROPPED_VINS] = counters.frames_dropped_vins.load(Ordering::Relaxed) as f64;
    values[STATUS_DROPPED_INPUT] = counters.dropped_events.load(Ordering::Relaxed) as f64;
    let mut message = String::new();
    let run = lock(&shared.run);
    let Some(run) = run.as_ref() else {
        return (values, message);
    };
    values[STATUS_RUN] = if run.pipeline.is_some() { 1.0 } else { 2.0 };
    values[STATUS_ELAPSED_S] = (now_ns - run.started_ns) as f64 * 1e-9;
    if let Some(session) = &run.session {
        let c = session.counters();
        values[STATUS_SESSION_FRAMES] = c.frames_written.load(Ordering::Relaxed) as f64;
        values[STATUS_SESSION_DROPPED] = c.dropped_frames.load(Ordering::Relaxed) as f64;
    }
    if let Some(recorder) = &run.recorder {
        let c = recorder.counters();
        values[STATUS_RRD_DROPPED] =
            (c.dropped_images.load(Ordering::Relaxed) + c.dropped_events.load(Ordering::Relaxed)) as f64;
    }
    if let Some(pipeline) = &run.pipeline {
        let state = pipeline.state();
        values[STATUS_VINS_STATE] = match state.vins_state {
            VinsState::Initializing => 0.0,
            VinsState::Tracking => 1.0,
            VinsState::Failure => 2.0,
        };
        values[STATUS_FRAMES_TRACKED] = state.frames_tracked as f64;
        values[STATUS_FRAMES_ESTIMATED] = state.frames_estimated as f64;
        for (stage, index) in [
            (Stage::Tracker, STATUS_TRACKER_MS),
            (Stage::Estimator, STATUS_ESTIMATOR_MS),
            (Stage::Solver, STATUS_SOLVER_MS),
            (Stage::Marginalization, STATUS_MARGINALIZATION_MS),
            (Stage::Keyframe, STATUS_KEYFRAME_MS),
        ] {
            values[index] = state.timings_ms[stage_index(stage)];
        }
        values[STATUS_KEYFRAMES] = state.map.keyframe_count() as f64;
        values[STATUS_LOOPS] = state.map.loop_count() as f64;
        values[STATUS_MAP_POINTS] = state.map.point_count() as f64;
        values[STATUS_FAILURES] = f64::from(state.failures);
        if let Some(odometry) = &state.odometry {
            values[STATUS_TD_MS] = odometry.td * 1e3;
            values[STATUS_BA] = norm(odometry.acc_bias);
            values[STATUS_BG] = norm(odometry.gyr_bias);
        }
        if let Some((t, _)) = state.map.current_pose() {
            values[STATUS_POSE_LATENCY_MS] = (now_ns as f64 - t * 1e9) * 1e-6;
        }
        message.clone_from(&state.status_message);
    }
    (values, message)
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

pub const STATUS_RUN: usize = 0;
pub const STATUS_VINS_STATE: usize = 1;
pub const STATUS_WAITING_FOR_SYNC: usize = 2;
pub const STATUS_IMU_LOST: usize = 3;
pub const STATUS_ELAPSED_S: usize = 4;
pub const STATUS_FRAMES: usize = 5;
pub const STATUS_FRAMES_TO_VINS: usize = 6;
pub const STATUS_FRAMES_TRACKED: usize = 7;
pub const STATUS_FRAMES_ESTIMATED: usize = 8;
pub const STATUS_TRACKER_MS: usize = 9;
pub const STATUS_ESTIMATOR_MS: usize = 10;
pub const STATUS_SOLVER_MS: usize = 11;
pub const STATUS_MARGINALIZATION_MS: usize = 12;
pub const STATUS_KEYFRAME_MS: usize = 13;
pub const STATUS_KEYFRAMES: usize = 14;
pub const STATUS_LOOPS: usize = 15;
pub const STATUS_MAP_POINTS: usize = 16;
pub const STATUS_FAILURES: usize = 17;
pub const STATUS_TD_MS: usize = 18;
pub const STATUS_BA: usize = 19;
pub const STATUS_BG: usize = 20;
pub const STATUS_POSE_LATENCY_MS: usize = 21;
pub const STATUS_SESSION_FRAMES: usize = 22;
pub const STATUS_SESSION_DROPPED: usize = 23;
pub const STATUS_RRD_DROPPED: usize = 24;
pub const STATUS_FRAMES_DROPPED_VINS: usize = 25;
pub const STATUS_DROPPED_INPUT: usize = 26;
pub const STATUS_LEN: usize = 27;

/// Layers of the 3D view, in `Native.fill3d` order.
pub const LAYER_ODOMETRY: usize = 0;
pub const LAYER_CORRECTED: usize = 1;
pub const LAYER_MAP_POINTS: usize = 2;
pub const LAYER_WINDOW_POINTS: usize = 3;
pub const LAYER_LOOPS: usize = 4;
pub const LAYER_COUNT: usize = 5;

pub fn layer_versions(map: &SlamMap) -> [u64; LAYER_COUNT] {
    let LayerVersions {
        odometry_path,
        corrected_path,
        map_points,
        window_points,
        loops,
    } = map.versions();
    [odometry_path, corrected_path, map_points, window_points, loops]
}

/// xyz vertices; paths and loop edges as line-list pairs (GL_LINES).
pub fn layer_vertices(map: &SlamMap, layer: usize) -> Vec<[f32; 3]> {
    let strip_to_lines = |strip: &[[f32; 3]], out: &mut Vec<[f32; 3]>| {
        for pair in strip.windows(2) {
            out.extend_from_slice(pair);
        }
    };
    let mut out = Vec::new();
    match layer {
        LAYER_ODOMETRY => {
            for segment in map.odometry_path() {
                strip_to_lines(segment, &mut out);
            }
        }
        LAYER_CORRECTED => strip_to_lines(&map.corrected_path(), &mut out),
        LAYER_MAP_POINTS => out = map.map_points(),
        LAYER_WINDOW_POINTS => out = map.window_points(),
        LAYER_LOOPS => {
            for (a, b) in map.loop_edges() {
                out.push(a);
                out.push(b);
            }
        }
        _ => {}
    }
    out
}

/// Camera-to-world matrix (column-major), for the frustum and "follow".
pub fn camera_matrix(map: &SlamMap) -> Option<[f32; 16]> {
    let pose = map.current_camera_pose()?;
    let rotation = pose.rotation.as_quat();
    let matrix = glam::Mat4::from_rotation_translation(rotation, pose.translation.as_vec3());
    Some(matrix.to_cols_array())
}
