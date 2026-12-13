//! Rerun recording of the inputs and the SLAM state. One thread owns the
//! `RecordingStream`; producers send events over a bounded channel and never
//! block (overflowing events are dropped and counted, images first).

use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::thread::JoinHandle;
use std::time::Duration;

use imu_pipeline::ImuSample;
use vins_sys::{Stage, TrackedFeature, VinsEvent};

use crate::map::{SlamMap, Transform};

pub const APPLICATION_ID: &str = "toy_slam";
const CHANNEL_CAPACITY: usize = 2048;
const IMAGE_QUEUE_LIMIT: usize = CHANNEL_CAPACITY / 2;
const JPEG_QUALITY: u8 = 75;
const BODY_PERIOD_NS: i64 = 33_000_000;
const ODOMETRY_PATH_PERIOD_NS: i64 = 1_000_000_000;
const BOOT_TIME: &str = "boot_time";
const FRAME_NR: &str = "frame_nr";

#[derive(Clone, Debug, PartialEq)]
pub struct GrayImage {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<u8>,
}

/// Pinhole approximation of the camera at full stream resolution, for
/// drawing the frustum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraModel {
    pub focal: [f32; 2],
    pub principal_point: [f32; 2],
    pub resolution: [f32; 2],
}

pub enum RrdEvent {
    Vins(VinsEvent),
    /// A frame the estimator processed, downscaled by `scale`; features in
    /// full-resolution pixels.
    ProcessedFrame {
        t_ns: i64,
        image: GrayImage,
        scale: f32,
        features: Vec<TrackedFeature>,
    },
    Imu(ImuSample),
    Temperature {
        t_ns: i64,
        celsius: f64,
    },
    Sync {
        t_ns: i64,
        offset_ms: f64,
        drift_ppm: f64,
        residual_ms: f64,
    },
    /// `/perf/<name>`.
    Perf {
        t_ns: i64,
        name: &'static str,
        value: f64,
    },
    Status {
        t_ns: i64,
        text: String,
    },
}

#[derive(Debug, Default)]
pub struct RrdCounters {
    pub dropped_images: AtomicU64,
    pub dropped_events: AtomicU64,
}

pub struct RrdRecorder {
    sender: SyncSender<RrdEvent>,
    queued: Arc<AtomicUsize>,
    counters: Arc<RrdCounters>,
    thread: JoinHandle<Result<(), String>>,
}

impl RrdRecorder {
    pub fn start(path: &Path, meta_markdown: &str, camera: CameraModel) -> Result<Self, String> {
        let stream = rerun::RecordingStreamBuilder::new(APPLICATION_ID)
            .save(path)
            .map_err(|error| format!("cannot create {}: {error}", path.display()))?;
        log_static(&stream, meta_markdown).map_err(|error| error.to_string())?;
        let (sender, receiver) = sync_channel(CHANNEL_CAPACITY);
        let queued = Arc::new(AtomicUsize::new(0));
        let counters = Arc::new(RrdCounters::default());
        let mut state = RecorderThread {
            stream,
            receiver,
            queued: Arc::clone(&queued),
            map: SlamMap::default(),
            camera,
            last_t_ns: 0,
            next_body_ns: 0,
            next_odometry_path_ns: 0,
            frame_nr: 0,
            last_extrinsic: None,
        };
        let thread = std::thread::Builder::new()
            .name("rrd_recorder".into())
            .spawn(move || state.run())
            .map_err(|error| format!("cannot start recorder thread: {error}"))?;
        Ok(Self {
            sender,
            queued,
            counters,
            thread,
        })
    }

    pub fn counters(&self) -> &RrdCounters {
        &self.counters
    }

    /// Never blocks.
    pub fn send(&self, event: RrdEvent) {
        let is_image = matches!(event, RrdEvent::ProcessedFrame { .. });
        if is_image && self.queued.load(Ordering::Relaxed) >= IMAGE_QUEUE_LIMIT {
            self.counters.dropped_images.fetch_add(1, Ordering::Relaxed);
            return;
        }
        self.queued.fetch_add(1, Ordering::Relaxed);
        if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) = self.sender.try_send(event) {
            self.queued.fetch_sub(1, Ordering::Relaxed);
            let counter = if is_image {
                &self.counters.dropped_images
            } else {
                &self.counters.dropped_events
            };
            counter.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Flushes and closes the file.
    pub fn stop(self) -> Result<(), String> {
        drop(self.sender);
        self.thread
            .join()
            .unwrap_or_else(|_| Err("rrd recorder panicked".into()))
    }
}

fn log_static(stream: &rerun::RecordingStream, meta_markdown: &str) -> rerun::RecordingStreamResult<()> {
    stream.log_static(
        "meta",
        &rerun::TextDocument::new(meta_markdown).with_media_type(rerun::MediaType::markdown()),
    )?;
    stream.log_static("world", &rerun::ViewCoordinates::RIGHT_HAND_Z_UP())?;
    for entity in ["imu/accel", "imu/gyro", "est/ba", "est/bg"] {
        stream.log_static(entity, &rerun::SeriesLines::new().with_names(["x", "y", "z"]))?;
    }
    Ok(())
}

struct RecorderThread {
    stream: rerun::RecordingStream,
    receiver: Receiver<RrdEvent>,
    queued: Arc<AtomicUsize>,
    /// Mirror of the SLAM state, for the derived entities.
    map: SlamMap,
    camera: CameraModel,
    last_t_ns: i64,
    next_body_ns: i64,
    next_odometry_path_ns: i64,
    frame_nr: i64,
    last_extrinsic: Option<Transform>,
}

fn seconds_to_ns(t: f64) -> i64 {
    (t * 1e9).round() as i64
}

fn rerun_transform(transform: &Transform) -> rerun::Transform3D {
    let t = transform.translation.as_vec3();
    let q = transform.rotation.as_quat();
    rerun::Transform3D::from_translation_rotation(
        [t.x, t.y, t.z],
        rerun::Quaternion::from_xyzw([q.x, q.y, q.z, q.w]),
    )
}

fn track_color(track_count: i32) -> rerun::Color {
    // Blue for new tracks, red for long ones (as upstream's track image).
    let ratio = (track_count as f32 / 20.0).min(1.0);
    rerun::Color::from_rgb((255.0 * ratio) as u8, 0, (255.0 * (1.0 - ratio)) as u8)
}

impl RecorderThread {
    fn run(&mut self) -> Result<(), String> {
        while let Ok(event) = self.receiver.recv() {
            self.queued.fetch_sub(1, Ordering::Relaxed);
            if let Err(error) = self.log_event(event) {
                log::warn!("rrd recorder: {error}");
            }
        }
        self.stream.flush_blocking().map_err(|error| error.to_string())
    }

    fn set_time(&mut self, t_ns: i64) {
        self.last_t_ns = t_ns;
        self.stream.reset_time();
        self.stream
            .set_time(BOOT_TIME, Duration::from_nanos(t_ns.max(0) as u64));
    }

    fn scalars(&self, entity: &str, values: &[f64]) -> rerun::RecordingStreamResult<()> {
        self.stream
            .log(entity, &rerun::Scalars::new(values.iter().copied()))
    }

    fn log_event(&mut self, event: RrdEvent) -> Result<(), Box<dyn std::error::Error>> {
        match event {
            RrdEvent::Vins(event) => self.log_vins(event)?,
            RrdEvent::ProcessedFrame {
                t_ns,
                image,
                scale,
                features,
            } => {
                self.set_time(t_ns);
                self.stream.set_time_sequence(FRAME_NR, self.frame_nr);
                self.frame_nr += 1;
                let mut jpeg = Vec::new();
                jpeg_encoder::Encoder::new(&mut jpeg, JPEG_QUALITY).encode(
                    &image.pixels,
                    image.width as u16,
                    image.height as u16,
                    jpeg_encoder::ColorType::Luma,
                )?;
                self.stream.log(
                    "world/body/cam/image",
                    &rerun::EncodedImage::from_file_contents(jpeg).with_media_type(rerun::MediaType::jpeg()),
                )?;
                let positions = features
                    .iter()
                    .map(|feature| [feature.pixel[0] * scale, feature.pixel[1] * scale]);
                let colors = features.iter().map(|feature| track_color(feature.track_count));
                self.stream.log(
                    "world/body/cam/image/tracks",
                    &rerun::Points2D::new(positions)
                        .with_colors(colors)
                        .with_radii([1.5]),
                )?;
            }
            RrdEvent::Imu(sample) => {
                self.set_time(sample.t_ns);
                self.scalars("imu/accel", &sample.acc)?;
                self.scalars("imu/gyro", &sample.gyr)?;
            }
            RrdEvent::Temperature { t_ns, celsius } => {
                self.set_time(t_ns);
                self.scalars("imu/temperature", &[celsius])?;
            }
            RrdEvent::Sync {
                t_ns,
                offset_ms,
                drift_ppm,
                residual_ms,
            } => {
                self.set_time(t_ns);
                self.scalars("sync/offset_ms", &[offset_ms])?;
                self.scalars("sync/drift_ppm", &[drift_ppm])?;
                self.scalars("sync/residual_ms", &[residual_ms])?;
            }
            RrdEvent::Perf { t_ns, name, value } => {
                self.set_time(t_ns);
                self.scalars(&format!("perf/{name}"), &[value])?;
            }
            RrdEvent::Status { t_ns, text } => {
                self.set_time(t_ns);
                self.stream.log("status", &rerun::TextLog::new(text))?;
            }
        }
        Ok(())
    }

    fn log_vins(&mut self, event: VinsEvent) -> rerun::RecordingStreamResult<()> {
        match event {
            VinsEvent::Features { .. } => {}
            VinsEvent::ImuPose { t, pose, .. } => {
                self.map.set_imu_pose(t, &pose);
                let t_ns = seconds_to_ns(t);
                if t_ns >= self.next_body_ns
                    && let Some((_, body)) = self.map.current_pose()
                {
                    self.next_body_ns = t_ns + BODY_PERIOD_NS;
                    self.set_time(t_ns);
                    self.stream.log("world/body", &rerun_transform(&body))?;
                }
            }
            VinsEvent::Odometry(odometry) => {
                self.map.add_odometry(&odometry);
                let t_ns = seconds_to_ns(odometry.t);
                self.set_time(t_ns);
                self.log_extrinsic()?;
                self.stream.log(
                    "world/points/window",
                    &rerun::Points3D::new(self.map.window_points())
                        .with_radii([0.02])
                        .with_colors([rerun::Color::from_rgb(255, 255, 255)]),
                )?;
                self.scalars("est/ba", &odometry.acc_bias)?;
                self.scalars("est/bg", &odometry.gyr_bias)?;
                self.scalars("est/td_ms", &[odometry.td * 1e3])?;
                let [vx, vy, vz] = odometry.velocity;
                self.scalars("est/speed", &[(vx * vx + vy * vy + vz * vz).sqrt()])?;
                if t_ns >= self.next_odometry_path_ns {
                    self.next_odometry_path_ns = t_ns + ODOMETRY_PATH_PERIOD_NS;
                    self.stream.log(
                        "world/path/odom",
                        &rerun::LineStrips3D::new(self.map.odometry_path().iter().cloned())
                            .with_colors([rerun::Color::from_rgb(128, 128, 128)]),
                    )?;
                }
            }
            VinsEvent::Keyframe(keyframe) => {
                self.map.add_keyframe(&keyframe);
                self.set_time(seconds_to_ns(keyframe.t));
                let index = keyframe.index;
                let entity = format!("world/kf/{index}");
                self.stream.log(
                    entity.as_str(),
                    &rerun_transform(&crate::map::Transform::from_pose(&keyframe.corrected_pose)),
                )?;
                if let Some(points) = self.map.keyframe_local_points(index) {
                    self.stream.log(
                        entity.as_str(),
                        &rerun::Points3D::new(points)
                            .with_radii([0.015])
                            .with_colors([rerun::Color::from_rgb(90, 160, 255)]),
                    )?;
                }
                self.log_corrected_path()?;
            }
            VinsEvent::PoseGraph(poses) => {
                self.map.apply_pose_graph(&poses);
                self.set_time(self.last_t_ns);
                for (index, _, pose) in self.map.keyframe_poses().collect::<Vec<_>>() {
                    self.stream
                        .log(format!("world/kf/{index}"), &rerun_transform(&pose))?;
                }
                self.log_corrected_path()?;
                self.log_loops()?;
            }
            VinsEvent::Loop { index, loop_index } => {
                self.map.add_loop(index, loop_index);
                self.set_time(self.last_t_ns);
                self.log_loops()?;
                self.stream.log(
                    "status",
                    &rerun::TextLog::new(format!("loop: keyframe {index} ↔ {loop_index}")),
                )?;
            }
            VinsEvent::Status { state, message } => {
                if state == vins_sys::VinsState::Failure {
                    self.map.start_odometry_segment();
                }
                self.set_time(self.last_t_ns);
                self.stream
                    .log("status", &rerun::TextLog::new(format!("{state:?}: {message}")))?;
            }
            VinsEvent::Timing { stage, ms } => {
                let name = match stage {
                    Stage::Tracker => "tracker_ms",
                    Stage::Estimator => "estimator_ms",
                    Stage::Solver => "solver_ms",
                    Stage::Marginalization => "marginalization_ms",
                    Stage::Keyframe => "loop_detect_ms",
                    Stage::PoseGraph => "pose_graph_ms",
                };
                self.set_time(self.last_t_ns);
                self.scalars(&format!("perf/{name}"), &[ms])?;
            }
        }
        Ok(())
    }

    fn log_extrinsic(&mut self) -> rerun::RecordingStreamResult<()> {
        let Some(extrinsic) = self.map.extrinsic() else {
            return Ok(());
        };
        let changed = self.last_extrinsic.is_none_or(|last| {
            (last.translation - extrinsic.translation).length() > 1e-3
                || last.rotation.angle_between(extrinsic.rotation) > 1e-3
        });
        if !changed {
            return Ok(());
        }
        self.last_extrinsic = Some(extrinsic);
        self.stream.log("world/body/cam", &rerun_transform(&extrinsic))?;
        // The logged image is downscaled by 2.
        let camera = self.camera;
        let [fx, fy] = camera.focal.map(|value| value / 2.0);
        let [cx, cy] = camera.principal_point.map(|value| value / 2.0);
        // Column-major.
        let image_from_camera = [[fx, 0.0, 0.0], [0.0, fy, 0.0], [cx, cy, 1.0]];
        self.stream.log(
            "world/body/cam",
            &rerun::Pinhole::new(image_from_camera)
                .with_resolution(camera.resolution.map(|value| value / 2.0))
                .with_image_plane_distance(0.2),
        )
    }

    fn log_corrected_path(&self) -> rerun::RecordingStreamResult<()> {
        self.stream.log(
            "world/path/corrected",
            &rerun::LineStrips3D::new([self.map.corrected_path()])
                .with_colors([rerun::Color::from_rgb(40, 220, 120)]),
        )
    }

    fn log_loops(&self) -> rerun::RecordingStreamResult<()> {
        let strips = self.map.loop_edges().into_iter().map(|(a, b)| vec![a, b]);
        self.stream.log(
            "world/loops",
            &rerun::LineStrips3D::new(strips).with_colors([rerun::Color::from_rgb(255, 40, 40)]),
        )
    }
}
