//! Inputs → VINS → SLAM state (and Rerun events). Shared by the app and the
//! PC CLI: VINS callbacks go over a channel to one state thread, which updates
//! [`SlamState`] and forwards to the recorder.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender, SyncSender, channel, sync_channel};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;

use imu_pipeline::ImuSample;
use vins_sys::{Odometry, Stage, TrackedFeature, Vins, VinsEvent, VinsState};

use crate::map::SlamMap;
use crate::rrd::{GrayImage, RrdEvent, RrdRecorder};

/// Recent downscaled frames kept until the tracker reports on them.
const FRAME_HISTORY: usize = 8;
/// Matching tolerance between frame and feature timestamps.
const FRAME_MATCH_NS: i64 = 1_000_000;

pub struct PipelinePaths {
    pub config: PathBuf,
    pub vocabulary: PathBuf,
    pub brief_pattern: PathBuf,
}

/// The last frame the estimator received, at half resolution.
#[derive(Clone, Debug, PartialEq)]
pub struct ProcessedFrame {
    pub t_ns: i64,
    pub image: GrayImage,
    /// Full-resolution pixel coordinates.
    pub features: Vec<TrackedFeature>,
}

/// Statistics of one stage's timings over the run.
#[derive(Clone, Debug, Default)]
pub struct TimingStats {
    pub count: u64,
    pub sum_ms: f64,
    pub max_ms: f64,
    /// The first `MAX_TIMING_SAMPLES`, for percentiles.
    pub samples: Vec<f32>,
}

const MAX_TIMING_SAMPLES: usize = 100_000;

impl TimingStats {
    fn add(&mut self, ms: f64) {
        self.count += 1;
        self.sum_ms += ms;
        self.max_ms = self.max_ms.max(ms);
        if self.samples.len() < MAX_TIMING_SAMPLES {
            self.samples.push(ms as f32);
        }
    }

    pub fn mean_ms(&self) -> f64 {
        self.sum_ms / self.count.max(1) as f64
    }

    pub fn percentile_ms(&self, fraction: f64) -> f64 {
        if self.samples.is_empty() {
            return f64::NAN;
        }
        let mut sorted = self.samples.clone();
        sorted.sort_by(f32::total_cmp);
        f64::from(sorted[((sorted.len() - 1) as f64 * fraction).round() as usize])
    }
}

#[derive(Clone, Debug)]
pub struct SlamState {
    pub map: SlamMap,
    pub vins_state: VinsState,
    pub status_message: String,
    pub failures: u32,
    /// Latest milliseconds per stage, indexed by `stage_index`.
    pub timings_ms: [f64; 6],
    pub timing_stats: [TimingStats; 6],
    pub odometry: Option<Odometry>,
    /// Every odometry pose: (time s, pose).
    pub trajectory: Vec<(f64, vins_sys::Pose)>,
    pub processed_frame: Option<ProcessedFrame>,
    pub frames_tracked: u64,
    pub frames_estimated: u64,
}

impl Default for SlamState {
    fn default() -> Self {
        Self {
            map: SlamMap::default(),
            vins_state: VinsState::Initializing,
            status_message: String::new(),
            failures: 0,
            timings_ms: [f64::NAN; 6],
            timing_stats: Default::default(),
            odometry: None,
            trajectory: Vec::new(),
            processed_frame: None,
            frames_tracked: 0,
            frames_estimated: 0,
        }
    }
}

pub fn stage_index(stage: Stage) -> usize {
    match stage {
        Stage::Tracker => 0,
        Stage::Estimator => 1,
        Stage::Solver => 2,
        Stage::Marginalization => 3,
        Stage::Keyframe => 4,
        Stage::PoseGraph => 5,
    }
}

enum Message {
    Vins(VinsEvent),
    Frame { t_ns: i64, image: GrayImage },
    Barrier(SyncSender<()>),
}

pub struct SlamPipeline {
    // Dropped first: no callbacks after that, so the state thread then sees
    // the channel close.
    vins: Option<Vins>,
    sender: Sender<Message>,
    state: Arc<Mutex<SlamState>>,
    thread: Option<JoinHandle<()>>,
}

impl SlamPipeline {
    pub fn start(paths: &PipelinePaths, recorder: Option<Arc<RrdRecorder>>) -> Result<Self, String> {
        let (sender, receiver) = channel();
        let state = Arc::new(Mutex::new(SlamState::default()));
        let thread = {
            let state = Arc::clone(&state);
            std::thread::Builder::new()
                .name("slam_state".into())
                .spawn(move || run_state_thread(&receiver, &state, recorder.as_deref()))
                .map_err(|error| error.to_string())?
        };
        let vins_sender = sender.clone();
        let vins = Vins::new(
            &paths.config,
            &paths.vocabulary,
            &paths.brief_pattern,
            Box::new(move |event| {
                let _ = vins_sender.send(Message::Vins(event));
            }),
        )?;
        Ok(Self {
            vins: Some(vins),
            sender,
            state,
            thread: Some(thread),
        })
    }

    pub fn push_imu(&self, sample: &ImuSample) {
        self.vins()
            .push_imu(sample.t_ns as f64 * 1e-9, sample.acc, sample.gyr);
    }

    /// Returns whether VINS accepted the frame (always with `wait`).
    pub fn push_frame(
        &self,
        t_ns: i64,
        gray: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        wait: bool,
    ) -> bool {
        let accepted = self
            .vins()
            .push_image(t_ns as f64 * 1e-9, gray, width, height, stride, wait);
        if accepted {
            let image = downscale_2x(gray, width, height, stride);
            let _ = self.sender.send(Message::Frame { t_ns, image });
        }
        accepted
    }

    /// Blocks until VINS and the state thread processed all input.
    pub fn flush(&self) {
        self.vins().flush();
        let (done_sender, done) = sync_channel(1);
        if self.sender.send(Message::Barrier(done_sender)).is_ok() {
            let _ = done.recv();
        }
    }

    pub fn reset(&mut self) {
        self.vins.as_mut().expect("running").reset();
        self.flush();
        *lock(&self.state) = SlamState::default();
    }

    pub fn state(&self) -> MutexGuard<'_, SlamState> {
        lock(&self.state)
    }

    fn vins(&self) -> &Vins {
        self.vins.as_ref().expect("running")
    }
}

impl Drop for SlamPipeline {
    fn drop(&mut self) {
        self.vins.take();
        // The state thread ends once every sender is gone.
        let (sender, _) = channel();
        drop(std::mem::replace(&mut self.sender, sender));
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn run_state_thread(receiver: &Receiver<Message>, state: &Mutex<SlamState>, recorder: Option<&RrdRecorder>) {
    let mut frames: VecDeque<(i64, GrayImage)> = VecDeque::new();
    for message in receiver {
        match message {
            Message::Frame { t_ns, image } => {
                frames.push_back((t_ns, image));
                while frames.len() > FRAME_HISTORY {
                    frames.pop_front();
                }
            }
            Message::Barrier(done) => {
                let _ = done.send(());
            }
            Message::Vins(event) => {
                if let VinsEvent::Features {
                    t,
                    features,
                    published,
                } = &event
                {
                    let t_ns = (t * 1e9).round() as i64;
                    let mut state = lock(state);
                    state.frames_tracked += 1;
                    if *published {
                        state.frames_estimated += 1;
                        if let Some((frame_t_ns, image)) = frames
                            .iter()
                            .find(|(frame_t_ns, _)| (frame_t_ns - t_ns).abs() < FRAME_MATCH_NS)
                        {
                            let processed = ProcessedFrame {
                                t_ns: *frame_t_ns,
                                image: image.clone(),
                                features: features.clone(),
                            };
                            if let Some(recorder) = recorder {
                                recorder.send(RrdEvent::ProcessedFrame {
                                    t_ns: processed.t_ns,
                                    image: processed.image.clone(),
                                    scale: 0.5,
                                    features: processed.features.clone(),
                                });
                            }
                            state.processed_frame = Some(processed);
                        }
                    }
                    // Features are not recorded on their own.
                    continue;
                }
                apply_event(&mut lock(state), &event);
                if let Some(recorder) = recorder {
                    recorder.send(RrdEvent::Vins(event));
                }
            }
        }
    }
}

fn apply_event(state: &mut SlamState, event: &VinsEvent) {
    match event {
        VinsEvent::Features { .. } => {}
        VinsEvent::Odometry(odometry) => {
            state.map.add_odometry(odometry);
            state.trajectory.push((odometry.t, odometry.pose));
            state.odometry = Some(Odometry {
                window_points: Vec::new(),
                ..(**odometry).clone()
            });
        }
        VinsEvent::ImuPose { t, pose, .. } => state.map.set_imu_pose(*t, pose),
        VinsEvent::Keyframe(keyframe) => state.map.add_keyframe(keyframe),
        VinsEvent::PoseGraph(poses) => state.map.apply_pose_graph(poses),
        VinsEvent::Loop { index, loop_index } => state.map.add_loop(*index, *loop_index),
        VinsEvent::Status {
            state: vins_state,
            message,
        } => {
            log::info!("VINS {vins_state:?}: {message}");
            if *vins_state == VinsState::Failure {
                state.failures += 1;
                state.map.start_odometry_segment();
            }
            state.vins_state = *vins_state;
            state.status_message.clone_from(message);
        }
        VinsEvent::Timing { stage, ms } => {
            state.timings_ms[stage_index(*stage)] = *ms;
            state.timing_stats[stage_index(*stage)].add(*ms);
        }
    }
}

/// 2×2 box filter.
pub fn downscale_2x(gray: &[u8], width: usize, height: usize, stride: usize) -> GrayImage {
    let out_width = width / 2;
    let out_height = height / 2;
    let mut pixels = Vec::with_capacity(out_width * out_height);
    for row in 0..out_height {
        let top = &gray[2 * row * stride..][..width];
        let bottom = &gray[(2 * row + 1) * stride..][..width];
        for col in 0..out_width {
            let sum = u16::from(top[2 * col])
                + u16::from(top[2 * col + 1])
                + u16::from(bottom[2 * col])
                + u16::from(bottom[2 * col + 1]);
            pixels.push(((sum + 2) / 4) as u8);
        }
    }
    GrayImage {
        width: out_width,
        height: out_height,
        pixels,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn downscale_averages_blocks_and_skips_padding() {
        // 4×2 image with a row stride of 6.
        let gray = [10, 20, 30, 40, 99, 99, 30, 40, 50, 60, 99, 99];

        let image = downscale_2x(&gray, 4, 2, 6);

        assert_eq!((image.width, image.height), (2, 1));
        assert_eq!(image.pixels, [25, 45]);
    }
}
