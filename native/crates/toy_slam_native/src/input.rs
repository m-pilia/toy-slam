//! The input thread: IMU reports through clock sync and pairing, camera frames
//! matched with their capture results, and both fed to the current run (VINS,
//! session recording, `.rrd`). It runs for the app's lifetime, so the clock
//! fit is ready before a run starts.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicI64, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex, MutexGuard};

use imu_pipeline::ImuPipeline;
use imu_pipeline::clock_sync::ClockFit;
use pico_hid::InputReport;
use slam_core::pipeline::{SlamPipeline, downscale_2x};
use slam_core::rrd::{GrayImage, RrdEvent, RrdRecorder};
use slam_core::session::{FrameRecord, RawImuRecord, SessionWriter, SyncRecord};

use crate::boot_time_ns;
use crate::imu_stats::ImuStats;

const CHANNEL_CAPACITY: usize = 1024;
/// Frames waiting for their capture result, or results for their frame.
const MAX_PENDING: usize = 8;
/// No IMU sample for this long: frames are kept from VINS, which would
/// otherwise queue them waiting for IMU data.
pub const IMU_LOST_NS: i64 = 500_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameResult {
    pub sensor_ts_ns: i64,
    pub exposure_ns: i64,
    pub skew_ns: i64,
    pub iso: i32,
    pub focus: f32,
}

pub enum InputEvent {
    Imu {
        report: InputReport,
        host_rx_ns: i64,
    },
    /// Tightly packed 8-bit gray, `FRAME_WIDTH` × `FRAME_HEIGHT`.
    Frame {
        sensor_ts_ns: i64,
        delivered_ns: i64,
        pixels: Vec<u8>,
    },
    FrameResult(FrameResult),
    Thermal {
        headroom: f32,
    },
}

pub const FRAME_WIDTH: usize = 640;
pub const FRAME_HEIGHT: usize = 480;

/// One SLAM or calibration run.
pub struct Run {
    /// None for calibration recordings.
    pub pipeline: Option<SlamPipeline>,
    pub session: Option<SessionWriter>,
    pub recorder: Option<Arc<RrdRecorder>>,
    pub started_ns: i64,
    /// Latest frame at half resolution, kept only without VINS (calibration
    /// recordings), whose processed frames the UI shows otherwise.
    pub preview: Option<GrayImage>,
}

/// Values the UI shows, updated by the input thread.
#[derive(Default)]
pub struct InputCounters {
    pub frames: AtomicU64,
    pub frames_to_vins: AtomicU64,
    /// Frames VINS refused because its input queue was full.
    pub frames_dropped_vins: AtomicU64,
    pub frames_without_result: AtomicU64,
    pub dropped_events: AtomicU64,
    pub last_imu_sample_ns: AtomicI64,
    pub last_delivery_latency_ns: AtomicI64,
    pub last_skew_ns: AtomicI64,
    pub last_exposure_ns: AtomicI64,
}

#[derive(Default)]
pub struct Shared {
    pub run: Mutex<Option<Run>>,
    pub imu_stats: Mutex<ImuStats>,
    pub fit: Mutex<Option<ClockFit>>,
    pub counters: InputCounters,
}

pub fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

pub struct Input {
    sender: SyncSender<InputEvent>,
    pub shared: Arc<Shared>,
}

impl Input {
    pub fn start() -> Self {
        let (sender, receiver) = sync_channel(CHANNEL_CAPACITY);
        let shared = Arc::new(Shared::default());
        let thread_shared = Arc::clone(&shared);
        std::thread::Builder::new()
            .name("input".into())
            .spawn(move || InputThread::new(thread_shared).run(&receiver))
            .expect("cannot start input thread");
        Self { sender, shared }
    }

    /// Never blocks; a full queue drops the event.
    pub fn send(&self, event: InputEvent) {
        if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) = self.sender.try_send(event) {
            self.shared
                .counters
                .dropped_events
                .fetch_add(1, Ordering::Relaxed);
        }
    }
}

struct PendingFrame {
    sensor_ts_ns: i64,
    delivered_ns: i64,
    pixels: Vec<u8>,
}

struct InputThread {
    shared: Arc<Shared>,
    imu: ImuPipeline,
    frames: VecDeque<PendingFrame>,
    results: VecDeque<FrameResult>,
}

impl InputThread {
    fn new(shared: Arc<Shared>) -> Self {
        Self {
            shared,
            imu: ImuPipeline::default(),
            frames: VecDeque::new(),
            results: VecDeque::new(),
        }
    }

    fn run(&mut self, receiver: &Receiver<InputEvent>) {
        for event in receiver {
            match event {
                InputEvent::Imu { report, host_rx_ns } => self.on_imu(&report, host_rx_ns),
                InputEvent::Frame {
                    sensor_ts_ns,
                    delivered_ns,
                    pixels,
                } => {
                    self.frames.push_back(PendingFrame {
                        sensor_ts_ns,
                        delivered_ns,
                        pixels,
                    });
                    self.match_frames();
                }
                InputEvent::FrameResult(result) => {
                    self.results.push_back(result);
                    self.match_frames();
                }
                InputEvent::Thermal { headroom } => {
                    if let Some(recorder) = lock(&self.shared.run)
                        .as_ref()
                        .and_then(|run| run.recorder.as_ref())
                    {
                        recorder.send(RrdEvent::Perf {
                            t_ns: boot_time_ns(),
                            name: "thermal_headroom",
                            value: f64::from(headroom),
                        });
                    }
                }
            }
        }
    }

    fn on_imu(&mut self, report: &InputReport, host_rx_ns: i64) {
        lock(&self.shared.imu_stats).on_report(report, host_rx_ns);
        let output = self.imu.on_report(report, host_rx_ns);
        if let Some(fit) = output.fit {
            *lock(&self.shared.fit) = Some(fit);
        }
        if let Some(sample) = output.samples.last() {
            self.shared
                .counters
                .last_imu_sample_ns
                .store(sample.t_ns, Ordering::Relaxed);
        }

        let run = lock(&self.shared.run);
        let Some(run) = run.as_ref() else {
            return;
        };
        for sample in &output.samples {
            if let Some(pipeline) = &run.pipeline {
                pipeline.push_imu(sample);
            }
            if let Some(session) = &run.session {
                session.imu(*sample);
            }
            if let Some(recorder) = &run.recorder {
                recorder.send(RrdEvent::Imu(*sample));
            }
        }
        if let Some(session) = &run.session {
            let values = match *report {
                InputReport::Accel { micro_g, .. } => micro_g,
                InputReport::Gyro { milli_deg_per_s, .. } => milli_deg_per_s,
                InputReport::Temperature { centi_celsius, .. } => [centi_celsius, 0, 0],
            };
            session.raw_imu(RawImuRecord {
                report_id: report.report_id() as u8,
                pico_ts_us: report.timestamp_us(),
                host_rx_ns,
                values,
            });
        }
        if let InputReport::Temperature { .. } = report
            && let Some(recorder) = &run.recorder
        {
            recorder.send(RrdEvent::Temperature {
                t_ns: host_rx_ns,
                celsius: report.si_values()[0],
            });
        }
        if let Some(fit) = output.fit {
            let record = SyncRecord {
                t_ns: host_rx_ns,
                offset_ns: fit.offset_at_ns(report.timestamp_us()),
                drift_ppm: fit.drift_ppm(),
                residual_ns: fit.residual_ns,
            };
            if let Some(session) = &run.session {
                session.sync(record);
            }
            if let Some(recorder) = &run.recorder {
                recorder.send(RrdEvent::Sync {
                    t_ns: record.t_ns,
                    offset_ms: record.offset_ns * 1e-6,
                    drift_ppm: record.drift_ppm,
                    residual_ms: record.residual_ns * 1e-6,
                });
            }
        }
    }

    /// Pairs frames and capture results by sensor timestamp, whichever
    /// arrived first.
    fn match_frames(&mut self) {
        while let Some(frame_index) = self
            .frames
            .iter()
            .position(|frame| self.results.iter().any(|r| r.sensor_ts_ns == frame.sensor_ts_ns))
        {
            let frame = self.frames.remove(frame_index).unwrap();
            let result_index = self
                .results
                .iter()
                .position(|r| r.sensor_ts_ns == frame.sensor_ts_ns)
                .unwrap();
            let result = self.results.remove(result_index).unwrap();
            // Older frames will not get a result any more.
            while self
                .frames
                .front()
                .is_some_and(|older| older.sensor_ts_ns < frame.sensor_ts_ns)
            {
                self.frames.pop_front();
                self.shared
                    .counters
                    .frames_without_result
                    .fetch_add(1, Ordering::Relaxed);
            }
            self.results.retain(|r| r.sensor_ts_ns > frame.sensor_ts_ns);
            self.process_frame(frame, &result);
        }
        while self.frames.len() > MAX_PENDING {
            self.frames.pop_front();
            self.shared
                .counters
                .frames_without_result
                .fetch_add(1, Ordering::Relaxed);
        }
        while self.results.len() > MAX_PENDING {
            self.results.pop_front();
        }
    }

    fn process_frame(&mut self, frame: PendingFrame, result: &FrameResult) {
        let counters = &self.shared.counters;
        counters.frames.fetch_add(1, Ordering::Relaxed);
        counters
            .last_delivery_latency_ns
            .store(frame.delivered_ns - frame.sensor_ts_ns, Ordering::Relaxed);
        counters.last_skew_ns.store(result.skew_ns, Ordering::Relaxed);
        counters
            .last_exposure_ns
            .store(result.exposure_ns, Ordering::Relaxed);
        // Middle of the exposure of the middle row: VINS's rolling-shutter
        // model is centred on the middle row.
        let t_ns = frame.sensor_ts_ns + result.exposure_ns / 2 + result.skew_ns / 2;

        let mut run = lock(&self.shared.run);
        let Some(run) = run.as_mut() else {
            return;
        };
        if run.pipeline.is_none() {
            run.preview = Some(downscale_2x(
                &frame.pixels,
                FRAME_WIDTH,
                FRAME_HEIGHT,
                FRAME_WIDTH,
            ));
        }
        let imu_alive = t_ns - counters.last_imu_sample_ns.load(Ordering::Relaxed) < IMU_LOST_NS;
        let mut vins_processed = false;
        if let Some(pipeline) = &run.pipeline
            && imu_alive
            && self.imu.fit().is_some()
        {
            vins_processed =
                pipeline.push_frame(t_ns, &frame.pixels, FRAME_WIDTH, FRAME_HEIGHT, FRAME_WIDTH, false);
            let counter = if vins_processed {
                &counters.frames_to_vins
            } else {
                &counters.frames_dropped_vins
            };
            counter.fetch_add(1, Ordering::Relaxed);
        }
        if let Some(session) = &run.session {
            session.frame(
                FrameRecord {
                    index: 0,
                    t_ns,
                    sensor_ts_ns: frame.sensor_ts_ns,
                    exposure_ns: result.exposure_ns,
                    skew_ns: result.skew_ns,
                    iso: result.iso,
                    focus: result.focus,
                    delivered_ns: frame.delivered_ns,
                    vins_processed,
                },
                frame.pixels,
            );
        }
        if let Some(recorder) = &run.recorder {
            recorder.send(RrdEvent::Perf {
                t_ns,
                name: "delivery_latency_ms",
                value: (frame.delivered_ns - frame.sensor_ts_ns) as f64 * 1e-6,
            });
        }
    }
}
