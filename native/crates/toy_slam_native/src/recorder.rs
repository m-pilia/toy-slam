//! Rerun recording: one thread owns the `RecordingStream` and logs the events
//! that the camera and USB threads send over a bounded channel.

use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::thread::JoinHandle;
use std::time::Duration;

use pico_hid::InputReport;

use crate::boot_time_ns;
use crate::frame::{self, RgbImage};
use crate::imu_stats::usb_offset_ns;

pub const APPLICATION_ID: &str = "toy_slam_spike";
const CHANNEL_CAPACITY: usize = 256;
// Frames are dropped while the queue is half full, so the other half stays
// available for IMU samples and log entries.
const FRAME_QUEUE_LIMIT: usize = CHANNEL_CAPACITY / 2;
const JPEG_QUALITY: u8 = 75;
const DIAG_PERIOD_NS: i64 = 1_000_000_000;

const BOOT_TIME: &str = "boot_time";
const PICO_TIME: &str = "pico_time";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextLevel {
    Debug,
    Info,
    Warn,
    Error,
}

impl TextLevel {
    /// Maps `android.util.Log` priorities.
    pub fn from_android_priority(priority: i32) -> Self {
        match priority {
            ..=3 => TextLevel::Debug,
            4 => TextLevel::Info,
            5 => TextLevel::Warn,
            _ => TextLevel::Error,
        }
    }

    fn rerun_level(self) -> &'static str {
        match self {
            TextLevel::Debug => rerun::TextLogLevel::DEBUG,
            TextLevel::Info => rerun::TextLogLevel::INFO,
            TextLevel::Warn => rerun::TextLogLevel::WARN,
            TextLevel::Error => rerun::TextLogLevel::ERROR,
        }
    }
}

pub enum Event {
    Imu {
        report: InputReport,
        host_rx_ns: i64,
    },
    Frame {
        image: RgbImage,
        timestamp_ns: i64,
        delivered_ns: i64,
    },
    FrameResult {
        timestamp_ns: i64,
        exposure_ns: i64,
        rolling_shutter_skew_ns: i64,
    },
    ActivePhysicalId {
        timestamp_ns: i64,
        id: String,
    },
    Text {
        boot_ns: i64,
        level: TextLevel,
        text: String,
    },
}

#[derive(Default)]
pub struct Counters {
    pub frames_written: AtomicU64,
    pub imu_samples_written: AtomicU64,
    pub dropped_frames: AtomicU64,
    pub dropped_events: AtomicU64,
    pub jpeg_bytes: AtomicU64,
}

pub struct Recorder {
    sender: SyncSender<Event>,
    queued: Arc<AtomicUsize>,
    counters: Arc<Counters>,
    thread: JoinHandle<Result<(), String>>,
    started_ns: i64,
}

impl Recorder {
    pub fn start(path: &Path, meta_markdown: &str) -> Result<Self, String> {
        let stream = rerun::RecordingStreamBuilder::new(APPLICATION_ID)
            .save(path)
            .map_err(|error| format!("cannot create {}: {error}", path.display()))?;
        log_static(&stream, meta_markdown).map_err(|error| error.to_string())?;

        let (sender, receiver) = sync_channel(CHANNEL_CAPACITY);
        let queued = Arc::new(AtomicUsize::new(0));
        let counters = Arc::new(Counters::default());
        let started_ns = boot_time_ns();
        let mut thread_state = RecorderThread {
            stream,
            receiver,
            queued: Arc::clone(&queued),
            counters: Arc::clone(&counters),
            first_usb_offset_ns: None,
            last_active_physical_id: None,
            next_diag_ns: started_ns,
        };
        let thread = std::thread::Builder::new()
            .name("rerun_recorder".into())
            .spawn(move || thread_state.run())
            .map_err(|error| format!("cannot start recorder thread: {error}"))?;

        let recorder = Self {
            sender,
            queued,
            counters,
            thread,
            started_ns,
        };
        recorder.send(Event::Text {
            boot_ns: started_ns,
            level: TextLevel::Info,
            text: format!("recording started: {}", path.display()),
        });
        Ok(recorder)
    }

    /// Never blocks: on a full queue the event is dropped and counted.
    pub fn send(&self, event: Event) {
        let is_frame = matches!(event, Event::Frame { .. });
        if is_frame && self.queued.load(Ordering::Relaxed) >= FRAME_QUEUE_LIMIT {
            self.counters.dropped_frames.fetch_add(1, Ordering::Relaxed);
            return;
        }
        self.queued.fetch_add(1, Ordering::Relaxed);
        if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) = self.sender.try_send(event) {
            self.queued.fetch_sub(1, Ordering::Relaxed);
            let counter = if is_frame {
                &self.counters.dropped_frames
            } else {
                &self.counters.dropped_events
            };
            counter.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub fn counters(&self) -> &Counters {
        &self.counters
    }

    pub fn started_ns(&self) -> i64 {
        self.started_ns
    }

    /// Flushes and closes the file; returns a summary for the UI.
    pub fn stop(self) -> String {
        let stopped_ns = boot_time_ns();
        self.send(Event::Text {
            boot_ns: stopped_ns,
            level: TextLevel::Info,
            text: "recording stopped".into(),
        });
        drop(self.sender);
        let outcome = match self.thread.join() {
            Ok(Ok(())) => String::new(),
            Ok(Err(error)) => format!(", error: {error}"),
            Err(_) => ", recorder thread panicked".into(),
        };
        let counters = &self.counters;
        format!(
            "{:.1} s, {} frames, {} IMU samples, {} dropped frames, {} dropped events, {:.1} MB JPEG{outcome}",
            (stopped_ns - self.started_ns) as f64 / 1e9,
            counters.frames_written.load(Ordering::Relaxed),
            counters.imu_samples_written.load(Ordering::Relaxed),
            counters.dropped_frames.load(Ordering::Relaxed),
            counters.dropped_events.load(Ordering::Relaxed),
            counters.jpeg_bytes.load(Ordering::Relaxed) as f64 / 1e6,
        )
    }
}

fn log_static(stream: &rerun::RecordingStream, meta_markdown: &str) -> rerun::RecordingStreamResult<()> {
    stream.log_static(
        "meta",
        &rerun::TextDocument::new(meta_markdown).with_media_type(rerun::MediaType::markdown()),
    )?;
    for entity in ["imu/accel", "imu/gyro"] {
        stream.log_static(entity, &rerun::SeriesLines::new().with_names(["x", "y", "z"]))?;
    }
    Ok(())
}

struct RecorderThread {
    stream: rerun::RecordingStream,
    receiver: Receiver<Event>,
    queued: Arc<AtomicUsize>,
    counters: Arc<Counters>,
    first_usb_offset_ns: Option<i64>,
    last_active_physical_id: Option<String>,
    next_diag_ns: i64,
}

impl RecorderThread {
    fn run(&mut self) -> Result<(), String> {
        loop {
            match self.receiver.recv_timeout(Duration::from_millis(100)) {
                Ok(event) => {
                    self.queued.fetch_sub(1, Ordering::Relaxed);
                    if let Err(error) = self.log_event(event) {
                        log::warn!("recorder: {error}");
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
            let now_ns = boot_time_ns();
            if now_ns >= self.next_diag_ns {
                self.next_diag_ns = now_ns + DIAG_PERIOD_NS;
                self.set_boot_time(now_ns);
                let dropped = self.counters.dropped_frames.load(Ordering::Relaxed);
                if let Err(error) = self
                    .stream
                    .log("diag/dropped_frames", &rerun::Scalars::new([dropped as f64]))
                {
                    log::warn!("recorder: {error}");
                }
            }
        }
        self.stream.flush_blocking().map_err(|error| error.to_string())
    }

    fn log_event(&mut self, event: Event) -> Result<(), Box<dyn std::error::Error>> {
        match event {
            Event::Imu { report, host_rx_ns } => self.log_imu(&report, host_rx_ns)?,
            Event::Frame {
                image,
                timestamp_ns,
                delivered_ns,
            } => {
                let jpeg = frame::encode_jpeg(&image, JPEG_QUALITY)?;
                let jpeg_len = jpeg.len() as u64;
                self.set_boot_time(timestamp_ns);
                self.stream.log(
                    "camera/image",
                    &rerun::EncodedImage::from_file_contents(jpeg).with_media_type(rerun::MediaType::jpeg()),
                )?;
                self.stream.log(
                    "camera/delivery_latency_ms",
                    &rerun::Scalars::new([(delivered_ns - timestamp_ns) as f64 / 1e6]),
                )?;
                self.counters.frames_written.fetch_add(1, Ordering::Relaxed);
                self.counters.jpeg_bytes.fetch_add(jpeg_len, Ordering::Relaxed);
            }
            Event::FrameResult {
                timestamp_ns,
                exposure_ns,
                rolling_shutter_skew_ns,
            } => {
                // Logged at the sensor timestamp, which is also the timestamp
                // of the matching image, whichever arrives first.
                self.set_boot_time(timestamp_ns);
                self.stream.log(
                    "camera/exposure_ms",
                    &rerun::Scalars::new([exposure_ns as f64 / 1e6]),
                )?;
                self.stream.log(
                    "camera/rolling_shutter_skew_ms",
                    &rerun::Scalars::new([rolling_shutter_skew_ns as f64 / 1e6]),
                )?;
            }
            Event::ActivePhysicalId { timestamp_ns, id } => {
                if self.last_active_physical_id.as_deref() != Some(id.as_str()) {
                    self.set_boot_time(timestamp_ns);
                    self.stream.log(
                        "camera/active_physical_id",
                        &rerun::TextLog::new(format!("active physical camera: {id}")),
                    )?;
                    self.last_active_physical_id = Some(id);
                }
            }
            Event::Text { boot_ns, level, text } => {
                self.set_boot_time(boot_ns);
                self.stream
                    .log("log", &rerun::TextLog::new(text).with_level(level.rerun_level()))?;
            }
        }
        Ok(())
    }

    fn log_imu(&mut self, report: &InputReport, host_rx_ns: i64) -> rerun::RecordingStreamResult<()> {
        self.set_boot_time(host_rx_ns);
        self.stream
            .set_time(PICO_TIME, Duration::from_micros(report.timestamp_us()));
        let values = report.si_values();
        match report {
            InputReport::Accel { .. } => self.stream.log("imu/accel", &rerun::Scalars::new(values))?,
            InputReport::Gyro { .. } => self.stream.log("imu/gyro", &rerun::Scalars::new(values))?,
            InputReport::Temperature { .. } => self
                .stream
                .log("imu/temperature", &rerun::Scalars::new([values[0]]))?,
        }
        let offset_ns = usb_offset_ns(report.timestamp_us(), host_rx_ns);
        let first_offset_ns = *self.first_usb_offset_ns.get_or_insert(offset_ns);
        self.stream.log(
            "diag/usb_offset_ms",
            &rerun::Scalars::new([(offset_ns - first_offset_ns) as f64 / 1e6]),
        )?;
        self.counters.imu_samples_written.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// Also clears `pico_time`, so only IMU events are placed on it.
    fn set_boot_time(&self, boot_ns: i64) {
        self.stream.reset_time();
        self.stream
            .set_time(BOOT_TIME, Duration::from_nanos(boot_ns.max(0) as u64));
    }
}

/// Writes 10 s of synthetic data (a counter and a generated image at 10 Hz),
/// to check Rerun file output on the device independently of the sensors.
pub fn write_test_recording(path: &Path) -> Result<(), String> {
    let stream = rerun::RecordingStreamBuilder::new(APPLICATION_ID)
        .save(path)
        .map_err(|error| format!("cannot create {}: {error}", path.display()))?;
    let start_ns = boot_time_ns();
    let (width, height) = (320, 240);
    for tick in 0..100u32 {
        stream.reset_time();
        stream.set_time(
            BOOT_TIME,
            Duration::from_nanos(start_ns as u64) + Duration::from_millis(100) * tick,
        );
        stream
            .log("test/counter", &rerun::Scalars::new([f64::from(tick)]))
            .map_err(|error| error.to_string())?;
        let pixels = (0..height)
            .flat_map(|row| {
                (0..width).flat_map(move |col| {
                    [
                        ((col + 3 * tick as usize) % 256) as u8,
                        (row % 256) as u8,
                        (tick * 2 % 256) as u8,
                    ]
                })
            })
            .collect();
        let image = RgbImage {
            width,
            height,
            pixels,
        };
        let jpeg = frame::encode_jpeg(&image, JPEG_QUALITY).map_err(|error| error.to_string())?;
        stream
            .log(
                "test/image",
                &rerun::EncodedImage::from_file_contents(jpeg).with_media_type(rerun::MediaType::jpeg()),
            )
            .map_err(|error| error.to_string())?;
    }
    stream.flush_blocking().map_err(|error| error.to_string())
}
