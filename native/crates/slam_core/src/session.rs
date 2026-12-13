//! Session recordings: the raw inputs of a run, enough to replay it on the PC.
//!
//! ```text
//! frames.y8         gray frames as fed to VINS, concatenated, no encoding
//! frames.csv        idx, t_ns, sensor_ts_ns, exposure_ns, skew_ns, iso, focus, delivered_ns, vins_processed
//! imu_raw.csv       report_id, pico_ts_us, host_rx_ns, x, y, z (raw wire values)
//! imu.csv           t_ns, gyro xyz (rad/s), accel xyz (m/s²), as VINS received them
//! sync.csv          t_ns, offset_ns, drift_ppm, residual_ns (each clock refit)
//! camera_info.json  run_config.yaml  meta.json
//! ```

use std::fs::{self, File};
use std::io::{self, BufRead, BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::thread::JoinHandle;

use imu_pipeline::ImuSample;

pub const FRAMES_FILE: &str = "frames.y8";
pub const FRAMES_CSV: &str = "frames.csv";
pub const IMU_RAW_CSV: &str = "imu_raw.csv";
pub const IMU_CSV: &str = "imu.csv";
pub const SYNC_CSV: &str = "sync.csv";
pub const CAMERA_INFO_FILE: &str = "camera_info.json";
pub const RUN_CONFIG_FILE: &str = "run_config.yaml";
pub const META_FILE: &str = "meta.json";

const CHANNEL_CAPACITY: usize = 4096;
// Frames are dropped while this many are queued (≈ 0.5 s at 30 fps), so the
// small records always find room.
const MAX_QUEUED_FRAMES: usize = 16;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FrameRecord {
    pub index: u64,
    /// As fed to VINS: middle row, middle of the exposure.
    pub t_ns: i64,
    pub sensor_ts_ns: i64,
    pub exposure_ns: i64,
    pub skew_ns: i64,
    pub iso: i32,
    /// Diopters.
    pub focus: f32,
    pub delivered_ns: i64,
    pub vins_processed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RawImuRecord {
    pub report_id: u8,
    pub pico_ts_us: u64,
    pub host_rx_ns: i64,
    pub values: [i32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SyncRecord {
    pub t_ns: i64,
    pub offset_ns: f64,
    pub drift_ppm: f64,
    pub residual_ns: f64,
}

pub struct SessionFiles<'a> {
    pub camera_info_json: &'a str,
    pub run_config_yaml: &'a str,
    /// Must contain `frame_width` and `frame_height`.
    pub meta_json: &'a str,
}

enum Record {
    Frame(FrameRecord, Vec<u8>),
    RawImu(RawImuRecord),
    Imu(ImuSample),
    Sync(SyncRecord),
}

#[derive(Debug, Default)]
pub struct SessionCounters {
    pub frames_written: AtomicU64,
    pub dropped_frames: AtomicU64,
    pub dropped_records: AtomicU64,
    pub bytes_written: AtomicU64,
}

pub struct SessionWriter {
    directory: PathBuf,
    sender: SyncSender<Record>,
    queued_frames: Arc<AtomicUsize>,
    counters: Arc<SessionCounters>,
    thread: JoinHandle<io::Result<()>>,
}

impl SessionWriter {
    pub fn start(directory: &Path, files: &SessionFiles) -> io::Result<Self> {
        fs::create_dir_all(directory)?;
        fs::write(directory.join(CAMERA_INFO_FILE), files.camera_info_json)?;
        fs::write(directory.join(RUN_CONFIG_FILE), files.run_config_yaml)?;
        fs::write(directory.join(META_FILE), files.meta_json)?;
        let mut outputs = Outputs::create(directory)?;
        let (sender, receiver) = sync_channel(CHANNEL_CAPACITY);
        let queued_frames = Arc::new(AtomicUsize::new(0));
        let counters = Arc::new(SessionCounters::default());
        let thread = {
            let queued_frames = Arc::clone(&queued_frames);
            let counters = Arc::clone(&counters);
            std::thread::Builder::new()
                .name("session_writer".into())
                .spawn(move || outputs.run(&receiver, &queued_frames, &counters))?
        };
        Ok(Self {
            directory: directory.to_path_buf(),
            sender,
            queued_frames,
            counters,
            thread,
        })
    }

    pub fn directory(&self) -> &Path {
        &self.directory
    }

    pub fn counters(&self) -> &SessionCounters {
        &self.counters
    }

    /// `pixels` is tightly packed; dropped (and counted) if the writer lags.
    pub fn frame(&self, record: FrameRecord, pixels: Vec<u8>) {
        if self.queued_frames.load(Ordering::Relaxed) >= MAX_QUEUED_FRAMES {
            self.counters.dropped_frames.fetch_add(1, Ordering::Relaxed);
            return;
        }
        self.queued_frames.fetch_add(1, Ordering::Relaxed);
        if self.sender.try_send(Record::Frame(record, pixels)).is_err() {
            self.queued_frames.fetch_sub(1, Ordering::Relaxed);
            self.counters.dropped_frames.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub fn raw_imu(&self, record: RawImuRecord) {
        self.send(Record::RawImu(record));
    }

    pub fn imu(&self, sample: ImuSample) {
        self.send(Record::Imu(sample));
    }

    pub fn sync(&self, record: SyncRecord) {
        self.send(Record::Sync(record));
    }

    fn send(&self, record: Record) {
        if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) = self.sender.try_send(record) {
            self.counters.dropped_records.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Flushes and closes the files.
    pub fn stop(self) -> Result<String, String> {
        drop(self.sender);
        match self.thread.join() {
            Ok(Ok(())) => Ok(format!(
                "{} frames ({} dropped), {:.1} MB",
                self.counters.frames_written.load(Ordering::Relaxed),
                self.counters.dropped_frames.load(Ordering::Relaxed),
                self.counters.bytes_written.load(Ordering::Relaxed) as f64 / 1e6
            )),
            Ok(Err(error)) => Err(error.to_string()),
            Err(_) => Err("session writer panicked".into()),
        }
    }
}

struct Outputs {
    frames: BufWriter<File>,
    frames_csv: BufWriter<File>,
    imu_raw_csv: BufWriter<File>,
    imu_csv: BufWriter<File>,
    sync_csv: BufWriter<File>,
}

impl Outputs {
    fn create(directory: &Path) -> io::Result<Self> {
        let csv = |name: &str, header: &str| -> io::Result<BufWriter<File>> {
            let mut file = BufWriter::new(File::create(directory.join(name))?);
            writeln!(file, "{header}")?;
            Ok(file)
        };
        Ok(Self {
            frames: BufWriter::with_capacity(1 << 20, File::create(directory.join(FRAMES_FILE))?),
            frames_csv: csv(
                FRAMES_CSV,
                "idx,t_ns,sensor_ts_ns,exposure_ns,skew_ns,iso,focus,delivered_ns,vins_processed",
            )?,
            imu_raw_csv: csv(IMU_RAW_CSV, "report_id,pico_ts_us,host_rx_ns,x,y,z")?,
            imu_csv: csv(IMU_CSV, "t_ns,gx,gy,gz,ax,ay,az")?,
            sync_csv: csv(SYNC_CSV, "t_ns,offset_ns,drift_ppm,residual_ns")?,
        })
    }

    fn run(
        &mut self,
        receiver: &Receiver<Record>,
        queued_frames: &AtomicUsize,
        counters: &SessionCounters,
    ) -> io::Result<()> {
        let mut frames_written = 0u64;
        for record in receiver {
            match record {
                Record::Frame(frame, pixels) => {
                    queued_frames.fetch_sub(1, Ordering::Relaxed);
                    // Indices count written frames, so idx · frame size is
                    // the offset in frames.y8.
                    self.frames.write_all(&pixels)?;
                    writeln!(
                        self.frames_csv,
                        "{},{},{},{},{},{},{},{},{}",
                        frames_written,
                        frame.t_ns,
                        frame.sensor_ts_ns,
                        frame.exposure_ns,
                        frame.skew_ns,
                        frame.iso,
                        frame.focus,
                        frame.delivered_ns,
                        u8::from(frame.vins_processed)
                    )?;
                    frames_written += 1;
                    counters.frames_written.store(frames_written, Ordering::Relaxed);
                    counters
                        .bytes_written
                        .fetch_add(pixels.len() as u64, Ordering::Relaxed);
                }
                Record::RawImu(raw) => writeln!(
                    self.imu_raw_csv,
                    "{},{},{},{},{},{}",
                    raw.report_id,
                    raw.pico_ts_us,
                    raw.host_rx_ns,
                    raw.values[0],
                    raw.values[1],
                    raw.values[2]
                )?,
                Record::Imu(sample) => writeln!(
                    self.imu_csv,
                    "{},{},{},{},{},{},{}",
                    sample.t_ns,
                    sample.gyr[0],
                    sample.gyr[1],
                    sample.gyr[2],
                    sample.acc[0],
                    sample.acc[1],
                    sample.acc[2]
                )?,
                Record::Sync(sync) => writeln!(
                    self.sync_csv,
                    "{},{},{},{}",
                    sync.t_ns, sync.offset_ns, sync.drift_ppm, sync.residual_ns
                )?,
            }
        }
        for file in [
            &mut self.frames,
            &mut self.frames_csv,
            &mut self.imu_raw_csv,
            &mut self.imu_csv,
            &mut self.sync_csv,
        ] {
            file.flush()?;
        }
        Ok(())
    }
}

/// A recorded session. Tolerates a recording cut short: incomplete trailing
/// lines and frames without their pixel data are ignored.
pub struct Session {
    pub directory: PathBuf,
    pub width: usize,
    pub height: usize,
    pub frames: Vec<FrameRecord>,
    pub imu: Vec<ImuSample>,
    frames_file: File,
}

impl Session {
    pub fn open(directory: &Path) -> Result<Self, String> {
        let meta_text =
            fs::read_to_string(directory.join(META_FILE)).map_err(|e| format!("{META_FILE}: {e}"))?;
        let meta: serde_json::Value =
            serde_json::from_str(&meta_text).map_err(|e| format!("{META_FILE}: {e}"))?;
        let dimension = |key: &str| {
            meta[key]
                .as_u64()
                .map(|value| value as usize)
                .ok_or_else(|| format!("{META_FILE}: missing {key}"))
        };
        let width = dimension("frame_width")?;
        let height = dimension("frame_height")?;

        let frames_file =
            File::open(directory.join(FRAMES_FILE)).map_err(|e| format!("{FRAMES_FILE}: {e}"))?;
        let complete_frames =
            frames_file.metadata().map_err(|e| e.to_string())?.len() as usize / (width * height);
        let mut frames = read_csv(&directory.join(FRAMES_CSV), 9, |f| {
            Some(FrameRecord {
                index: f[0].parse().ok()?,
                t_ns: f[1].parse().ok()?,
                sensor_ts_ns: f[2].parse().ok()?,
                exposure_ns: f[3].parse().ok()?,
                skew_ns: f[4].parse().ok()?,
                iso: f[5].parse().ok()?,
                focus: f[6].parse().ok()?,
                delivered_ns: f[7].parse().ok()?,
                vins_processed: f[8] == "1",
            })
        })?;
        frames.retain(|frame| (frame.index as usize) < complete_frames);
        let imu = read_csv(&directory.join(IMU_CSV), 7, |f| {
            let v: Vec<f64> = f[1..7].iter().map(|x| x.parse().ok()).collect::<Option<_>>()?;
            Some(ImuSample {
                t_ns: f[0].parse().ok()?,
                gyr: [v[0], v[1], v[2]],
                acc: [v[3], v[4], v[5]],
            })
        })?;
        Ok(Self {
            directory: directory.to_path_buf(),
            width,
            height,
            frames,
            imu,
            frames_file,
        })
    }

    pub fn run_config_path(&self) -> PathBuf {
        self.directory.join(RUN_CONFIG_FILE)
    }

    pub fn read_frame(&mut self, frame: &FrameRecord, pixels: &mut Vec<u8>) -> io::Result<()> {
        let size = self.width * self.height;
        pixels.resize(size, 0);
        self.frames_file
            .seek(SeekFrom::Start((frame.index as usize * size) as u64))?;
        self.frames_file.read_exact(pixels)
    }
}

/// Skips the header and rows that do not parse (e.g. a truncated last line).
fn read_csv<T>(path: &Path, columns: usize, parse: impl Fn(&[&str]) -> Option<T>) -> Result<Vec<T>, String> {
    let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut rows = Vec::new();
    for line in BufReader::new(file).lines().skip(1) {
        let line = line.map_err(|e| format!("{}: {e}", path.display()))?;
        let fields: Vec<&str> = line.split(',').collect();
        if fields.len() == columns
            && let Some(row) = parse(&fields)
        {
            rows.push(row);
        }
    }
    Ok(rows)
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 8;
    const HEIGHT: usize = 4;

    fn temp_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("toy_slam_session_{name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        dir
    }

    fn files() -> SessionFiles<'static> {
        SessionFiles {
            camera_info_json: "{}",
            run_config_yaml: "%YAML:1.0\n",
            meta_json: r#"{"frame_width": 8, "frame_height": 4}"#,
        }
    }

    fn pixels(seed: u8) -> Vec<u8> {
        (0..WIDTH * HEIGHT).map(|i| seed.wrapping_add(i as u8)).collect()
    }

    fn record_session(dir: &Path, frame_count: u8) {
        let writer = SessionWriter::start(dir, &files()).unwrap();
        for index in 0..frame_count {
            writer.frame(
                FrameRecord {
                    t_ns: 1_000 + i64::from(index) * 33,
                    exposure_ns: 5_000_000,
                    iso: 400,
                    focus: 0.5,
                    vins_processed: index % 2 == 0,
                    ..FrameRecord::default()
                },
                pixels(index * 10),
            );
            writer.imu(ImuSample {
                t_ns: 990 + i64::from(index) * 33,
                acc: [0.0, 0.0, 9.8],
                gyr: [0.1, -0.2, f64::from(index)],
            });
        }
        writer.raw_imu(RawImuRecord {
            report_id: 1,
            pico_ts_us: 12,
            host_rx_ns: 34,
            values: [1, -2, 3],
        });
        writer.sync(SyncRecord {
            t_ns: 5,
            offset_ns: 1e9,
            drift_ppm: 30.0,
            residual_ns: 1e3,
        });
        writer.stop().unwrap();
    }

    #[test]
    fn round_trip() {
        let dir = temp_dir("round_trip");
        record_session(&dir, 3);

        let mut session = Session::open(&dir).unwrap();

        assert_eq!((session.width, session.height), (WIDTH, HEIGHT));
        assert_eq!(session.frames.len(), 3);
        assert_eq!(session.frames[1].t_ns, 1_033);
        assert_eq!(session.frames[1].iso, 400);
        assert!(!session.frames[1].vins_processed && session.frames[2].vins_processed);
        assert_eq!(session.imu.len(), 3);
        assert_eq!(session.imu[2].gyr, [0.1, -0.2, 2.0]);
        assert_eq!(session.imu[2].acc, [0.0, 0.0, 9.8]);
        let mut frame = Vec::new();
        let record = session.frames[2];
        session.read_frame(&record, &mut frame).unwrap();
        assert_eq!(frame, pixels(20));
        let raw = fs::read_to_string(dir.join(IMU_RAW_CSV)).unwrap();
        assert!(raw.ends_with("1,12,34,1,-2,3\n"));
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn session_cut_short() {
        let dir = temp_dir("cut_short");
        record_session(&dir, 3);
        // Missing bytes of the last frame and a half-written CSV line.
        let frames_path = dir.join(FRAMES_FILE);
        let len = fs::metadata(&frames_path).unwrap().len();
        File::options()
            .write(true)
            .open(&frames_path)
            .unwrap()
            .set_len(len - 5)
            .unwrap();
        let mut imu = File::options().append(true).open(dir.join(IMU_CSV)).unwrap();
        write!(imu, "2000,0.1,0.").unwrap();

        let session = Session::open(&dir).unwrap();

        assert_eq!(session.frames.len(), 2);
        assert_eq!(session.imu.len(), 3);
        fs::remove_dir_all(&dir).unwrap();
    }
}
