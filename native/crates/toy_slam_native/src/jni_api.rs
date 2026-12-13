//! `Java_toyslam_spike_Native_*` exports. Every export runs inside
//! `EnvUnowned::with_env`, which catches panics; errors are logged and turned
//! into default return values, so nothing unwinds into the JVM.

use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard, OnceLock};

use jni::errors::LogErrorAndDefault;
use jni::objects::{JByteArray, JByteBuffer, JClass, JDoubleArray, JLongArray, JString};
use jni::sys::{jboolean, jint, jlong};
use jni::{Env, EnvUnowned};
use pico_hid::{FeatureReport, InputReport, ReportId};

use crate::frame::{self, YuvPlanes};
use crate::imu_stats::ImuStats;
use crate::recorder::{self, Event, Recorder, TextLevel};
use crate::{RERUN_VERSION, VERSION, boot_time_ns};

type JniResult<T> = jni::errors::Result<T>;

#[derive(Default)]
struct State {
    imu_stats: Mutex<ImuStats>,
    recorder: Mutex<Option<Recorder>>,
    last_downscale_us: AtomicU64,
}

fn state() -> &'static State {
    static STATE: OnceLock<State> = OnceLock::new();
    STATE.get_or_init(State::default)
}

/// A panic while holding a lock must not disable the app for good.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn send_to_recorder(event: Event) {
    if let Some(recorder) = lock(&state().recorder).as_ref() {
        recorder.send(event);
    }
}

fn is_recording() -> bool {
    lock(&state().recorder).is_some()
}

fn new_string<'local>(env: &mut Env<'local>, text: &str) -> JniResult<JString<'local>> {
    env.new_string(text)
}

/// # Safety
/// The buffer must stay alive and unmodified while the slice is used, which
/// holds for the duration of the native call that received it.
unsafe fn direct_buffer<'a>(env: &Env, buffer: &JByteBuffer, len: Option<usize>) -> JniResult<&'a [u8]> {
    let address = env.get_direct_buffer_address(buffer)?;
    let capacity = env.get_direct_buffer_capacity(buffer)?;
    let len = len.map_or(capacity, |len| len.min(capacity));
    // SAFETY: GetDirectBufferAddress/Capacity describe one live allocation.
    Ok(unsafe { std::slice::from_raw_parts(address, len) })
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_init<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) {
    unowned_env
        .with_env(|_env| -> JniResult<()> {
            #[cfg(target_os = "android")]
            android_logger::init_once(
                android_logger::Config::default()
                    .with_tag("toy_slam")
                    .with_max_level(log::LevelFilter::Info),
            );
            state();
            log::info!("toy_slam_native {VERSION} initialised");
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_version<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| new_string(env, &format!("toy_slam_native {VERSION}, Rerun {RERUN_VERSION}")))
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_featureReport<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    report_id: jint,
    reporting: jboolean,
    interval_ms: jint,
) -> JByteArray<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let report_id = u8::try_from(report_id)
                .ok()
                .and_then(ReportId::from_u8)
                .ok_or_else(|| jni::errors::Error::ParseFailed(format!("unknown report ID {report_id}")))?;
            let interval_ms = interval_ms.max(0) as u32;
            let report = if reporting {
                FeatureReport::enabled(interval_ms)
            } else {
                FeatureReport::disabled(interval_ms)
            };
            env.byte_array_from_slice(&report.encode(report_id))
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_describeFeature<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    bytes: JByteArray<'local>,
    len: jint,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let bytes = env.convert_byte_array(&bytes)?;
            let len = (len.max(0) as usize).min(bytes.len());
            let text = match FeatureReport::parse(&bytes[..len]) {
                Ok((report_id, report)) => format!(
                    "{}: reporting {} ({}), power {} ({}), interval {} ms, minimum {} ms",
                    report_id.name(),
                    if report.is_reporting() { "on" } else { "off" },
                    report.reporting_state,
                    if report.is_powered() { "on" } else { "off" },
                    report.power_state,
                    report.report_interval_ms,
                    report.minimum_report_interval_ms,
                ),
                Err(error) => format!("invalid feature report: {error}"),
            };
            new_string(env, &text)
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_onImuReport<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    buffer: JByteBuffer<'local>,
    len: jint,
    host_rx_ns: jlong,
) {
    unowned_env
        .with_env(|env| -> JniResult<()> {
            // SAFETY: the buffer outlives this call and Kotlin does not touch it
            // until the call returns.
            let bytes = unsafe { direct_buffer(env, &buffer, Some(len.max(0) as usize))? };
            match InputReport::parse(bytes) {
                Ok(report) => {
                    lock(&state().imu_stats).on_report(&report, host_rx_ns);
                    send_to_recorder(Event::Imu { report, host_rx_ns });
                }
                Err(error) => {
                    lock(&state().imu_stats).on_rejected_report();
                    log::debug!("rejected IMU report: {error}");
                }
            }
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

/// Layout shared with `Native.kt`: per sensor (accel, gyro, temperature)
/// x, y, z, rate Hz, max gap ms; then USB offset spread ms, accepted reports,
/// rejected reports.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_imuStatus<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JDoubleArray<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let snapshot = lock(&state().imu_stats).snapshot(boot_time_ns());
            let mut values = Vec::with_capacity(18);
            for sensor in snapshot.sensors {
                values.extend_from_slice(&sensor.values);
                values.push(sensor.rate_hz);
                values.push(sensor.max_gap_ms);
            }
            values.push(snapshot.usb_offset_spread_ms);
            values.push(snapshot.accepted_reports as f64);
            values.push(snapshot.rejected_reports as f64);
            let array = env.new_double_array(values.len())?;
            array.set_region(env, 0, &values)?;
            Ok(array)
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "system" fn Java_toyslam_spike_Native_onFrame<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    y: JByteBuffer<'local>,
    u: JByteBuffer<'local>,
    v: JByteBuffer<'local>,
    y_row_stride: jint,
    uv_row_stride: jint,
    uv_pixel_stride: jint,
    width: jint,
    height: jint,
    timestamp_ns: jlong,
    delivered_ns: jlong,
) {
    unowned_env
        .with_env(|env| -> JniResult<()> {
            if !is_recording() {
                return Ok(());
            }
            let started = std::time::Instant::now();
            // SAFETY: Kotlin closes the Image only after this call returns.
            let planes = unsafe {
                YuvPlanes {
                    y: direct_buffer(env, &y, None)?,
                    u: direct_buffer(env, &u, None)?,
                    v: direct_buffer(env, &v, None)?,
                    y_row_stride: y_row_stride.max(0) as usize,
                    uv_row_stride: uv_row_stride.max(0) as usize,
                    uv_pixel_stride: uv_pixel_stride.max(0) as usize,
                    width: width.max(0) as usize,
                    height: height.max(0) as usize,
                }
            };
            match frame::downscale_to_rgb(&planes) {
                Ok(image) => {
                    state()
                        .last_downscale_us
                        .store(started.elapsed().as_micros() as u64, Ordering::Relaxed);
                    send_to_recorder(Event::Frame {
                        image,
                        timestamp_ns,
                        delivered_ns,
                    });
                }
                Err(error) => log::warn!("frame rejected: {error}"),
            }
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_onFrameResult<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    timestamp_ns: jlong,
    exposure_ns: jlong,
    rolling_shutter_skew_ns: jlong,
) {
    unowned_env
        .with_env(|_env| -> JniResult<()> {
            send_to_recorder(Event::FrameResult {
                timestamp_ns,
                exposure_ns,
                rolling_shutter_skew_ns,
            });
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_onActivePhysicalId<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    timestamp_ns: jlong,
    id: JString<'local>,
) {
    unowned_env
        .with_env(|env| -> JniResult<()> {
            let id = id.try_to_string(env)?;
            send_to_recorder(Event::ActivePhysicalId { timestamp_ns, id });
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_logText<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    level: jint,
    text: JString<'local>,
) {
    unowned_env
        .with_env(|env| -> JniResult<()> {
            let text = text.try_to_string(env)?;
            send_to_recorder(Event::Text {
                boot_ns: boot_time_ns(),
                level: TextLevel::from_android_priority(level),
                text,
            });
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

/// Returns null on success, else the error message.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_startRecording<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    path: JString<'local>,
    meta: JString<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let path = path.try_to_string(env)?;
            let meta = meta.try_to_string(env)?;
            let mut recorder = lock(&state().recorder);
            let error = if recorder.is_some() {
                Some("already recording".to_string())
            } else {
                match Recorder::start(Path::new(&path), &meta) {
                    Ok(started) => {
                        *recorder = Some(started);
                        None
                    }
                    Err(error) => Some(error),
                }
            };
            match error {
                Some(error) => {
                    log::error!("cannot start recording: {error}");
                    new_string(env, &error)
                }
                None => Ok(JString::default()),
            }
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_stopRecording<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            // Taken out first, so the camera and USB threads stop sending while
            // the recorder flushes.
            let recorder = lock(&state().recorder).take();
            let summary = match recorder {
                Some(recorder) => recorder.stop(),
                None => "not recording".to_string(),
            };
            log::info!("recording stopped: {summary}");
            new_string(env, &summary)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Layout shared with `Native.kt`: recording (0/1), started boot ns, frames,
/// IMU samples, dropped frames, dropped events, JPEG bytes, last downscale µs.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_recordingStatus<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JLongArray<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let mut values = [0i64; 8];
            if let Some(recorder) = lock(&state().recorder).as_ref() {
                let counters = recorder.counters();
                values[..7].copy_from_slice(&[
                    1,
                    recorder.started_ns(),
                    counters.frames_written.load(Ordering::Relaxed) as i64,
                    counters.imu_samples_written.load(Ordering::Relaxed) as i64,
                    counters.dropped_frames.load(Ordering::Relaxed) as i64,
                    counters.dropped_events.load(Ordering::Relaxed) as i64,
                    counters.jpeg_bytes.load(Ordering::Relaxed) as i64,
                ]);
            }
            values[7] = state().last_downscale_us.load(Ordering::Relaxed) as i64;
            let array = env.new_long_array(values.len())?;
            array.set_region(env, 0, &values)?;
            Ok(array)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Returns null on success, else the error message.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_spike_Native_writeTestRecording<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    path: JString<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let path = path.try_to_string(env)?;
            match recorder::write_test_recording(Path::new(&path)) {
                Ok(()) => Ok(JString::default()),
                Err(error) => new_string(env, &error),
            }
        })
        .resolve::<LogErrorAndDefault>()
}
