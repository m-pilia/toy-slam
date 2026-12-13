//! `Java_toyslam_slam_Native_*` exports. Every export runs inside
//! `EnvUnowned::with_env`, which catches panics; errors are logged and turned
//! into default return values, so nothing unwinds into the JVM.

use std::sync::{Mutex, OnceLock};

use jni::errors::LogErrorAndDefault;
use jni::objects::{
    JByteArray, JByteBuffer, JClass, JDoubleArray, JFloatArray, JIntArray, JLongArray, JString,
};
use jni::sys::{jboolean, jfloat, jint, jlong};
use jni::{Env, EnvUnowned};
use pico_hid::{FeatureReport, InputReport, ReportId};
use slam_core::config::{CropRect, factory_intrinsics};
use slam_core::pipeline::downscale_2x;
use slam_core::rrd::CameraModel;

use crate::app::{self, LAYER_COUNT};
use crate::input::{FRAME_HEIGHT, FRAME_WIDTH, FrameResult, Input, InputEvent, lock};
use crate::{RERUN_VERSION, VERSION, boot_time_ns};

type JniResult<T> = jni::errors::Result<T>;

struct State {
    input: Input,
    camera: Mutex<Option<CameraModel>>,
}

fn state() -> &'static State {
    static STATE: OnceLock<State> = OnceLock::new();
    STATE.get_or_init(|| State {
        input: Input::start(),
        camera: Mutex::new(None),
    })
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

/// Any direct `java.nio` buffer; the capacity is in elements of `T`.
///
/// # Safety
/// As `direct_buffer`; Kotlin does not touch the buffer during the call, and
/// `T` is the buffer's element type.
unsafe fn direct_buffer_mut<'a, T>(env: &Env, buffer: &JByteBuffer) -> JniResult<&'a mut [T]> {
    let address = env.get_direct_buffer_address(buffer)?;
    let capacity = env.get_direct_buffer_capacity(buffer)?;
    // SAFETY: see above; FloatBuffer capacity is in elements.
    Ok(unsafe { std::slice::from_raw_parts_mut(address.cast::<T>(), capacity) })
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_init<'local>(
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
pub extern "system" fn Java_toyslam_slam_Native_version<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| new_string(env, &format!("toy_slam_native {VERSION}, Rerun {RERUN_VERSION}")))
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_featureReport<'local>(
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
pub extern "system" fn Java_toyslam_slam_Native_describeFeature<'local>(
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
                    "{}: reporting {}, power {}, interval {} ms, minimum {} ms",
                    report_id.name(),
                    if report.is_reporting() { "on" } else { "off" },
                    if report.is_powered() { "on" } else { "off" },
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
pub extern "system" fn Java_toyslam_slam_Native_onImuReport<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    buffer: JByteBuffer<'local>,
    len: jint,
    host_rx_ns: jlong,
) {
    unowned_env
        .with_env(|env| -> JniResult<()> {
            // SAFETY: Kotlin does not touch the buffer until the call returns.
            let bytes = unsafe { direct_buffer(env, &buffer, Some(len.max(0) as usize))? };
            match InputReport::parse(bytes) {
                Ok(report) => state().input.send(InputEvent::Imu { report, host_rx_ns }),
                Err(error) => {
                    lock(&state().input.shared.imu_stats).on_rejected_report();
                    log::debug!("rejected IMU report: {error}");
                }
            }
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

/// The Y plane of a 640×480 or 1280×960 frame (downscaled 2× here).
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_onFrame<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    y: JByteBuffer<'local>,
    row_stride: jint,
    width: jint,
    height: jint,
    sensor_ts_ns: jlong,
    delivered_ns: jlong,
) {
    unowned_env
        .with_env(|env| -> JniResult<()> {
            // SAFETY: Kotlin closes the Image only after this call returns.
            let plane = unsafe { direct_buffer(env, &y, None)? };
            let (width, height, stride) = (
                width.max(0) as usize,
                height.max(0) as usize,
                row_stride.max(0) as usize,
            );
            if height == 0 || plane.len() < (height - 1) * stride + width {
                log::warn!("frame plane too small");
                return Ok(());
            }
            let pixels = if (width, height) == (FRAME_WIDTH, FRAME_HEIGHT) {
                let mut pixels = Vec::with_capacity(FRAME_WIDTH * FRAME_HEIGHT);
                for row in 0..height {
                    pixels.extend_from_slice(&plane[row * stride..][..width]);
                }
                pixels
            } else if (width, height) == (2 * FRAME_WIDTH, 2 * FRAME_HEIGHT) {
                downscale_2x(plane, width, height, stride).pixels
            } else {
                log::warn!("unsupported frame size {width}x{height}");
                return Ok(());
            };
            state().input.send(InputEvent::Frame {
                sensor_ts_ns,
                delivered_ns,
                pixels,
            });
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_onFrameResult<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    sensor_ts_ns: jlong,
    exposure_ns: jlong,
    skew_ns: jlong,
    iso: jint,
    focus: jfloat,
) {
    unowned_env
        .with_env(|_env| -> JniResult<()> {
            state().input.send(InputEvent::FrameResult(FrameResult {
                sensor_ts_ns,
                exposure_ns,
                skew_ns,
                iso,
                focus,
            }));
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_onThermal<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    headroom: jfloat,
) {
    unowned_env
        .with_env(|_env| -> JniResult<()> {
            state().input.send(InputEvent::Thermal { headroom });
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

/// Calibration YAML from Camera2 factory intrinsics; "error: …" on failure.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_factoryCalibration<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    source_key: JString<'local>,
    intrinsic: JFloatArray<'local>,
    distortion: JFloatArray<'local>,
    crop: JFloatArray<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let source_key = source_key.try_to_string(env)?;
            let read = |array: &JFloatArray, len: usize| -> JniResult<Option<Vec<f64>>> {
                if array.len(env)? != len {
                    return Ok(None);
                }
                let mut values = vec![0f32; len];
                array.get_region(env, 0, &mut values)?;
                Ok(Some(values.into_iter().map(f64::from).collect()))
            };
            let (Some(k), Some(d), Some(c)) = (read(&intrinsic, 5)?, read(&distortion, 5)?, read(&crop, 4)?)
            else {
                return new_string(
                    env,
                    "error: expected 5 intrinsics, 5 distortion and 4 crop values",
                );
            };
            let result = factory_intrinsics(
                [k[0], k[1], k[2], k[3], k[4]],
                [d[0], d[1], d[2], d[3], d[4]],
                CropRect {
                    left: c[0],
                    top: c[1],
                    width: c[2],
                    height: c[3],
                },
                (FRAME_WIDTH as u32, FRAME_HEIGHT as u32),
            );
            if let Some(warning) = result.warning {
                log::warn!("{source_key}: {warning}");
            }
            new_string(env, &result.calibration.to_yaml(&source_key))
        })
        .resolve::<LogErrorAndDefault>()
}

/// "PINHOLE (kalibr), extrinsic, td" or "error: …".
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_describeCalibration<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    yaml: JString<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let yaml = yaml.try_to_string(env)?;
            let text = match slam_core::config::Calibration::from_yaml(&yaml) {
                Ok(calibration) => format!(
                    "{} ({}), {}×{}{}{}",
                    calibration.intrinsics.model_type(),
                    calibration.origin.name(),
                    calibration.width,
                    calibration.height,
                    if calibration.extrinsic.is_some() {
                        ", extrinsic"
                    } else {
                        ""
                    },
                    calibration
                        .td_s
                        .map_or(String::new(), |td| format!(", td {:.1} ms", td * 1e3)),
                ),
                Err(error) => format!("error: {error}"),
            };
            new_string(env, &text)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Returns null on success, else the error message. Blocks while the
/// vocabulary loads (a second or two).
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_startRun<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    request: JString<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let request = request.try_to_string(env)?;
            match app::start_run(&state().input.shared, &request) {
                Ok(camera) => {
                    *lock(&state().camera) = Some(camera);
                    Ok(JString::default())
                }
                Err(error) => {
                    log::error!("cannot start run: {error}");
                    new_string(env, &error)
                }
            }
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_stopRun<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let summary = app::stop_run(&state().input.shared);
            log::info!("run stopped: {summary}");
            new_string(env, &summary)
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_resetSlam<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) {
    unowned_env
        .with_env(|_env| -> JniResult<()> {
            app::reset_slam(&state().input.shared);
            Ok(())
        })
        .resolve::<LogErrorAndDefault>()
}

/// Layout: `app::STATUS_*`.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_status<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JDoubleArray<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let (values, _) = app::status(&state().input.shared);
            let array = env.new_double_array(values.len())?;
            array.set_region(env, 0, &values)?;
            Ok(array)
        })
        .resolve::<LogErrorAndDefault>()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_statusMessage<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JString<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let (_, message) = app::status(&state().input.shared);
            new_string(env, &message)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Layout shared with `Native.kt`: per sensor (accel, gyro, temperature)
/// x, y, z, rate Hz, max gap ms; then USB offset spread ms, accepted and
/// rejected reports; clock offset ms, drift ppm, residual ms; delivery
/// latency ms, rolling-shutter skew ms, exposure ms.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_imuValues<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
) -> JDoubleArray<'local> {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let shared = &state().input.shared;
            let now_ns = boot_time_ns();
            let snapshot = lock(&shared.imu_stats).snapshot(now_ns);
            let mut values = Vec::with_capacity(24);
            for sensor in snapshot.sensors {
                values.extend_from_slice(&sensor.values);
                values.push(sensor.rate_hz);
                values.push(sensor.max_gap_ms);
            }
            values.push(snapshot.usb_offset_spread_ms);
            values.push(snapshot.accepted_reports as f64);
            values.push(snapshot.rejected_reports as f64);
            match *lock(&shared.fit) {
                Some(fit) => {
                    let pico_us = (fit.reference_pico_ns / 1000) as u64;
                    values.extend([
                        fit.offset_at_ns(pico_us) * 1e-6,
                        fit.drift_ppm(),
                        fit.residual_ns * 1e-6,
                    ]);
                }
                None => values.extend([f64::NAN; 3]),
            }
            use std::sync::atomic::Ordering::Relaxed;
            let counters = &shared.counters;
            for value in [
                counters.last_delivery_latency_ns.load(Relaxed),
                counters.last_skew_ns.load(Relaxed),
                counters.last_exposure_ns.load(Relaxed),
            ] {
                values.push(value as f64 * 1e-6);
            }
            let array = env.new_double_array(values.len())?;
            array.set_region(env, 0, &values)?;
            Ok(array)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Fills `out` with rows of 7 floats (seconds ago, accel xyz, gyro xyz) over
/// the last 10 s; returns the row count.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_imuPlot<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    out: JFloatArray<'local>,
) -> jint {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let max_rows = out.len(env)? / 7;
            let rows = lock(&state().input.shared.imu_stats).plot(boot_time_ns(), max_rows);
            let rows = &rows[..rows.len().min(max_rows)];
            out.set_region(env, 0, rows.as_flattened())?;
            Ok(rows.len() as jint)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Copies the last frame VINS processed (320×240) into `pixels` and its
/// features as (x, y, track count) in 320×240 pixels into `features`; without
/// VINS (calibration recordings), the latest camera frame and no features.
/// Returns the feature count, or -1 without a frame.
#[unsafe(no_mangle)]
pub extern "system" fn Java_toyslam_slam_Native_processedFrame<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    pixels: JByteBuffer<'local>,
    features: JFloatArray<'local>,
) -> jint {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let guard = lock(&state().input.shared.run);
            let Some(run) = guard.as_ref() else {
                return Ok(-1);
            };
            let (image, tracked) = match &run.pipeline {
                Some(pipeline) => match pipeline.state().processed_frame.clone() {
                    Some(frame) => (frame.image, frame.features),
                    None => return Ok(-1),
                },
                None => match &run.preview {
                    Some(preview) => (preview.clone(), Vec::new()),
                    None => return Ok(-1),
                },
            };
            drop(guard);
            // SAFETY: Kotlin does not touch the buffer during the call.
            let out = unsafe { direct_buffer_mut::<u8>(env, &pixels)? };
            let len = out.len().min(image.pixels.len());
            out[..len].copy_from_slice(&image.pixels[..len]);
            let max_features = features.len(env)? / 3;
            let values: Vec<f32> = tracked
                .iter()
                .take(max_features)
                .flat_map(|f| [f.pixel[0] * 0.5, f.pixel[1] * 0.5, f.track_count as f32])
                .collect();
            features.set_region(env, 0, &values)?;
            Ok((values.len() / 3) as jint)
        })
        .resolve::<LogErrorAndDefault>()
}

/// Fills the 3D layers whose version differs from `versions` (updated in
/// place) into the direct FloatBuffers (xyz per vertex), setting `counts`
/// (vertices per layer). `camera` gets the camera-to-world matrix
/// (column-major) followed by the frustum half-angle tangents x, y; returns
/// whether a camera pose exists.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "system" fn Java_toyslam_slam_Native_fill3d<'local>(
    mut unowned_env: EnvUnowned<'local>,
    _class: JClass<'local>,
    versions: JLongArray<'local>,
    counts: JIntArray<'local>,
    // FloatBuffers, declared as ByteBuffer: JNI passes any object reference.
    odometry: JByteBuffer<'local>,
    corrected: JByteBuffer<'local>,
    map_points: JByteBuffer<'local>,
    window_points: JByteBuffer<'local>,
    loops: JByteBuffer<'local>,
    camera: JFloatArray<'local>,
) -> jboolean {
    unowned_env
        .with_env(|env| -> JniResult<_> {
            let run = lock(&state().input.shared.run);
            let Some(pipeline) = run.as_ref().and_then(|run| run.pipeline.as_ref()) else {
                return Ok(false);
            };
            let slam = pipeline.state();
            let current = app::layer_versions(&slam.map);
            let mut known = [0i64; LAYER_COUNT];
            versions.get_region(env, 0, &mut known)?;
            let mut layer_counts = [0i32; LAYER_COUNT];
            counts.get_region(env, 0, &mut layer_counts)?;
            let buffers = [&odometry, &corrected, &map_points, &window_points, &loops];
            for layer in 0..LAYER_COUNT {
                if known[layer] as u64 == current[layer] {
                    continue;
                }
                let vertices = app::layer_vertices(&slam.map, layer);
                // SAFETY: Kotlin does not touch the buffers during the call.
                let out = unsafe { direct_buffer_mut::<f32>(env, buffers[layer])? };
                let count = vertices.len().min(out.len() / 3);
                out[..count * 3].copy_from_slice(vertices[..count].as_flattened());
                layer_counts[layer] = count as i32;
                known[layer] = current[layer] as i64;
            }
            versions.set_region(env, 0, &known)?;
            counts.set_region(env, 0, &layer_counts)?;
            let Some(matrix) = app::camera_matrix(&slam.map) else {
                return Ok(false);
            };
            let model = lock(&state().camera).unwrap_or(CameraModel {
                focal: [500.0, 500.0],
                principal_point: [320.0, 240.0],
                resolution: [640.0, 480.0],
            });
            let mut values = matrix.to_vec();
            values.push(model.resolution[0] / 2.0 / model.focal[0]);
            values.push(model.resolution[1] / 2.0 / model.focal[1]);
            camera.set_region(env, 0, &values)?;
            Ok(true)
        })
        .resolve::<LogErrorAndDefault>()
}
