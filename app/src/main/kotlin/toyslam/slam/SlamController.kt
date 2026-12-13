package toyslam.slam

import android.content.Context
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.PowerManager
import android.os.SystemClock
import android.util.Log
import android.util.Size
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import org.json.JSONArray
import org.json.JSONObject
import toyslam.slam.camera.CalibrationOrigin
import toyslam.slam.camera.Calibrations
import toyslam.slam.camera.CameraProbe
import toyslam.slam.camera.CameraProbeResult
import toyslam.slam.camera.CameraSource
import toyslam.slam.camera.CameraStreamer
import toyslam.slam.camera.ExposureSettings
import toyslam.slam.camera.SourceCalibration
import toyslam.slam.recording.Recording
import toyslam.slam.usb.PicoImu
import java.io.File
import java.io.IOException

private const val CAMERA_READY_TIMEOUT_MS = 10_000L
private const val THERMAL_PERIOD_MS = 1_000L
/** Calibration recordings: short exposure limits motion blur. */
private const val CALIBRATION_MAX_EXPOSURE_MS = 3f
private val SUPPORT_FILES = listOf("brief_k10L6.bin", "brief_pattern.yml")

enum class RunKind { SLAM, CALIBRATION }

data class RunState(
    val kind: RunKind? = null,
    /** Starting or stopping. */
    val busy: Boolean = false,
    val message: String = "",
)

/** Owns the camera, IMU, settings and runs; the actions of the UI. */
class SlamController(private val context: Context) {
    private val cameraManager = context.getSystemService(CameraManager::class.java)
    private val powerManager = context.getSystemService(PowerManager::class.java)
    private val cameraThread = HandlerThread("camera").apply { start() }
    private val cameraHandler = Handler(cameraThread.looper)
    private val recording = Recording(context)

    val settingsStore = SettingsStore(context)
    val streamer = CameraStreamer(cameraManager, cameraHandler)
    val imu = PicoImu(context)
    val calibrations = Calibrations(context, cameraManager)

    private val mutableProbe = MutableStateFlow<CameraProbeResult?>(null)
    val probe: StateFlow<CameraProbeResult?> = mutableProbe
    private val mutableProbeState = MutableStateFlow("waiting for camera permission")
    val probeState: StateFlow<String> = mutableProbeState
    private val mutableRun = MutableStateFlow(RunState())
    val run: StateFlow<RunState> = mutableRun
    private val mutableThermal = MutableStateFlow("")
    val thermal: StateFlow<String> = mutableThermal

    @Volatile private var rrdTarget: Recording.Target? = null

    init {
        Thread({ copySupportFiles() }, "support_files").start()
        cameraHandler.post(object : Runnable {
            override fun run() {
                pollThermal()
                cameraHandler.postDelayed(this, THERMAL_PERIOD_MS)
            }
        })
    }

    val sources: List<CameraSource> get() = probe.value?.sources.orEmpty()

    fun selectedSource(): CameraSource? {
        val key = settingsStore.settings.value.sourceKey
        return sources.firstOrNull { it.key == key } ?: sources.firstOrNull()
    }

    fun calibrationFor(source: CameraSource): SourceCalibration {
        val size = streamSize(source) ?: Size(640, 480)
        return calibrations.forSource(source, size.width, size.height)
    }

    fun runProbe() {
        mutableProbeState.value = "probing…"
        Thread({
            try {
                val result = CameraProbe(cameraManager, cameraHandler).run()
                mutableProbe.value = result
                mutableProbeState.value = "${result.sources.size} sources"
            } catch (e: Exception) {
                Log.e(Native.TAG, "camera probe failed", e)
                mutableProbeState.value = "probe failed: ${CameraProbe.describe(e)}"
            }
        }, "camera_probe").start()
    }

    fun saveProbeReport(): String {
        val report = probe.value?.report ?: return "no report"
        return recording.writePublicFile("${Recording.timestamp()}_cameras.json", "application/json") {
            try {
                it.writeText(report.toString(2))
                null
            } catch (e: IOException) {
                e.toString()
            }
        }
    }

    fun start(kind: RunKind) {
        if (mutableRun.value.kind != null || mutableRun.value.busy) return
        mutableRun.value = RunState(busy = true, message = "starting…")
        Thread({
            val error = try {
                startBlocking(kind)
            } catch (e: Exception) {
                Log.e(Native.TAG, "start failed", e)
                e.toString()
            }
            if (error != null) {
                streamer.close()
                mutableRun.value = RunState(message = error)
            } else {
                mutableRun.value = RunState(kind = kind, message = "")
            }
        }, "run_start").start()
    }

    fun stop() {
        if (mutableRun.value.kind == null) return
        mutableRun.value = mutableRun.value.copy(busy = true, message = "stopping…")
        Thread({
            val summary = Native.stopRun()
            streamer.close()
            val rrd = rrdTarget?.let { recording.finish(it) }
            rrdTarget = null
            mutableRun.value = RunState(message = listOfNotNull(summary, rrd).joinToString(", "))
        }, "run_stop").start()
    }

    fun reset() {
        Thread({ Native.resetSlam() }, "run_reset").start()
    }

    fun release() {
        if (mutableRun.value.kind != null) {
            Native.stopRun()
        }
        streamer.close()
        cameraThread.quitSafely()
    }

    /** Returns null on success, else the error. Runs off the main thread. */
    private fun startBlocking(kind: RunKind): String? {
        val settings = settingsStore.settings.value
        val source = selectedSource() ?: return "no camera source"
        val size = streamSize(source) ?: return "${source.label}: no 640×480 or 1280×960 YUV stream"
        val calibration = calibrations.forSource(source, size.width, size.height)
        val calibrationYaml = calibration.yaml
        if (kind == RunKind.SLAM) {
            if (calibrationYaml == null) return "${source.key}: ${calibration.description}"
            settings.mountError()?.let { return it }
        }
        if (SUPPORT_FILES.any { !File(context.filesDir, it).isFile }) {
            return "vocabulary not installed yet, try again"
        }

        val exposureMs = if (kind == RunKind.CALIBRATION) {
            settings.exposureMs.coerceAtMost(CALIBRATION_MAX_EXPOSURE_MS)
        } else {
            settings.exposureMs
        }
        streamer.open(source, size, ExposureSettings(settings.fps, settings.autoExposure, exposureMs, settings.iso))
        val deadline = SystemClock.elapsedRealtime() + CAMERA_READY_TIMEOUT_MS
        while (true) {
            val status = streamer.status.value
            if (status.state.startsWith("error")) return "camera ${status.state}"
            if (status.state == "streaming" && status.exposureReady && status.rollingShutterSkewNs >= 0 && status.frames > 0) {
                break
            }
            if (SystemClock.elapsedRealtime() > deadline) return "camera not ready (${status.state})"
            Thread.sleep(50)
        }
        val camera = streamer.status.value

        val timestamp = Recording.timestamp()
        val sessionDir = if (settings.recordSession || kind == RunKind.CALIBRATION) {
            recording.sessionDirectory(timestamp)
        } else {
            null
        }
        val rrd = if (settings.recordRrd && kind == RunKind.SLAM) recording.rrdTarget(timestamp) else null
        val request = JSONObject()
            .put("calibration_yaml", calibrationYaml ?: placeholderCalibration(size))
            .put("imu_x", settings.imuX)
            .put("imu_y", settings.imuY)
            .put("camera_in_imu_cm", JSONArray(settings.cameraInImuCm.map { it.toDouble() }))
            .put(
                "vins",
                JSONObject()
                    .put("freq", settings.freq)
                    .put("max_cnt", settings.maxCnt)
                    .put("loop_closure", settings.loopClosure)
                    .put("estimate_td", settings.estimateTd)
                    .put("rolling_shutter", settings.rollingShutter),
            )
            .put("rolling_shutter_tr_s", camera.rollingShutterSkewNs / 1e9)
            .put("vins_enabled", kind == RunKind.SLAM)
            .put("files_dir", context.filesDir.path)
            .put("meta_markdown", metaMarkdown(source, calibration, camera))
            .put("meta_json", metaJson(source, calibration, kind))
            .put("camera_info_json", cameraInfo(source).toString(2))
        sessionDir?.let { request.put("session_dir", it.path) }
        rrd?.let { request.put("rrd_path", it.file.path) }
        val error = Native.startRun(request.toString())
        if (error == null) {
            rrdTarget = rrd
            Log.i(Native.TAG, "run started: $kind ${source.key}, session $sessionDir, rrd ${rrd?.file}")
        }
        return error
    }

    /** Calibration recordings need no calibration; the run config needs one. */
    private fun placeholderCalibration(size: Size): String =
        """
        origin: factory
        model_type: PINHOLE
        image_width: 640
        image_height: 480
        intrinsics: [500.0, 500.0, 320.0, 240.0]
        distortion: [0.0, 0.0, 0.0, 0.0]
        """.trimIndent() + "\n# stream ${size.width}x${size.height}\n"

    private fun streamSize(source: CameraSource): Size? =
        CameraProbe.chooseStreamSize(cameraManager.getCameraCharacteristics(source.streamCameraId))

    private fun copySupportFiles() {
        for (name in SUPPORT_FILES) {
            val target = File(context.filesDir, name)
            if (target.isFile) continue
            val partial = File(context.filesDir, "$name.partial")
            context.assets.open(name).use { input -> partial.outputStream().use { input.copyTo(it) } }
            partial.renameTo(target)
            Log.i(Native.TAG, "installed $name")
        }
    }

    private fun pollThermal() {
        val headroom = powerManager.getThermalHeadroom(10)
        val status = when (powerManager.currentThermalStatus) {
            PowerManager.THERMAL_STATUS_NONE -> "none"
            PowerManager.THERMAL_STATUS_LIGHT -> "light"
            PowerManager.THERMAL_STATUS_MODERATE -> "moderate"
            PowerManager.THERMAL_STATUS_SEVERE -> "SEVERE"
            PowerManager.THERMAL_STATUS_CRITICAL -> "CRITICAL"
            else -> "SHUTDOWN"
        }
        mutableThermal.value = if (headroom.isNaN()) status else "$status, headroom %.2f".format(headroom)
        if (!headroom.isNaN()) {
            Native.onThermal(headroom)
        }
    }

    private fun metaMarkdown(source: CameraSource, calibration: SourceCalibration, camera: toyslam.slam.camera.CameraStatus): String =
        buildString {
            appendLine("# toy_slam run")
            appendLine()
            appendLine("- ${Build.MANUFACTURER} ${Build.MODEL}, Android ${Build.VERSION.RELEASE} (API ${Build.VERSION.SDK_INT})")
            appendLine("- app ${BuildConfig.VERSION_NAME}, ${Native.version()}")
            appendLine("- source `${source.key}`: ${source.label}")
            appendLine("- calibration: ${calibration.origin.name.lowercase()}, ${calibration.description}")
            appendLine("- camera: ${camera.size}, fps range ${camera.fpsRange}, exposure %.2f ms, ISO ${camera.iso}, skew %.2f ms, OIS ${camera.oisMode}, stab. ${camera.videoStabilization}, distortion correction ${camera.distortionCorrection}, focus ${camera.focusDiopters} dpt"
                .format(camera.exposureMs, camera.rollingShutterSkewNs / 1e6))
            appendLine("- IMU: ${imu.state.value.connection}")
            imu.state.value.readback.forEach { appendLine("  - $it") }
        }

    private fun metaJson(source: CameraSource, calibration: SourceCalibration, kind: RunKind): JSONObject =
        JSONObject()
            .put("kind", kind.name.lowercase())
            .put("app_version", BuildConfig.VERSION_NAME)
            .put("device", "${Build.MANUFACTURER} ${Build.MODEL} (${Build.DEVICE}), Android ${Build.VERSION.RELEASE}")
            .put("source_key", source.key)
            .put("source_label", source.label)
            .put("calibration_origin", if (calibration.origin == CalibrationOrigin.UNCALIBRATED) "none" else calibration.origin.name.lowercase())
            .put("imu", JSONArray(imu.state.value.readback))

    private fun cameraInfo(source: CameraSource): JSONObject {
        val c = cameraManager.getCameraCharacteristics(source.streamCameraId)
        val status = streamer.status.value
        return JSONObject()
            .put("source_key", source.key)
            .put("label", source.label)
            .put("size", status.size?.toString())
            .put("fps_range", status.fpsRange)
            .put("timestamp_source", status.timestampSource)
            .put("exposure_ms", status.exposureMs)
            .put("iso", status.iso)
            .put("rolling_shutter_skew_ns", status.rollingShutterSkewNs)
            .put("ois", status.oisMode)
            .put("video_stabilization", status.videoStabilization)
            .put("distortion_correction", status.distortionCorrection)
            .put("focus_diopters", status.focusDiopters?.toDouble())
            .put("intrinsic_calibration", c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)?.let { JSONArray(it.toList()) })
            .put("distortion", c.get(CameraCharacteristics.LENS_DISTORTION)?.let { JSONArray(it.toList()) })
            .put("pre_correction_active_array", c.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE)?.flattenToString())
            .put("active_array", c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)?.flattenToString())
            .put("sensor_orientation", c.get(CameraCharacteristics.SENSOR_ORIENTATION))
    }
}
