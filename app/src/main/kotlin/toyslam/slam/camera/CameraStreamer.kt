package toyslam.slam.camera

import android.annotation.SuppressLint
import android.graphics.ImageFormat
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.ImageReader
import android.os.Handler
import android.os.SystemClock
import android.util.Log
import android.util.Range
import android.util.Size
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import toyslam.slam.Native
import java.util.concurrent.Executor
import kotlin.math.roundToInt

private const val MAX_IMAGES = 4
/** Frames of auto exposure before switching to manual exposure. */
private const val AE_WARMUP_FRAMES = 30
private const val STATUS_PERIOD_NS = 200_000_000L

/** Frame rate and how exposure is controlled; times in ms. */
data class ExposureSettings(val fps: Int, val auto: Boolean, val exposureMs: Float, val iso: Int)

data class CameraStatus(
    val state: String = "closed",
    val source: CameraSource? = null,
    val size: Size? = null,
    val timestampSource: String = "",
    val fps: Double = 0.0,
    /** The AE target FPS range requested, or "default" if none fits. */
    val fpsRange: String = "",
    val frames: Long = 0,
    /** Manual exposure applied, or auto exposure requested. */
    val exposureReady: Boolean = false,
    val oisMode: String = "",
    val videoStabilization: String = "",
    val distortionCorrection: String = "",
    val focusDiopters: Float? = null,
    val exposureMs: Double = Double.NaN,
    val iso: Int = 0,
    val rollingShutterSkewNs: Long = -1,
    val latencyMs: Double = Double.NaN,
)

/**
 * Streams one [CameraSource] as YUV_420_888 to [Native.onFrame], with the
 * settings VINS needs: no OIS, stabilization or distortion correction, fixed
 * focus and (by default) manual exposure.
 */
class CameraStreamer(private val manager: CameraManager, private val handler: Handler) {
    private val executor = Executor { handler.post(it) }
    private val mutableStatus = MutableStateFlow(CameraStatus())
    val status: StateFlow<CameraStatus> = mutableStatus

    // Only touched on the handler thread.
    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var reader: ImageReader? = null
    private var current = CameraStatus()
    private var exposure = ExposureSettings(fps = 30, auto = false, exposureMs = 5f, iso = 0)
    private var warmupFrames = 0
    private var aeExposureNs = 0L
    private var aeIso = 0
    private val frameTimestamps = ArrayDeque<Long>()
    private var lastPublishNs = 0L

    fun open(source: CameraSource, size: Size, exposure: ExposureSettings) {
        handler.post {
            closeOnHandler()
            this.exposure = exposure
            openOnHandler(source, size)
        }
    }

    fun close() {
        handler.post { closeOnHandler() }
    }

    @SuppressLint("MissingPermission")
    private fun openOnHandler(source: CameraSource, size: Size) {
        val streamCharacteristics = manager.getCameraCharacteristics(source.streamCameraId)
        current = CameraStatus(
            state = "opening",
            source = source,
            size = size,
            timestampSource = CameraProbe.timestampSourceName(
                streamCharacteristics.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE)
            ),
        )
        publish(force = true)
        log(Log.INFO, "camera: opening ${source.label} at $size")
        try {
            manager.openCamera(source.cameraId, executor, object : CameraDevice.StateCallback() {
                override fun onOpened(camera: CameraDevice) {
                    device = camera
                    startSession(camera, source, size)
                }

                override fun onDisconnected(camera: CameraDevice) {
                    fail(camera, "disconnected")
                }

                override fun onError(camera: CameraDevice, error: Int) {
                    fail(camera, "error ${CameraProbe.cameraErrorName(error)}")
                }
            })
        } catch (e: Exception) {
            failState("open failed: ${CameraProbe.describe(e)}")
        }
    }

    private fun startSession(camera: CameraDevice, source: CameraSource, size: Size) {
        val imageReader = ImageReader.newInstance(size.width, size.height, ImageFormat.YUV_420_888, MAX_IMAGES)
        reader = imageReader
        imageReader.setOnImageAvailableListener(::onImageAvailable, handler)
        val output = OutputConfiguration(imageReader.surface).apply { source.physicalId?.let(::setPhysicalCameraId) }
        val configuration = SessionConfiguration(
            SessionConfiguration.SESSION_REGULAR,
            listOf(output),
            executor,
            object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(configured: CameraCaptureSession) {
                    session = configured
                    warmupFrames = 0
                    val manual = !exposure.auto && supportsManualSensor(source)
                    setRepeating(camera, configured, source, manual = false)
                    current = current.copy(state = "streaming", exposureReady = !manual)
                    if (!manual && !exposure.auto) {
                        log(Log.WARN, "camera: no MANUAL_SENSOR, keeping auto exposure")
                    }
                    publish(force = true)
                }

                override fun onConfigureFailed(configured: CameraCaptureSession) {
                    fail(camera, "session configuration failed")
                }
            },
        )
        try {
            camera.createCaptureSession(configuration)
        } catch (e: Exception) {
            fail(camera, "createCaptureSession: ${CameraProbe.describe(e)}")
        }
    }

    private fun supportsManualSensor(source: CameraSource): Boolean =
        manager.getCameraCharacteristics(source.cameraId).get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES)
            ?.contains(CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR) == true

    private fun setRepeating(camera: CameraDevice, session: CameraCaptureSession, source: CameraSource, manual: Boolean) {
        val logical = manager.getCameraCharacteristics(source.cameraId)
        val stream = manager.getCameraCharacteristics(source.streamCameraId)
        val builder = source.physicalId
            ?.let { camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD, setOf(it)) }
            ?: camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD)
        builder.addTarget(reader!!.surface)

        val fpsRange = chooseFpsRange(logical, exposure.fps)
        fpsRange?.let { builder.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, it) }
        current = current.copy(fpsRange = fpsRange?.toString() ?: "default")
        builder.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
        if (manual) {
            val frameDurationNs = 1_000_000_000L / exposure.fps
            // The exposure cannot exceed the frame duration.
            val exposureNs = (exposure.exposureMs * 1e6).toLong().coerceAtMost(frameDurationNs)
            builder.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_OFF)
            builder.set(CaptureRequest.SENSOR_EXPOSURE_TIME, exposureNs)
            builder.set(CaptureRequest.SENSOR_SENSITIVITY, manualIso(stream, exposureNs))
            builder.set(CaptureRequest.SENSOR_FRAME_DURATION, frameDurationNs)
        } else {
            builder.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON)
        }

        // Fixed focus: the calibration holds for one focus distance only.
        val minimumFocus = stream.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f
        if (minimumFocus > 0f) {
            builder.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_OFF)
            val focus = stream.get(CameraCharacteristics.LENS_INFO_HYPERFOCAL_DISTANCE) ?: 0f
            builder.set(CaptureRequest.LENS_FOCUS_DISTANCE, focus)
        }

        val videoStabilizationModes =
            logical.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES) ?: intArrayOf()
        if (CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF in videoStabilizationModes) {
            builder.set(
                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF,
            )
        }
        // The stream geometry must match the calibration, which refers to the
        // uncorrected image.
        val distortionModes = stream.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES) ?: intArrayOf()
        if (CameraMetadata.DISTORTION_CORRECTION_MODE_OFF in distortionModes) {
            builder.set(CaptureRequest.DISTORTION_CORRECTION_MODE, CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
        }
        val oisOff = CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF
        if (oisOff in (logical.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION) ?: intArrayOf())) {
            builder.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, oisOff)
        }
        source.physicalId?.let { physicalId ->
            val modes = stream.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION) ?: intArrayOf()
            if (oisOff in modes) {
                builder.setPhysicalCameraKey(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, oisOff, physicalId)
            }
        }
        source.zoomRatio?.let { builder.set(CaptureRequest.CONTROL_ZOOM_RATIO, it) }

        try {
            session.setSingleRepeatingRequest(builder.build(), executor, captureCallback)
        } catch (e: Exception) {
            fail(camera, "setRepeatingRequest: ${CameraProbe.describe(e)}")
        }
    }

    /** [fps, fps] if offered, else the tightest offered range containing fps. */
    private fun chooseFpsRange(characteristics: CameraCharacteristics, fps: Int): Range<Int>? {
        val ranges = characteristics.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES).orEmpty()
        return ranges.firstOrNull { it.lower == fps && it.upper == fps }
            ?: ranges.filter { fps in it }.minByOrNull { it.upper - it.lower }
    }

    /** The configured ISO, or the one keeping auto exposure's brightness. */
    private fun manualIso(stream: CameraCharacteristics, exposureNs: Long): Int {
        val range = stream.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE) ?: Range(100, 3200)
        val iso = if (exposure.iso > 0) {
            exposure.iso
        } else if (aeExposureNs > 0 && aeIso > 0) {
            (aeIso.toDouble() * aeExposureNs / exposureNs).roundToInt()
        } else {
            range.upper / 2
        }
        return range.clamp(iso)
    }

    private val captureCallback = object : CameraCaptureSession.CaptureCallback() {
        override fun onCaptureCompleted(
            session: CameraCaptureSession,
            request: CaptureRequest,
            result: TotalCaptureResult,
        ) {
            val source = current.source ?: return
            val streamResult: CaptureResult =
                source.physicalId?.let { result.physicalCameraTotalResults[it] } ?: result
            val timestampNs = streamResult.get(CaptureResult.SENSOR_TIMESTAMP) ?: return
            val exposureNs = streamResult.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L
            val skewNs = streamResult.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW) ?: 0L
            val iso = streamResult.get(CaptureResult.SENSOR_SENSITIVITY) ?: 0
            val focus = streamResult.get(CaptureResult.LENS_FOCUS_DISTANCE) ?: 0f
            Native.onFrameResult(timestampNs, exposureNs, skewNs, iso, focus)
            current = current.copy(
                oisMode = CameraProbe.oisModeName(streamResult.get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE)),
                videoStabilization = CameraProbe.videoStabilizationModeName(
                    result.get(CaptureResult.CONTROL_VIDEO_STABILIZATION_MODE)
                ),
                distortionCorrection = when (streamResult.get(CaptureResult.DISTORTION_CORRECTION_MODE)) {
                    CameraMetadata.DISTORTION_CORRECTION_MODE_OFF -> "OFF"
                    null -> "n/a"
                    else -> "ON"
                },
                focusDiopters = focus,
                exposureMs = exposureNs / 1e6,
                iso = iso,
                rollingShutterSkewNs = skewNs,
            )
            if (!current.exposureReady) {
                warmupFrames++
                if (warmupFrames >= AE_WARMUP_FRAMES) {
                    aeExposureNs = exposureNs
                    aeIso = iso
                    val camera = device ?: return
                    setRepeating(camera, session, source, manual = true)
                    current = current.copy(exposureReady = true)
                    log(Log.INFO, "camera: manual exposure ${exposure.exposureMs} ms (AE chose ${exposureNs / 1e6} ms, ISO $iso)")
                    publish(force = true)
                }
            }
        }
    }

    private fun onImageAvailable(imageReader: ImageReader) {
        val image = imageReader.acquireNextImage() ?: return
        val deliveredNs = SystemClock.elapsedRealtimeNanos()
        val timestampNs = image.timestamp
        image.use {
            val y = it.planes[0]
            Native.onFrame(y.buffer, y.rowStride, it.width, it.height, timestampNs, deliveredNs)
        }
        frameTimestamps.addLast(deliveredNs)
        while (frameTimestamps.first() < deliveredNs - 1_000_000_000L) {
            frameTimestamps.removeFirst()
        }
        current = current.copy(
            frames = current.frames + 1,
            fps = frameTimestamps.size.toDouble(),
            latencyMs = (deliveredNs - timestampNs) / 1e6,
        )
        publish(force = false)
    }

    private fun publish(force: Boolean) {
        val now = SystemClock.elapsedRealtimeNanos()
        if (!force && now - lastPublishNs < STATUS_PERIOD_NS) {
            return
        }
        lastPublishNs = now
        mutableStatus.value = current
    }

    private fun fail(camera: CameraDevice, message: String) {
        if (device == camera || device == null) {
            failState(message)
        }
        camera.close()
    }

    private fun failState(message: String) {
        log(Log.ERROR, "camera: $message")
        closeOnHandler()
        current = current.copy(state = "error: $message")
        publish(force = true)
    }

    private fun closeOnHandler() {
        val wasOpen = device != null
        session?.close()
        session = null
        device?.close()
        device = null
        reader?.close()
        reader = null
        frameTimestamps.clear()
        if (wasOpen) {
            log(Log.INFO, "camera: closed")
            current = CameraStatus()
            publish(force = true)
        }
    }

    private fun log(priority: Int, text: String) {
        Log.println(priority, Native.TAG, text)
    }
}
