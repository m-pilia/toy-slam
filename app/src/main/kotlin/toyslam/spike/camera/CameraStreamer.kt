package toyslam.spike.camera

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
import android.view.Surface
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import toyslam.spike.Native
import java.util.concurrent.Executor

private const val MAX_IMAGES = 4
private const val TARGET_FPS = 30
private const val LATENCY_HISTORY = 300
private const val STATUS_PERIOD_NS = 200_000_000L

data class CameraStatus(
    val state: String = "closed",
    val source: CameraSource? = null,
    val size: Size? = null,
    val fpsRange: String = "",
    val timestampSource: String = "",
    val fps: Double = 0.0,
    val frames: Long = 0,
    val oisMode: String = "",
    val videoStabilization: String = "",
    val zoomRatio: Float? = null,
    val activePhysicalId: String? = null,
    val exposureMs: Double = Double.NaN,
    val rollingShutterSkewMs: Double = Double.NaN,
    val latencyMs: Double = Double.NaN,
    val latencyMedianMs: Double = Double.NaN,
    val latencyP99Ms: Double = Double.NaN,
)

/** Streams one [CameraSource] to a preview surface and to [Native.onFrame]. */
class CameraStreamer(private val manager: CameraManager, private val handler: Handler) {
    private val executor = Executor { handler.post(it) }
    private val mutableStatus = MutableStateFlow(CameraStatus())
    val status: StateFlow<CameraStatus> = mutableStatus

    // Only touched on the handler thread.
    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var reader: ImageReader? = null
    private var current = CameraStatus()
    private val frameTimestamps = ArrayDeque<Long>()
    private val latenciesMs = ArrayDeque<Double>()
    private var lastPublishNs = 0L

    fun open(source: CameraSource, size: Size, previewSurface: Surface) {
        handler.post {
            closeOnHandler()
            openOnHandler(source, size, previewSurface)
        }
    }

    fun close() {
        handler.post { closeOnHandler() }
    }

    @SuppressLint("MissingPermission")
    private fun openOnHandler(source: CameraSource, size: Size, previewSurface: Surface) {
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
                    startSession(camera, source, size, previewSurface)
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

    private fun startSession(camera: CameraDevice, source: CameraSource, size: Size, previewSurface: Surface) {
        val imageReader = ImageReader.newInstance(size.width, size.height, ImageFormat.YUV_420_888, MAX_IMAGES)
        reader = imageReader
        imageReader.setOnImageAvailableListener(::onImageAvailable, handler)
        val outputs = listOf(previewSurface, imageReader.surface).map { surface ->
            OutputConfiguration(surface).apply { source.physicalId?.let(::setPhysicalCameraId) }
        }
        val configuration = SessionConfiguration(
            SessionConfiguration.SESSION_REGULAR,
            outputs,
            executor,
            object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(configured: CameraCaptureSession) {
                    session = configured
                    startRepeating(camera, configured, source, previewSurface, imageReader.surface)
                }

                override fun onConfigureFailed(configured: CameraCaptureSession) {
                    fail(camera, "session configuration failed")
                }
            },
        )
        try {
            if (source.physicalId != null && !camera.isSessionConfigurationSupported(configuration)) {
                fail(camera, "physical stream ${source.physicalId} not supported")
                return
            }
        } catch (e: UnsupportedOperationException) {
            log(Log.INFO, "camera: session support query unavailable, trying anyway")
        }
        try {
            camera.createCaptureSession(configuration)
        } catch (e: Exception) {
            fail(camera, "createCaptureSession: ${CameraProbe.describe(e)}")
        }
    }

    private fun startRepeating(
        camera: CameraDevice,
        session: CameraCaptureSession,
        source: CameraSource,
        previewSurface: Surface,
        readerSurface: Surface,
    ) {
        val logical = manager.getCameraCharacteristics(source.cameraId)
        val stream = manager.getCameraCharacteristics(source.streamCameraId)
        val builder = source.physicalId
            ?.let { camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD, setOf(it)) }
            ?: camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD)
        builder.addTarget(previewSurface)
        builder.addTarget(readerSurface)

        val fpsRange = logical.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)
            ?.firstOrNull { it == Range(TARGET_FPS, TARGET_FPS) }
        fpsRange?.let { builder.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, it) }
        builder.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
        builder.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON)
        val afModes = logical.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES) ?: intArrayOf()
        if (CameraMetadata.CONTROL_AF_MODE_CONTINUOUS_VIDEO in afModes) {
            builder.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_CONTINUOUS_VIDEO)
        }
        val videoStabilizationModes =
            logical.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES) ?: intArrayOf()
        if (CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF in videoStabilizationModes) {
            builder.set(
                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF,
            )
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
            return
        }
        current = current.copy(state = "streaming", fpsRange = fpsRange?.toString() ?: "default")
        publish(force = true)
        log(Log.INFO, "camera: streaming ${source.label}, fps range ${current.fpsRange}")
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
            val exposureNs = streamResult.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: -1L
            val skewNs = streamResult.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW) ?: -1L
            if (exposureNs >= 0 && skewNs >= 0) {
                Native.onFrameResult(timestampNs, exposureNs, skewNs)
            }
            val activePhysicalId = result.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID)
            if (activePhysicalId != null && activePhysicalId != current.activePhysicalId) {
                Native.onActivePhysicalId(timestampNs, activePhysicalId)
            }
            current = current.copy(
                oisMode = CameraProbe.oisModeName(streamResult.get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE)),
                videoStabilization = CameraProbe.videoStabilizationModeName(
                    result.get(CaptureResult.CONTROL_VIDEO_STABILIZATION_MODE)
                ),
                zoomRatio = result.get(CaptureResult.CONTROL_ZOOM_RATIO),
                activePhysicalId = activePhysicalId,
                exposureMs = if (exposureNs >= 0) exposureNs / 1e6 else Double.NaN,
                rollingShutterSkewMs = if (skewNs >= 0) skewNs / 1e6 else Double.NaN,
            )
        }
    }

    private fun onImageAvailable(imageReader: ImageReader) {
        val image = imageReader.acquireNextImage() ?: return
        val deliveredNs = SystemClock.elapsedRealtimeNanos()
        val timestampNs = image.timestamp
        image.use {
            val (y, u, v) = it.planes
            Native.onFrame(
                y.buffer, u.buffer, v.buffer,
                y.rowStride, u.rowStride, u.pixelStride,
                it.width, it.height,
                timestampNs, deliveredNs,
            )
        }
        val latencyMs = (deliveredNs - timestampNs) / 1e6
        frameTimestamps.addLast(deliveredNs)
        while (frameTimestamps.first() < deliveredNs - 1_000_000_000L) {
            frameTimestamps.removeFirst()
        }
        latenciesMs.addLast(latencyMs)
        if (latenciesMs.size > LATENCY_HISTORY) {
            latenciesMs.removeFirst()
        }
        current = current.copy(frames = current.frames + 1, fps = frameTimestamps.size.toDouble(), latencyMs = latencyMs)
        publish(force = false)
    }

    private fun publish(force: Boolean) {
        val now = SystemClock.elapsedRealtimeNanos()
        if (!force && now - lastPublishNs < STATUS_PERIOD_NS) {
            return
        }
        lastPublishNs = now
        if (latenciesMs.isNotEmpty()) {
            val sorted = latenciesMs.sorted()
            current = current.copy(
                latencyMedianMs = sorted[sorted.size / 2],
                latencyP99Ms = sorted[((sorted.size - 1) * 0.99).toInt()],
            )
        }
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
        latenciesMs.clear()
        if (wasOpen) {
            log(Log.INFO, "camera: closed")
            current = CameraStatus()
            publish(force = true)
        }
    }

    private fun log(priority: Int, text: String) {
        Log.println(priority, Native.TAG, text)
        Native.logText(priority, text)
    }
}
