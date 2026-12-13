package toyslam.spike.camera

import android.annotation.SuppressLint
import android.graphics.ImageFormat
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.ImageReader
import android.os.Handler
import android.util.Log
import android.util.Size
import org.json.JSONArray
import org.json.JSONObject
import toyslam.spike.Native
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.TimeUnit
import kotlin.math.atan
import kotlin.math.roundToInt

private const val HIDDEN_ID_PROBE_COUNT = 32
private const val OPEN_TIMEOUT_S = 5L

data class CameraProbeResult(val sources: List<CameraSource>, val report: JSONObject)

/**
 * Finds every camera a third-party app can reach: listed IDs, physical cameras
 * of logical ones, and unlisted numeric IDs that some HALs still serve.
 */
class CameraProbe(private val manager: CameraManager, private val handler: Handler) {
    private class Candidate(
        val id: String,
        val listed: Boolean,
        val physicalOf: MutableList<String> = mutableListOf(),
    ) {
        var characteristics: CameraCharacteristics? = null
        var error: String? = null
        var openResult: String? = null
        val physicalStreamSupport = linkedMapOf<String, String>()
    }

    /** Blocks for several seconds: opens every candidate camera once. */
    fun run(): CameraProbeResult {
        val candidates = linkedMapOf<String, Candidate>()
        for (id in manager.cameraIdList) {
            candidates[id] = Candidate(id, listed = true)
        }
        for (logical in candidates.values.toList()) {
            for (physicalId in characteristicsOrNull(logical.id)?.physicalCameraIds.orEmpty()) {
                candidates.getOrPut(physicalId) { Candidate(physicalId, listed = false) }
                    .physicalOf.add(logical.id)
            }
        }
        for (index in 0 until HIDDEN_ID_PROBE_COUNT) {
            candidates.putIfAbsent(index.toString(), Candidate(index.toString(), listed = false))
        }

        for (candidate in candidates.values) {
            try {
                candidate.characteristics = manager.getCameraCharacteristics(candidate.id)
            } catch (e: Exception) {
                candidate.error = describe(e)
                continue
            }
            candidate.openResult = tryOpen(candidate)
            Log.i(Native.TAG, "camera ${candidate.id}: open ${candidate.openResult}")
        }

        val sources = mutableListOf<CameraSource>()
        for (candidate in candidates.values) {
            val characteristics = candidate.characteristics ?: continue
            if (candidate.openResult == "ok") {
                sources += CameraSource(candidate.id, label = label(candidate.id, characteristics, null))
            }
            for ((physicalId, support) in candidate.physicalStreamSupport) {
                // A failed query still leaves the source worth trying.
                if (support == "supported" || support.startsWith("query failed")) {
                    val physical = candidates[physicalId]?.characteristics ?: continue
                    sources += CameraSource(
                        candidate.id,
                        physicalId = physicalId,
                        label = label(physicalId, physical, "physical of ${candidate.id}"),
                    )
                }
            }
            val minZoom = characteristics.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE)?.lower
            if (candidate.openResult == "ok" && minZoom != null && minZoom < 1f) {
                sources += CameraSource(
                    candidate.id,
                    zoomRatio = minZoom,
                    label = label(candidate.id, characteristics, "zoom %.2f×".format(minZoom)),
                )
            }
        }

        val cameras = JSONArray()
        for (candidate in candidates.values) {
            if (candidate.characteristics == null && !candidate.listed && candidate.physicalOf.isEmpty()) {
                continue
            }
            cameras.put(describeCandidate(candidate))
        }
        val unlistedFailures = JSONObject()
        for (candidate in candidates.values) {
            if (candidate.characteristics == null && !candidate.listed && candidate.physicalOf.isEmpty()) {
                unlistedFailures.put(candidate.id, candidate.error)
            }
        }
        val report = JSONObject()
            .put("listed_ids", JSONArray(manager.cameraIdList.toList()))
            .put("cameras", cameras)
            .put("sources", JSONArray(sources.map { it.label }))
            .put("unlisted_id_failures", unlistedFailures)
        return CameraProbeResult(sources, report)
    }

    private fun characteristicsOrNull(id: String): CameraCharacteristics? =
        try {
            manager.getCameraCharacteristics(id)
        } catch (e: Exception) {
            null
        }

    @SuppressLint("MissingPermission")
    private fun tryOpen(candidate: Candidate): String {
        val closed = CountDownLatch(1)
        var result = "timeout"
        val callback = object : CameraDevice.StateCallback() {
            override fun onOpened(camera: CameraDevice) {
                result = "ok"
                try {
                    checkPhysicalStreams(camera, candidate)
                } finally {
                    camera.close()
                }
            }

            override fun onDisconnected(camera: CameraDevice) {
                result = "disconnected"
                camera.close()
            }

            override fun onError(camera: CameraDevice, error: Int) {
                result = "error ${cameraErrorName(error)}"
                camera.close()
            }

            override fun onClosed(camera: CameraDevice) {
                closed.countDown()
            }
        }
        try {
            manager.openCamera(candidate.id, callback, handler)
        } catch (e: Exception) {
            return describe(e)
        }
        // Waiting for onClosed, so the next camera does not fail with "in use".
        closed.await(OPEN_TIMEOUT_S, TimeUnit.SECONDS)
        return result
    }

    private fun checkPhysicalStreams(camera: CameraDevice, candidate: Candidate) {
        val physicalIds = candidate.characteristics?.physicalCameraIds.orEmpty()
        for (physicalId in physicalIds) {
            val size = characteristicsOrNull(physicalId)?.let(::chooseStreamSize)
            if (size == null) {
                candidate.physicalStreamSupport[physicalId] = "no YUV size"
                continue
            }
            val reader = ImageReader.newInstance(size.width, size.height, ImageFormat.YUV_420_888, 2)
            try {
                val output = OutputConfiguration(reader.surface).apply { setPhysicalCameraId(physicalId) }
                val configuration = SessionConfiguration(
                    SessionConfiguration.SESSION_REGULAR,
                    listOf(output),
                    Executor { it.run() },
                    NoOpSessionCallback,
                )
                candidate.physicalStreamSupport[physicalId] =
                    if (camera.isSessionConfigurationSupported(configuration)) "supported" else "not supported"
            } catch (e: Exception) {
                candidate.physicalStreamSupport[physicalId] = "query failed: ${describe(e)}"
            } finally {
                reader.close()
            }
        }
    }

    private fun describeCandidate(candidate: Candidate): JSONObject {
        val json = JSONObject()
            .put("id", candidate.id)
            .put("listed", candidate.listed)
            .put("physical_of", JSONArray(candidate.physicalOf))
        candidate.error?.let { json.put("characteristics_error", it) }
        candidate.openResult?.let { json.put("open", it) }
        if (candidate.physicalStreamSupport.isNotEmpty()) {
            json.put("physical_stream_support", JSONObject(candidate.physicalStreamSupport as Map<*, *>))
        }
        val c = candidate.characteristics ?: return json
        val focalLengths = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS) ?: floatArrayOf()
        val map = c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
        json.put("facing", facingName(c.get(CameraCharacteristics.LENS_FACING)))
            .put("focal_lengths_mm", JSONArray(focalLengths.toList()))
            .put("horizontal_fov_deg", JSONArray(focalLengths.map { horizontalFovDeg(c, it) }))
            .put("physical_size_mm", c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)?.toString())
            .put("pixel_array", c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE)?.toString())
            .put("active_array", c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)?.toShortString())
            .put("logical_multi_camera", isLogicalMultiCamera(c))
            .put("physical_ids", JSONArray(c.physicalCameraIds.toList()))
            .put("zoom_ratio_range", c.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE)?.toString())
            .put("ois_modes", JSONArray(
                c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION)
                    ?.map(::oisModeName).orEmpty()
            ))
            .put("video_stabilization_modes", JSONArray(
                c.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES)
                    ?.map(::videoStabilizationModeName).orEmpty()
            ))
            .put("timestamp_source", timestampSourceName(c.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE)))
            .put("minimum_focus_distance_diopters", c.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE))
            .put("intrinsic_calibration", c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)?.let {
                JSONArray(it.toList())
            })
            .put("distortion", c.get(CameraCharacteristics.LENS_DISTORTION)?.let { JSONArray(it.toList()) })
            .put("sensor_orientation", c.get(CameraCharacteristics.SENSOR_ORIENTATION))
            .put("hardware_level", hardwareLevelName(c.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL)))
            .put("capabilities", JSONArray(
                c.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES)?.map(::capabilityName).orEmpty()
            ))
            .put("yuv_sizes", JSONArray(map?.getOutputSizes(ImageFormat.YUV_420_888)?.map { it.toString() }.orEmpty()))
            .put("fps_ranges", JSONArray(
                c.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)?.map { it.toString() }.orEmpty()
            ))
        return json
    }

    private object NoOpSessionCallback : android.hardware.camera2.CameraCaptureSession.StateCallback() {
        override fun onConfigured(session: android.hardware.camera2.CameraCaptureSession) = Unit
        override fun onConfigureFailed(session: android.hardware.camera2.CameraCaptureSession) = Unit
    }

    companion object {
        /**
         * 1280×960 if offered, else the largest 4:3 size at most 1600 wide,
         * else the smallest size at least 640 wide. Dimensions must be
         * multiples of 4 for the native downscale.
         */
        fun chooseStreamSize(characteristics: CameraCharacteristics): Size? {
            val sizes = characteristics.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
                ?.getOutputSizes(ImageFormat.YUV_420_888)
                ?.filter { it.width % 4 == 0 && it.height % 4 == 0 }
                .orEmpty()
            return sizes.firstOrNull { it.width == 1280 && it.height == 960 }
                ?: sizes.filter { it.width * 3 == it.height * 4 && it.width <= 1600 }.maxByOrNull { it.width }
                ?: sizes.filter { it.width >= 640 }.minByOrNull { it.width * it.height }
        }

        fun isLogicalMultiCamera(c: CameraCharacteristics): Boolean =
            c.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES)
                ?.contains(CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_LOGICAL_MULTI_CAMERA) == true

        /** Over the active array, along the sensor's long (landscape) side. */
        fun horizontalFovDeg(c: CameraCharacteristics, focalLengthMm: Float): Int? {
            val physicalSize = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE) ?: return null
            val pixelArray = c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE) ?: return null
            val activeArray = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE) ?: return null
            val activeWidthMm = physicalSize.width * activeArray.width() / pixelArray.width
            return Math.toDegrees(2.0 * atan(activeWidthMm / (2.0 * focalLengthMm))).roundToInt()
        }

        fun label(id: String, c: CameraCharacteristics, qualifier: String?): String {
            val focal = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull()
            val fov = focal?.let { horizontalFovDeg(c, it) }
            val fixedFocus = c.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) == 0f
            return buildString {
                append(id)
                qualifier?.let { append(" ($it)") }
                append(' ').append(facingName(c.get(CameraCharacteristics.LENS_FACING)))
                focal?.let { append(" f=%.1f mm".format(it)) }
                fov?.let { append(" HFOV≈$it°") }
                if (isLogicalMultiCamera(c)) append(" logical")
                if (fixedFocus) append(" fixed-focus")
            }
        }

        fun describe(e: Exception): String = "${e.javaClass.simpleName}: ${e.message}"

        fun facingName(facing: Int?): String = when (facing) {
            CameraMetadata.LENS_FACING_BACK -> "back"
            CameraMetadata.LENS_FACING_FRONT -> "front"
            CameraMetadata.LENS_FACING_EXTERNAL -> "external"
            else -> "facing?"
        }

        fun timestampSourceName(source: Int?): String = when (source) {
            CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME -> "REALTIME"
            CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN -> "UNKNOWN"
            else -> "?"
        }

        fun oisModeName(mode: Int?): String = when (mode) {
            CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF -> "OFF"
            CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_ON -> "ON"
            else -> "?"
        }

        fun videoStabilizationModeName(mode: Int?): String = when (mode) {
            CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF -> "OFF"
            CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_ON -> "ON"
            CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_PREVIEW_STABILIZATION -> "PREVIEW_STABILIZATION"
            else -> "?"
        }

        fun hardwareLevelName(level: Int?): String = when (level) {
            CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_LEGACY -> "LEGACY"
            CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED -> "LIMITED"
            CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_FULL -> "FULL"
            CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_3 -> "LEVEL_3"
            CameraMetadata.INFO_SUPPORTED_HARDWARE_LEVEL_EXTERNAL -> "EXTERNAL"
            else -> "?"
        }

        fun cameraErrorName(error: Int): String = when (error) {
            CameraDevice.StateCallback.ERROR_CAMERA_IN_USE -> "CAMERA_IN_USE"
            CameraDevice.StateCallback.ERROR_MAX_CAMERAS_IN_USE -> "MAX_CAMERAS_IN_USE"
            CameraDevice.StateCallback.ERROR_CAMERA_DISABLED -> "CAMERA_DISABLED"
            CameraDevice.StateCallback.ERROR_CAMERA_DEVICE -> "CAMERA_DEVICE"
            CameraDevice.StateCallback.ERROR_CAMERA_SERVICE -> "CAMERA_SERVICE"
            else -> error.toString()
        }

        private fun capabilityName(capability: Int): String = when (capability) {
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_BACKWARD_COMPATIBLE -> "BACKWARD_COMPATIBLE"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR -> "MANUAL_SENSOR"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_POST_PROCESSING -> "MANUAL_POST_PROCESSING"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_RAW -> "RAW"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_READ_SENSOR_SETTINGS -> "READ_SENSOR_SETTINGS"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_BURST_CAPTURE -> "BURST_CAPTURE"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_DEPTH_OUTPUT -> "DEPTH_OUTPUT"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_LOGICAL_MULTI_CAMERA -> "LOGICAL_MULTI_CAMERA"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MONOCHROME -> "MONOCHROME"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_ULTRA_HIGH_RESOLUTION_SENSOR -> "ULTRA_HIGH_RESOLUTION_SENSOR"
            CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_SYSTEM_CAMERA -> "SYSTEM_CAMERA"
            else -> capability.toString()
        }
    }
}
