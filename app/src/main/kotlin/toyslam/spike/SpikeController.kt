package toyslam.spike

import android.content.Context
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import toyslam.spike.camera.CameraProbe
import toyslam.spike.camera.CameraProbeResult
import toyslam.spike.camera.CameraSource
import toyslam.spike.camera.CameraStreamer
import toyslam.spike.recording.Recording
import toyslam.spike.ui.PreviewSurface
import toyslam.spike.usb.PicoImu
import java.io.IOException

/** Owns the camera, IMU and recording components and the actions of the UI. */
class SpikeController(private val context: Context) {
    private val cameraManager = context.getSystemService(CameraManager::class.java)
    private val cameraThread = HandlerThread("camera").apply { start() }
    private val cameraHandler = Handler(cameraThread.looper)
    private val recording = Recording(context)

    val streamer = CameraStreamer(cameraManager, cameraHandler)
    val imu = PicoImu(context)

    private val mutableProbe = MutableStateFlow<CameraProbeResult?>(null)
    val probe: StateFlow<CameraProbeResult?> = mutableProbe
    private val mutableProbeState = MutableStateFlow("waiting for camera permission")
    val probeState: StateFlow<String> = mutableProbeState
    private val mutableRecordingFile = MutableStateFlow<String?>(null)
    val recordingFile: StateFlow<String?> = mutableRecordingFile
    private val mutableMessage = MutableStateFlow("")
    val message: StateFlow<String> = mutableMessage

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

    fun saveProbeReport() {
        val report = probe.value?.report ?: return
        val location = recording.writePublicFile("${Recording.timestamp()}_cameras.json", "application/json") {
            try {
                it.writeText(report.toString(2))
                null
            } catch (e: IOException) {
                e.toString()
            }
        }
        mutableMessage.value = "camera report: $location"
    }

    fun openCamera(source: CameraSource, preview: PreviewSurface) {
        val size = CameraProbe.chooseStreamSize(cameraManager.getCameraCharacteristics(source.streamCameraId))
        if (size == null) {
            mutableMessage.value = "no usable YUV size for ${source.label}"
            return
        }
        preview.request(size) { surface -> streamer.open(source, size, surface) }
    }

    fun closeCamera() {
        streamer.close()
    }

    fun toggleRecording() {
        if (recording.isActive) {
            stopRecording()
            return
        }
        val error = recording.start(buildMeta())
        mutableRecordingFile.value = recording.fileName.takeIf { error == null }
        mutableMessage.value = error?.let { "recording failed: $it" } ?: "recording"
    }

    fun stopRecording() {
        if (recording.isActive) {
            mutableMessage.value = recording.stop()
        }
    }

    fun writeTestRecording() {
        val name = "${Recording.timestamp()}_test.rrd"
        Thread({
            val location = recording.writePublicFile(name, "application/octet-stream") {
                Native.writeTestRecording(it.path)
            }
            mutableMessage.value = "test recording: $location"
        }, "test_recording").start()
    }

    fun release() {
        stopRecording()
        streamer.close()
        cameraThread.quitSafely()
    }

    private fun buildMeta(): String = buildString {
        appendLine("# toy_slam spike recording")
        appendLine()
        appendLine("## Device")
        appendLine("- ${Build.MANUFACTURER} ${Build.MODEL} (${Build.DEVICE}), Android ${Build.VERSION.RELEASE} " +
            "(API ${Build.VERSION.SDK_INT}), build ${Build.DISPLAY}")
        appendLine("- app ${BuildConfig.VERSION_NAME}, ${Native.version()}")
        appendLine()
        appendLine("## Camera")
        val status = streamer.status.value
        val source = status.source
        if (source == null) {
            appendLine("- not streaming")
        } else {
            val c = cameraManager.getCameraCharacteristics(source.streamCameraId)
            appendLine("- source: ${source.label}")
            appendLine("- size ${status.size}, fps range ${status.fpsRange}, timestamp source ${status.timestampSource}")
            appendLine("- OIS ${status.oisMode}, video stabilization ${status.videoStabilization}, " +
                "zoom ratio ${status.zoomRatio}")
            appendLine("- sensor orientation ${c.get(CameraCharacteristics.SENSOR_ORIENTATION)}, " +
                "focal lengths ${c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.toList()} mm, " +
                "physical size ${c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)} mm")
            c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)?.let {
                appendLine("- intrinsic calibration ${it.toList()}")
            }
            c.get(CameraCharacteristics.LENS_DISTORTION)?.let { appendLine("- distortion ${it.toList()}") }
        }
        appendLine()
        appendLine("## pico-imu")
        val imuState = imu.state.value
        appendLine("- ${imuState.connection}")
        imuState.readback.forEach { appendLine("- $it") }
    }
}
