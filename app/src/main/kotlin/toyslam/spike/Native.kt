package toyslam.spike

import java.nio.ByteBuffer

object Native {
    const val TAG = "toy_slam"

    // imuStatus() layout: per sensor (accel, gyro, temperature) IMU_SENSOR_STRIDE
    // values x, y, z, rate Hz, max gap ms; then the fields below.
    const val IMU_SENSOR_STRIDE = 5
    const val IMU_RATE = 3
    const val IMU_MAX_GAP_MS = 4
    const val IMU_USB_OFFSET_SPREAD_MS = 15
    const val IMU_ACCEPTED_REPORTS = 16
    const val IMU_REJECTED_REPORTS = 17

    // recordingStatus() layout.
    const val REC_ACTIVE = 0
    const val REC_STARTED_NS = 1
    const val REC_FRAMES = 2
    const val REC_IMU_SAMPLES = 3
    const val REC_DROPPED_FRAMES = 4
    const val REC_DROPPED_EVENTS = 5
    const val REC_JPEG_BYTES = 6
    const val REC_LAST_DOWNSCALE_US = 7

    init {
        System.loadLibrary("toy_slam_native")
    }

    @JvmStatic external fun init()

    @JvmStatic external fun version(): String

    @JvmStatic external fun featureReport(reportId: Int, reporting: Boolean, intervalMs: Int): ByteArray

    @JvmStatic external fun describeFeature(bytes: ByteArray, len: Int): String

    /** [buf] must be a direct buffer. */
    @JvmStatic external fun onImuReport(buf: ByteBuffer, len: Int, hostRxNs: Long)

    @JvmStatic external fun imuStatus(): DoubleArray

    /** The planes must be direct buffers that stay valid until the call returns. */
    @JvmStatic external fun onFrame(
        y: ByteBuffer,
        u: ByteBuffer,
        v: ByteBuffer,
        yRowStride: Int,
        uvRowStride: Int,
        uvPixelStride: Int,
        width: Int,
        height: Int,
        timestampNs: Long,
        deliveredNs: Long,
    )

    @JvmStatic external fun onFrameResult(timestampNs: Long, exposureNs: Long, skewNs: Long)

    @JvmStatic external fun onActivePhysicalId(timestampNs: Long, id: String)

    /** [level] is an `android.util.Log` priority. */
    @JvmStatic external fun logText(level: Int, text: String)

    /** Returns null on success, else the error message. */
    @JvmStatic external fun startRecording(path: String, meta: String): String?

    @JvmStatic external fun stopRecording(): String

    @JvmStatic external fun recordingStatus(): LongArray

    /** Returns null on success, else the error message. */
    @JvmStatic external fun writeTestRecording(path: String): String?
}
