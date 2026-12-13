package toyslam.slam

import java.nio.ByteBuffer
import java.nio.FloatBuffer

object Native {
    const val TAG = "toy_slam"

    // imuValues() layout: per sensor (accel, gyro, temperature) IMU_SENSOR_STRIDE
    // values x, y, z, rate Hz, max gap ms; then the fields below.
    const val IMU_SENSOR_STRIDE = 5
    const val IMU_RATE = 3
    const val IMU_MAX_GAP_MS = 4
    const val IMU_USB_OFFSET_SPREAD_MS = 15
    const val IMU_ACCEPTED_REPORTS = 16
    const val IMU_REJECTED_REPORTS = 17
    const val IMU_SYNC_OFFSET_MS = 18
    const val IMU_SYNC_DRIFT_PPM = 19
    const val IMU_SYNC_RESIDUAL_MS = 20
    const val IMU_DELIVERY_LATENCY_MS = 21
    const val IMU_SKEW_MS = 22
    const val IMU_EXPOSURE_MS = 23

    // status() layout, shared with native app.rs.
    const val STATUS_RUN = 0 // 0 none, 1 SLAM, 2 calibration recording
    const val STATUS_VINS_STATE = 1 // 0 initializing, 1 tracking, 2 failure
    const val STATUS_WAITING_FOR_SYNC = 2
    const val STATUS_IMU_LOST = 3
    const val STATUS_ELAPSED_S = 4
    const val STATUS_FRAMES = 5
    const val STATUS_FRAMES_TO_VINS = 6
    const val STATUS_FRAMES_TRACKED = 7
    const val STATUS_FRAMES_ESTIMATED = 8
    const val STATUS_TRACKER_MS = 9
    const val STATUS_ESTIMATOR_MS = 10
    const val STATUS_SOLVER_MS = 11
    const val STATUS_MARGINALIZATION_MS = 12
    const val STATUS_KEYFRAME_MS = 13
    const val STATUS_KEYFRAMES = 14
    const val STATUS_LOOPS = 15
    const val STATUS_MAP_POINTS = 16
    const val STATUS_FAILURES = 17
    const val STATUS_TD_MS = 18
    const val STATUS_BA = 19
    const val STATUS_BG = 20
    const val STATUS_POSE_LATENCY_MS = 21
    const val STATUS_SESSION_FRAMES = 22
    const val STATUS_SESSION_DROPPED = 23
    const val STATUS_RRD_DROPPED = 24
    const val STATUS_FRAMES_DROPPED_VINS = 25
    const val STATUS_DROPPED_INPUT = 26

    // fill3d() layers.
    const val LAYER_ODOMETRY = 0
    const val LAYER_CORRECTED = 1
    const val LAYER_MAP_POINTS = 2
    const val LAYER_WINDOW_POINTS = 3
    const val LAYER_LOOPS = 4
    const val LAYER_COUNT = 5

    const val PROCESSED_WIDTH = 320
    const val PROCESSED_HEIGHT = 240

    init {
        System.loadLibrary("toy_slam_native")
    }

    @JvmStatic external fun init()

    @JvmStatic external fun version(): String

    @JvmStatic external fun featureReport(reportId: Int, reporting: Boolean, intervalMs: Int): ByteArray

    @JvmStatic external fun describeFeature(bytes: ByteArray, len: Int): String

    /** [buf] must be a direct buffer. */
    @JvmStatic external fun onImuReport(buf: ByteBuffer, len: Int, hostRxNs: Long)

    /** Y plane of a 640×480 or 1280×960 frame; valid until the call returns. */
    @JvmStatic external fun onFrame(y: ByteBuffer, rowStride: Int, width: Int, height: Int, sensorTsNs: Long, deliveredNs: Long)

    @JvmStatic external fun onFrameResult(sensorTsNs: Long, exposureNs: Long, skewNs: Long, iso: Int, focusDiopters: Float)

    @JvmStatic external fun onThermal(headroom: Float)

    /** Calibration YAML, or "error: …". [crop] is left, top, width, height. */
    @JvmStatic external fun factoryCalibration(
        sourceKey: String,
        intrinsic: FloatArray,
        distortion: FloatArray,
        crop: FloatArray,
    ): String

    /** Short description, or "error: …". */
    @JvmStatic external fun describeCalibration(yaml: String): String

    /** JSON request (see SlamController); returns null on success, else the error. */
    @JvmStatic external fun startRun(request: String): String?

    @JvmStatic external fun stopRun(): String

    @JvmStatic external fun resetSlam()

    @JvmStatic external fun status(): DoubleArray

    @JvmStatic external fun statusMessage(): String

    @JvmStatic external fun imuValues(): DoubleArray

    /** Rows of 7 floats: seconds ago, accel xyz, gyro xyz. Returns the row count. */
    @JvmStatic external fun imuPlot(out: FloatArray): Int

    /**
     * Last processed 320×240 frame into [pixels] (direct), features as
     * (x, y, track count) triples. Returns the feature count, -1 without frame.
     */
    @JvmStatic external fun processedFrame(pixels: ByteBuffer, features: FloatArray): Int

    /**
     * Refreshes the 3D layers whose [versions] are stale (direct buffers, xyz
     * per vertex) and their vertex [counts]. [camera]: camera-to-world matrix
     * (column-major) and frustum half-angle tangents. Returns whether a pose
     * exists.
     */
    @JvmStatic external fun fill3d(
        versions: LongArray,
        counts: IntArray,
        odometry: FloatBuffer,
        corrected: FloatBuffer,
        mapPoints: FloatBuffer,
        windowPoints: FloatBuffer,
        loops: FloatBuffer,
        camera: FloatArray,
    ): Boolean
}
