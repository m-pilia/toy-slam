package toyslam.slam.camera

/**
 * A way to stream one camera: a camera ID opened directly, one physical camera
 * of a logical camera ([physicalId]), or a logical camera at a fixed
 * [zoomRatio].
 */
data class CameraSource(
    val cameraId: String,
    val physicalId: String? = null,
    val zoomRatio: Float? = null,
    val label: String,
) {
    /** The camera whose characteristics describe the delivered images. */
    val streamCameraId: String get() = physicalId ?: cameraId

    /** Stable name of the source, which also names its calibration file. */
    val key: String
        get() = buildString {
            append("id").append(cameraId)
            physicalId?.let { append("-phys").append(it) }
            zoomRatio?.let { append("-zoom").append("%.2f".format(java.util.Locale.ROOT, it)) }
        }
}
