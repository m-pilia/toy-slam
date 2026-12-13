package toyslam.spike.camera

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
}
