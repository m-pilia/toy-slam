package toyslam.slam.gl

import android.opengl.Matrix
import kotlin.math.cos
import kotlin.math.sin

/**
 * Orbit view around a target in the z-up world. Mutated on the UI thread by
 * gestures and read on the GL thread, hence synchronized.
 */
class OrbitCamera {
    private var targetX = 0f
    private var targetY = 0f
    private var targetZ = 0f
    private var distance = DEFAULT_DISTANCE
    private var yawDeg = -90f
    private var pitchDeg = 35f

    @Volatile var follow = true

    @Synchronized
    fun orbit(dxPixels: Float, dyPixels: Float) {
        yawDeg -= dxPixels * DEG_PER_PIXEL
        pitchDeg = (pitchDeg + dyPixels * DEG_PER_PIXEL).coerceIn(-89f, 89f)
    }

    @Synchronized
    fun zoom(factor: Float) {
        distance = (distance / factor).coerceIn(0.3f, 300f)
    }

    /** Moves the target in the view plane; stops following. */
    @Synchronized
    fun pan(dxPixels: Float, dyPixels: Float, viewHeightPixels: Int) {
        follow = false
        val metersPerPixel = 2f * distance * TAN_HALF_FOV / viewHeightPixels
        val yaw = Math.toRadians(yawDeg.toDouble())
        val pitch = Math.toRadians(pitchDeg.toDouble())
        // Right and up vectors of the view.
        val rightX = -sin(yaw).toFloat()
        val rightY = cos(yaw).toFloat()
        val upX = (-sin(pitch) * cos(yaw)).toFloat()
        val upY = (-sin(pitch) * sin(yaw)).toFloat()
        val upZ = cos(pitch).toFloat()
        targetX -= (dxPixels * rightX - dyPixels * upX) * metersPerPixel
        targetY -= (dxPixels * rightY - dyPixels * upY) * metersPerPixel
        targetZ += dyPixels * upZ * metersPerPixel
    }

    @Synchronized
    fun setTarget(x: Float, y: Float, z: Float) {
        targetX = x
        targetY = y
        targetZ = z
    }

    @Synchronized
    fun topDown() {
        pitchDeg = 89f
    }

    @Synchronized
    fun reset() {
        targetX = 0f
        targetY = 0f
        targetZ = 0f
        distance = DEFAULT_DISTANCE
        yawDeg = -90f
        pitchDeg = 35f
        follow = true
    }

    @Synchronized
    fun viewMatrix(out: FloatArray) {
        val yaw = Math.toRadians(yawDeg.toDouble())
        val pitch = Math.toRadians(pitchDeg.toDouble())
        val eyeX = targetX + (distance * cos(pitch) * cos(yaw)).toFloat()
        val eyeY = targetY + (distance * cos(pitch) * sin(yaw)).toFloat()
        val eyeZ = targetZ + (distance * sin(pitch)).toFloat()
        Matrix.setLookAtM(out, 0, eyeX, eyeY, eyeZ, targetX, targetY, targetZ, 0f, 0f, 1f)
    }

    fun projectionMatrix(out: FloatArray, aspect: Float) {
        Matrix.perspectiveM(out, 0, FOV_Y_DEG, aspect, 0.05f, 1000f)
    }

    companion object {
        private const val DEFAULT_DISTANCE = 6f
        private const val DEG_PER_PIXEL = 0.3f
        const val FOV_Y_DEG = 50f
        private val TAN_HALF_FOV = kotlin.math.tan(Math.toRadians(FOV_Y_DEG / 2.0)).toFloat()
    }
}
