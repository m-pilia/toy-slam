package toyslam.slam.camera

import android.content.Context
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import toyslam.slam.Native
import java.io.File

enum class CalibrationOrigin { CALIBRATED, FACTORY, UNCALIBRATED }

data class SourceCalibration(
    val origin: CalibrationOrigin,
    /** toy_slam calibration YAML, null when uncalibrated. */
    val yaml: String?,
    val description: String,
)

/**
 * Per-source calibration: `calib/<source key>.yaml` in the app's external
 * files directory (installed with adb push), else Camera2 factory
 * intrinsics for pinhole-like lenses, else none.
 */
class Calibrations(private val context: Context, private val manager: CameraManager) {
    val directory: File get() = File(context.getExternalFilesDir(null), "calib")

    fun forSource(source: CameraSource, streamWidth: Int, streamHeight: Int): SourceCalibration {
        val file = File(directory, "${source.key}.yaml")
        if (file.isFile) {
            val yaml = file.readText()
            val description = Native.describeCalibration(yaml)
            return if (description.startsWith("error")) {
                SourceCalibration(CalibrationOrigin.UNCALIBRATED, null, "${file.name}: $description")
            } else {
                SourceCalibration(CalibrationOrigin.CALIBRATED, yaml, description)
            }
        }
        val yaml = factoryYaml(source, streamWidth, streamHeight)
            ?: return SourceCalibration(CalibrationOrigin.UNCALIBRATED, null, "no calibration (needs Kalibr)")
        return SourceCalibration(CalibrationOrigin.FACTORY, yaml, Native.describeCalibration(yaml))
    }

    /**
     * Factory intrinsics refer to the pre-correction active array; the
     * stream shows its largest centred region with the stream's aspect ratio.
     * Only offered for narrow lenses: wide ones need a fisheye model.
     */
    private fun factoryYaml(source: CameraSource, streamWidth: Int, streamHeight: Int): String? {
        val c = manager.getCameraCharacteristics(source.streamCameraId)
        val intrinsic = c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION) ?: return null
        val distortion = c.get(CameraCharacteristics.LENS_DISTORTION) ?: return null
        val array = c.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE) ?: return null
        val focal = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull() ?: return null
        val fov = CameraProbe.horizontalFovDeg(c, focal) ?: return null
        if (fov > MAX_FACTORY_FOV_DEG || source.zoomRatio != null) {
            return null
        }
        val arrayWidth = array.width().toFloat()
        val arrayHeight = array.height().toFloat()
        val aspect = streamWidth.toFloat() / streamHeight
        val (cropWidth, cropHeight) = if (arrayWidth / arrayHeight > aspect) {
            arrayHeight * aspect to arrayHeight
        } else {
            arrayWidth to arrayWidth / aspect
        }
        val crop = floatArrayOf((arrayWidth - cropWidth) / 2, (arrayHeight - cropHeight) / 2, cropWidth, cropHeight)
        val yaml = Native.factoryCalibration(source.key, intrinsic, distortion, crop)
        return yaml.takeUnless { it.startsWith("error") }
    }

    private companion object {
        const val MAX_FACTORY_FOV_DEG = 90
    }
}
