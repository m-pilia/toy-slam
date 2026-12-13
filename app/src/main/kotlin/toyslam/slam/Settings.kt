package toyslam.slam

import android.content.Context
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow

/** Camera axes: x right, y down, z forward in the sensor image. */
val AXES = listOf("+x", "-x", "+y", "-y", "+z", "-z")

val FRAME_RATES = listOf(15, 20, 24, 30)

data class Settings(
    val fps: Int = 30,
    val autoExposure: Boolean = false,
    val exposureMs: Float = 5f,
    /** 0: from a short auto-exposure run at start. */
    val iso: Int = 0,
    /** Camera axis the IMU +X axis points along. */
    val imuX: String = "-y",
    val imuY: String = "+x",
    /** Camera position in the IMU frame. */
    val cameraInImuCm: List<Float> = listOf(0f, 0f, 0f),
    val freq: Int = 10,
    val maxCnt: Int = 150,
    val loopClosure: Boolean = true,
    val estimateTd: Boolean = true,
    val rollingShutter: Boolean = true,
    val recordSession: Boolean = false,
    val recordRrd: Boolean = false,
    val sourceKey: String? = null,
) {
    /** Null when the IMU axes are valid, else the problem. */
    fun mountError(): String? {
        if (imuX !in AXES || imuY !in AXES) return "unknown axis"
        return if (imuX[1] == imuY[1]) "IMU X and Y must be along different camera axes" else null
    }
}

class SettingsStore(context: Context) {
    private val prefs = context.getSharedPreferences("settings", Context.MODE_PRIVATE)
    private val mutable = MutableStateFlow(load())
    val settings: StateFlow<Settings> = mutable

    fun update(change: (Settings) -> Settings) {
        val updated = change(mutable.value)
        mutable.value = updated
        save(updated)
    }

    private fun load(): Settings {
        val defaults = Settings()
        return Settings(
            fps = prefs.getInt("fps", defaults.fps),
            autoExposure = prefs.getBoolean("auto_exposure", defaults.autoExposure),
            exposureMs = prefs.getFloat("exposure_ms", defaults.exposureMs),
            iso = prefs.getInt("iso", defaults.iso),
            imuX = prefs.getString("imu_x", defaults.imuX) ?: defaults.imuX,
            imuY = prefs.getString("imu_y", defaults.imuY) ?: defaults.imuY,
            cameraInImuCm = listOf(
                prefs.getFloat("camera_in_imu_x_cm", 0f),
                prefs.getFloat("camera_in_imu_y_cm", 0f),
                prefs.getFloat("camera_in_imu_z_cm", 0f),
            ),
            freq = prefs.getInt("freq", defaults.freq),
            maxCnt = prefs.getInt("max_cnt", defaults.maxCnt),
            loopClosure = prefs.getBoolean("loop_closure", defaults.loopClosure),
            estimateTd = prefs.getBoolean("estimate_td", defaults.estimateTd),
            rollingShutter = prefs.getBoolean("rolling_shutter", defaults.rollingShutter),
            recordSession = prefs.getBoolean("record_session", defaults.recordSession),
            recordRrd = prefs.getBoolean("record_rrd", defaults.recordRrd),
            sourceKey = prefs.getString("source_key", null),
        )
    }

    private fun save(settings: Settings) {
        prefs.edit()
            .putInt("fps", settings.fps)
            .putBoolean("auto_exposure", settings.autoExposure)
            .putFloat("exposure_ms", settings.exposureMs)
            .putInt("iso", settings.iso)
            .putString("imu_x", settings.imuX)
            .putString("imu_y", settings.imuY)
            .putFloat("camera_in_imu_x_cm", settings.cameraInImuCm[0])
            .putFloat("camera_in_imu_y_cm", settings.cameraInImuCm[1])
            .putFloat("camera_in_imu_z_cm", settings.cameraInImuCm[2])
            .putInt("freq", settings.freq)
            .putInt("max_cnt", settings.maxCnt)
            .putBoolean("loop_closure", settings.loopClosure)
            .putBoolean("estimate_td", settings.estimateTd)
            .putBoolean("rolling_shutter", settings.rollingShutter)
            .putBoolean("record_session", settings.recordSession)
            .putBoolean("record_rrd", settings.recordRrd)
            .putString("source_key", settings.sourceKey)
            .apply()
    }
}
