package toyslam.slam.ui

import android.os.SystemClock
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import kotlinx.coroutines.delay
import toyslam.slam.Native
import toyslam.slam.SlamController

private const val POLL_PERIOD_MS = 250L

/** Counters turned into rates between two polls. */
private class Rates {
    private var lastNs = 0L
    private var last = DoubleArray(0)

    fun update(status: DoubleArray, indices: List<Int>): List<Double> {
        val now = SystemClock.elapsedRealtimeNanos()
        val dt = (now - lastNs) / 1e9
        val rates = indices.map { i ->
            if (last.size > i && dt > 0) (status[i] - last[i]) / dt else Double.NaN
        }
        lastNs = now
        last = status
        return rates
    }
}

@Composable
fun StatusStrip(controller: SlamController) {
    val thermal by controller.thermal.collectAsStateWithLifecycle()
    val imu by controller.imu.state.collectAsStateWithLifecycle()
    var text by remember { mutableStateOf("") }
    var warning by remember { mutableStateOf(false) }
    val rates = remember { Rates() }
    LaunchedEffect(Unit) {
        while (true) {
            val s = Native.status()
            val (inputFps, vinsFps) = rates.update(
                s,
                listOf(Native.STATUS_FRAMES, Native.STATUS_FRAMES_ESTIMATED),
            )
            val imuLost = s[Native.STATUS_IMU_LOST] == 1.0
            val state = when {
                imu.connection != "connected" -> "IMU ${imu.connection}"
                imuLost -> "IMU lost"
                s[Native.STATUS_WAITING_FOR_SYNC] == 1.0 -> "waiting for IMU sync"
                s[Native.STATUS_RUN] == 2.0 -> "calibration recording"
                s[Native.STATUS_RUN] == 0.0 -> "idle"
                else -> when (s[Native.STATUS_VINS_STATE]) {
                    0.0 -> "initializing — move the phone"
                    1.0 -> "tracking"
                    2.0 -> "reset"
                    else -> "starting"
                }
            }
            warning = imuLost || state.startsWith("IMU") || state == "reset"
            text = buildString {
                append(state)
                append(" | in ${fmt(inputFps, 0)} fps, VINS ${fmt(vinsFps, 0)} Hz")
                append(" | track ${fmt(s[Native.STATUS_TRACKER_MS], 0)} ms, solve ${fmt(s[Native.STATUS_SOLVER_MS], 0)} ms")
                append(" | KF ${n(s[Native.STATUS_KEYFRAMES])}, loops ${n(s[Native.STATUS_LOOPS])}")
                append(" | td ${fmt(s[Native.STATUS_TD_MS], 1)} ms, |ba| ${fmt(s[Native.STATUS_BA], 2)}, |bg| ${fmt(s[Native.STATUS_BG], 3)}")
                append(" | latency ${fmt(s[Native.STATUS_POSE_LATENCY_MS], 0)} ms")
                append(" | thermal $thermal")
                if (s[Native.STATUS_RUN] != 0.0) {
                    append(" | ${fmt(s[Native.STATUS_ELAPSED_S], 0)} s")
                    if (!s[Native.STATUS_SESSION_FRAMES].isNaN()) {
                        append(", ● session ${n(s[Native.STATUS_SESSION_FRAMES])} fr (−${n(s[Native.STATUS_SESSION_DROPPED])})")
                    }
                    if (!s[Native.STATUS_RRD_DROPPED].isNaN()) {
                        append(", ● rrd (−${n(s[Native.STATUS_RRD_DROPPED])})")
                    }
                }
                append(" | drops: VINS ${n(s[Native.STATUS_FRAMES_DROPPED_VINS])}, input ${n(s[Native.STATUS_DROPPED_INPUT])}")
                val message = Native.statusMessage()
                if (message.isNotEmpty()) append(" | $message")
            }
            delay(POLL_PERIOD_MS)
        }
    }
    Text(
        text,
        fontFamily = FontFamily.Monospace,
        fontSize = 11.sp,
        lineHeight = 13.sp,
        color = if (warning) MaterialTheme.colorScheme.error else MaterialTheme.colorScheme.onSurface,
        modifier = Modifier.fillMaxWidth().padding(horizontal = 8.dp, vertical = 2.dp),
    )
}

fun fmt(value: Double, digits: Int): String =
    if (value.isNaN()) "—" else "%.${digits}f".format(value)

private fun n(value: Double): String = if (value.isNaN()) "—" else value.toLong().toString()
