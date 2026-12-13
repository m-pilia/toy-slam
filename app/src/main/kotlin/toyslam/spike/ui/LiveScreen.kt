package toyslam.spike.ui

import android.os.SystemClock
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import kotlinx.coroutines.delay
import toyslam.spike.Native
import toyslam.spike.SpikeController
import toyslam.spike.camera.CameraSource
import toyslam.spike.camera.CameraStatus
import toyslam.spike.usb.ImuState

private const val POLL_PERIOD_MS = 100L
private val SENSOR_NAMES = listOf("accel m/s²", "gyro rad/s", "temp °C")

@Composable
fun LiveScreen(controller: SpikeController, preview: PreviewSurface) {
    val camera by controller.streamer.status.collectAsStateWithLifecycle()
    val probe by controller.probe.collectAsStateWithLifecycle()
    val imu by controller.imu.state.collectAsStateWithLifecycle()
    val recordingFile by controller.recordingFile.collectAsStateWithLifecycle()
    val message by controller.message.collectAsStateWithLifecycle()

    var imuStatus by remember { mutableStateOf(DoubleArray(0)) }
    var recordingStatus by remember { mutableStateOf(LongArray(0)) }
    LaunchedEffect(Unit) {
        while (true) {
            imuStatus = Native.imuStatus()
            recordingStatus = Native.recordingStatus()
            delay(POLL_PERIOD_MS)
        }
    }

    val streaming = camera.state != "closed"
    val view = LocalView.current
    DisposableEffect(streaming) {
        view.keepScreenOn = streaming
        onDispose { view.keepScreenOn = false }
    }

    Row(Modifier.fillMaxSize()) {
        Box(Modifier.weight(1f).fillMaxHeight(), contentAlignment = Alignment.Center) {
            val aspect = camera.size?.let { it.width.toFloat() / it.height } ?: (4f / 3f)
            AndroidView(factory = { preview.view }, modifier = Modifier.aspectRatio(aspect))
        }
        Column(
            Modifier.width(380.dp).fillMaxHeight().verticalScroll(rememberScrollState()).padding(8.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            SourcePicker(probe?.sources.orEmpty(), controller, preview, camera)
            CameraPanel(camera)
            ImuPanel(imu, imuStatus, onConnect = { controller.imu.connect() })
            RecordPanel(recordingStatus, recordingFile, controller)
            if (message.isNotEmpty()) {
                Mono(message)
            }
        }
    }
}

@Composable
private fun SourcePicker(
    sources: List<CameraSource>,
    controller: SpikeController,
    preview: PreviewSurface,
    camera: CameraStatus,
) {
    var expanded by remember { mutableStateOf(false) }
    var selected by remember { mutableStateOf<CameraSource?>(null) }
    val source = selected ?: sources.firstOrNull()
    Heading("Camera source")
    Box {
        OutlinedButton(onClick = { expanded = true }, enabled = sources.isNotEmpty()) {
            Text(source?.label ?: "no sources (see Cameras tab)", fontSize = 12.sp)
        }
        DropdownMenu(expanded = expanded, onDismissRequest = { expanded = false }) {
            for (item in sources) {
                DropdownMenuItem(
                    text = { Text(item.label, fontSize = 12.sp) },
                    onClick = {
                        selected = item
                        expanded = false
                    },
                )
            }
        }
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Button(onClick = { source?.let { controller.openCamera(it, preview) } }, enabled = source != null) {
            Text("Open")
        }
        Button(onClick = controller::closeCamera, enabled = camera.state != "closed") { Text("Close") }
    }
}

@Composable
private fun CameraPanel(camera: CameraStatus) {
    Heading("Camera")
    Mono(
        """
        ${camera.state}
        size ${camera.size ?: "—"}, ${fmt(camera.fps, 0)} fps (range ${camera.fpsRange}), ${camera.frames} frames
        timestamp source ${camera.timestampSource}
        OIS ${camera.oisMode}, video stab. ${camera.videoStabilization}
        zoom ${camera.zoomRatio ?: "—"}, active physical ${camera.activePhysicalId ?: "—"}
        exposure ${fmt(camera.exposureMs, 2)} ms, RS skew ${fmt(camera.rollingShutterSkewMs, 2)} ms
        latency ${fmt(camera.latencyMs, 1)} ms (median ${fmt(camera.latencyMedianMs, 1)}, p99 ${fmt(camera.latencyP99Ms, 1)})
        """.trimIndent()
    )
}

@Composable
private fun ImuPanel(imu: ImuState, status: DoubleArray, onConnect: () -> Unit) {
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Heading("IMU: ${imu.connection}")
        OutlinedButton(onClick = onConnect) { Text("Connect") }
    }
    if (status.size <= Native.IMU_REJECTED_REPORTS) {
        return
    }
    val lines = SENSOR_NAMES.mapIndexed { sensor, name ->
        val base = sensor * Native.IMU_SENSOR_STRIDE
        val values = if (sensor == 2) {
            fmt(status[base], 2)
        } else {
            (0..2).joinToString(" ") { "%8s".format(fmt(status[base + it], 3)) }
        }
        "$name $values\n  ${fmt(status[base + Native.IMU_RATE], 0)}/s, " +
            "max gap ${fmt(status[base + Native.IMU_MAX_GAP_MS], 1)} ms"
    }
    Mono(
        lines.joinToString("\n") +
            "\nusb offset spread ${fmt(status[Native.IMU_USB_OFFSET_SPREAD_MS], 2)} ms" +
            "\nreports ${status[Native.IMU_ACCEPTED_REPORTS].toLong()}, " +
            "rejected ${status[Native.IMU_REJECTED_REPORTS].toLong()}"
    )
    imu.readback.forEach { Mono(it) }
}

@Composable
private fun RecordPanel(status: LongArray, file: String?, controller: SpikeController) {
    val active = status.getOrNull(Native.REC_ACTIVE) == 1L
    Heading("Recording")
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Button(onClick = controller::toggleRecording) { Text(if (active) "Stop" else "Record") }
        OutlinedButton(onClick = controller::writeTestRecording, enabled = !active) { Text("Test .rrd") }
    }
    if (!active) {
        return
    }
    val elapsedS = (SystemClock.elapsedRealtimeNanos() - status[Native.REC_STARTED_NS]) / 1e9
    Mono(
        """
        ${file ?: ""}
        ${fmt(elapsedS, 0)} s, ${status[Native.REC_FRAMES]} frames, ${status[Native.REC_IMU_SAMPLES]} IMU samples
        dropped ${status[Native.REC_DROPPED_FRAMES]} frames, ${status[Native.REC_DROPPED_EVENTS]} events
        JPEG ${fmt(status[Native.REC_JPEG_BYTES] / 1e6, 1)} MB, downscale ${status[Native.REC_LAST_DOWNSCALE_US]} µs
        """.trimIndent()
    )
}

@Composable
private fun Heading(text: String) {
    Text(text, style = MaterialTheme.typography.titleSmall)
}

@Composable
private fun Mono(text: String) {
    Text(text, fontFamily = FontFamily.Monospace, fontSize = 11.sp, lineHeight = 14.sp)
}

private fun fmt(value: Double, digits: Int): String =
    if (value.isNaN()) "—" else "%.${digits}f".format(value)
