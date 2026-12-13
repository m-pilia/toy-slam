package toyslam.slam.ui

import android.graphics.Bitmap
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import kotlinx.coroutines.delay
import toyslam.slam.Native
import toyslam.slam.SlamController
import java.nio.ByteBuffer
import kotlin.math.abs
import kotlin.math.max

private const val REFRESH_MS = 66L
private const val PLOT_ROWS = 600
private const val PLOT_SECONDS = 10f
private const val MAX_FEATURES = 400
private val AXIS_COLORS = listOf(Color(0xFFE05050), Color(0xFF50C050), Color(0xFF5090FF))

private class Snapshot(
    val bitmap: Bitmap?,
    val features: FloatArray,
    val featureCount: Int,
    val plot: FloatArray,
    val plotRows: Int,
    val values: DoubleArray,
)

@Composable
fun SensorsTab(controller: SlamController) {
    val camera by controller.streamer.status.collectAsStateWithLifecycle()
    val imu by controller.imu.state.collectAsStateWithLifecycle()
    var snapshot by remember { mutableStateOf<Snapshot?>(null) }
    LaunchedEffect(Unit) {
        val pixels = ByteBuffer.allocateDirect(Native.PROCESSED_WIDTH * Native.PROCESSED_HEIGHT)
        val argb = IntArray(Native.PROCESSED_WIDTH * Native.PROCESSED_HEIGHT)
        while (true) {
            val features = FloatArray(MAX_FEATURES * 3)
            val count = Native.processedFrame(pixels, features)
            val bitmap = if (count >= 0) {
                for (i in argb.indices) {
                    val y = pixels.get(i).toInt() and 0xFF
                    argb[i] = (0xFF shl 24) or (y shl 16) or (y shl 8) or y
                }
                Bitmap.createBitmap(argb, Native.PROCESSED_WIDTH, Native.PROCESSED_HEIGHT, Bitmap.Config.ARGB_8888)
            } else {
                null
            }
            val plot = FloatArray(PLOT_ROWS * 7)
            val rows = Native.imuPlot(plot)
            snapshot = Snapshot(bitmap, features, max(count, 0), plot, rows, Native.imuValues())
            delay(REFRESH_MS)
        }
    }
    val current = snapshot ?: return

    Row(Modifier.fillMaxSize().padding(8.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Box(Modifier.weight(1f).fillMaxHeight(), contentAlignment = Alignment.Center) {
            val bitmap = current.bitmap
            if (bitmap == null) {
                Text("no frame (start SLAM or a calibration recording)")
            } else {
                val image = remember(bitmap) { bitmap.asImageBitmap() }
                Canvas(Modifier.aspectRatio(4f / 3f).fillMaxWidth()) {
                    drawImage(image, dstSize = IntSize(size.width.toInt(), size.height.toInt()))
                    val scale = size.width / Native.PROCESSED_WIDTH
                    for (i in 0 until current.featureCount) {
                        val track = current.features[3 * i + 2]
                        val ratio = (track / 20f).coerceIn(0f, 1f)
                        drawCircle(
                            Color(ratio, 0f, 1f - ratio),
                            radius = 3.dp.toPx(),
                            center = Offset(current.features[3 * i] * scale, current.features[3 * i + 1] * scale),
                            style = Stroke(1.5.dp.toPx()),
                        )
                    }
                }
            }
        }
        Column(Modifier.weight(1f).fillMaxHeight(), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("accel m/s²", fontSize = 12.sp)
            Plot(current, firstColumn = 1, Modifier.weight(1f).fillMaxWidth())
            Text("gyro rad/s", fontSize = 12.sp)
            Plot(current, firstColumn = 4, Modifier.weight(1f).fillMaxWidth())
            Values(current.values, imu.connection, camera.fps)
        }
    }
}

@Composable
private fun Plot(snapshot: Snapshot, firstColumn: Int, modifier: Modifier) {
    Canvas(modifier) {
        drawRect(Color(0xFF202020))
        if (snapshot.plotRows < 2) return@Canvas
        var range = 0.1f
        for (row in 0 until snapshot.plotRows) {
            for (axis in 0..2) {
                val v = snapshot.plot[row * 7 + firstColumn + axis]
                if (!v.isNaN()) range = max(range, abs(v))
            }
        }
        drawLine(Color.Gray, Offset(0f, size.height / 2), Offset(size.width, size.height / 2))
        for (axis in 0..2) {
            drawSeries(snapshot, firstColumn + axis, range, AXIS_COLORS[axis])
        }
    }
}

private fun DrawScope.drawSeries(snapshot: Snapshot, column: Int, range: Float, color: Color) {
    val path = Path()
    var started = false
    for (row in 0 until snapshot.plotRows) {
        val ago = snapshot.plot[row * 7]
        val v = snapshot.plot[row * 7 + column]
        if (v.isNaN()) continue
        val x = size.width * (1f - ago / PLOT_SECONDS)
        val y = size.height * (0.5f - 0.5f * v / range)
        if (started) path.lineTo(x, y) else path.moveTo(x, y)
        started = true
    }
    drawPath(path, color, style = Stroke(1.dp.toPx()))
}

@Composable
private fun Values(v: DoubleArray, connection: String, cameraFps: Double) {
    if (v.size <= Native.IMU_EXPOSURE_MS) return
    val sensor = { index: Int, digits: Int ->
        val base = index * Native.IMU_SENSOR_STRIDE
        (0..2).joinToString(" ") { "%7s".format(fmt(v[base + it], digits)) }
    }
    val rate = { index: Int -> fmt(v[index * Native.IMU_SENSOR_STRIDE + Native.IMU_RATE], 0) }
    Text(
        """
        IMU $connection — accel ${rate(0)}/s, gyro ${rate(1)}/s, temp ${rate(2)}/s
        accel ${sensor(0, 3)}   gyro ${sensor(1, 3)}
        temperature ${fmt(v[2 * Native.IMU_SENSOR_STRIDE], 2)} °C, reports ${v[Native.IMU_ACCEPTED_REPORTS].toLong()} (rejected ${v[Native.IMU_REJECTED_REPORTS].toLong()})
        sync offset ${fmt(v[Native.IMU_SYNC_OFFSET_MS], 3)} ms, drift ${fmt(v[Native.IMU_SYNC_DRIFT_PPM], 1)} ppm, residual ${fmt(v[Native.IMU_SYNC_RESIDUAL_MS], 3)} ms
        camera ${fmt(cameraFps, 0)} fps, delivery ${fmt(v[Native.IMU_DELIVERY_LATENCY_MS], 1)} ms, exposure ${fmt(v[Native.IMU_EXPOSURE_MS], 2)} ms, skew ${fmt(v[Native.IMU_SKEW_MS], 2)} ms
        """.trimIndent(),
        fontFamily = FontFamily.Monospace,
        fontSize = 11.sp,
        lineHeight = 13.sp,
    )
}
