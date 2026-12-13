package toyslam.spike.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import toyslam.spike.SpikeController

@Composable
fun CamerasScreen(controller: SpikeController) {
    val probe by controller.probe.collectAsStateWithLifecycle()
    val probeState by controller.probeState.collectAsStateWithLifecycle()
    val message by controller.message.collectAsStateWithLifecycle()
    val camera by controller.streamer.status.collectAsStateWithLifecycle()
    Column(Modifier.fillMaxSize().padding(8.dp)) {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            // Probing opens every camera, which would evict the running stream.
            Button(onClick = controller::runProbe, enabled = camera.state == "closed") { Text("Re-run probe") }
            Button(onClick = controller::saveProbeReport, enabled = probe != null) { Text("Save report") }
            Text("$probeState  $message")
        }
        Text(
            probe?.report?.toString(2) ?: "",
            fontFamily = FontFamily.Monospace,
            fontSize = 12.sp,
            modifier = Modifier.verticalScroll(rememberScrollState()).padding(top = 8.dp),
        )
    }
}
