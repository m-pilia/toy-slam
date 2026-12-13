package toyslam.slam.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import toyslam.slam.SlamController

/** The camera probe: every source the HAL offers, and the raw report. */
@Composable
fun DebugScreen(controller: SlamController, onClose: () -> Unit) {
    val probe by controller.probe.collectAsStateWithLifecycle()
    val probeState by controller.probeState.collectAsStateWithLifecycle()
    var message by remember { mutableStateOf("") }
    Surface(Modifier.fillMaxSize()) {
        Column(Modifier.fillMaxSize().padding(8.dp)) {
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                Button(onClick = onClose) { Text("Back") }
                // Probing opens every camera; only offered while no run is active.
                Button(onClick = controller::runProbe) { Text("Re-run probe") }
                Button(onClick = { message = controller.saveProbeReport() }, enabled = probe != null) {
                    Text("Save report")
                }
                Text("$probeState  $message", fontSize = 12.sp)
            }
            Text(
                probe?.report?.toString(2) ?: "",
                fontFamily = FontFamily.Monospace,
                fontSize = 12.sp,
                modifier = Modifier.verticalScroll(rememberScrollState()).padding(top = 8.dp),
            )
        }
    }
}
