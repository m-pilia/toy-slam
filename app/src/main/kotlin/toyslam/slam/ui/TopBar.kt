package toyslam.slam.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.AssistChip
import androidx.compose.material3.Button
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import toyslam.slam.RunKind
import toyslam.slam.SlamController

@Composable
fun TopBar(controller: SlamController, onDialog: (String) -> Unit) {
    val run by controller.run.collectAsStateWithLifecycle()
    val settings by controller.settingsStore.settings.collectAsStateWithLifecycle()
    val probe by controller.probe.collectAsStateWithLifecycle()
    val source = remember(probe, settings.sourceKey) { controller.selectedSource() }
    val idle = run.kind == null && !run.busy
    var menu by remember { mutableStateOf(false) }

    Row(
        Modifier.fillMaxWidth().padding(horizontal = 8.dp),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        AssistChip(
            onClick = { onDialog("source") },
            enabled = idle,
            label = { Text(source?.key ?: "no camera", fontSize = 12.sp) },
        )
        if (run.kind == RunKind.SLAM) {
            Button(onClick = controller::stop, enabled = !run.busy) { Text("Stop") }
            OutlinedButton(onClick = controller::reset, enabled = !run.busy) { Text("Reset") }
        } else if (run.kind == RunKind.CALIBRATION) {
            Button(onClick = controller::stop, enabled = !run.busy) { Text("Stop calibration rec.") }
        } else {
            Button(onClick = { controller.start(RunKind.SLAM) }, enabled = idle) { Text("Start SLAM") }
        }
        FilterChip(
            selected = settings.recordSession,
            onClick = { controller.settingsStore.update { it.copy(recordSession = !it.recordSession) } },
            enabled = idle,
            label = { Text("Record session", fontSize = 12.sp) },
        )
        FilterChip(
            selected = settings.recordRrd,
            onClick = { controller.settingsStore.update { it.copy(recordRrd = !it.recordRrd) } },
            enabled = idle,
            label = { Text("Record .rrd", fontSize = 12.sp) },
        )
        Text(
            run.message,
            fontSize = 12.sp,
            maxLines = 2,
            overflow = TextOverflow.Ellipsis,
            modifier = Modifier.weight(1f),
        )
        Box {
            TextButton(onClick = { menu = true }) { Text("⋮") }
            DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
                DropdownMenuItem(text = { Text("Settings") }, enabled = idle, onClick = {
                    menu = false
                    onDialog("settings")
                })
                DropdownMenuItem(text = { Text("Calibration recording") }, enabled = idle, onClick = {
                    menu = false
                    controller.start(RunKind.CALIBRATION)
                })
                DropdownMenuItem(text = { Text("Debug (camera probe)") }, enabled = idle, onClick = {
                    menu = false
                    onDialog("debug")
                })
            }
        }
    }
}
