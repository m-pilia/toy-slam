package toyslam.slam.ui

import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.foundation.layout.Row
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import toyslam.slam.SlamController
import toyslam.slam.camera.CalibrationOrigin

/** Camera sources with their calibration status. */
@Composable
fun SourceSheet(controller: SlamController, onDismiss: () -> Unit) {
    val probe by controller.probe.collectAsStateWithLifecycle()
    val probeState by controller.probeState.collectAsStateWithLifecycle()
    val settings by controller.settingsStore.settings.collectAsStateWithLifecycle()
    val selected = remember(settings.sourceKey, probe) { controller.selectedSource() }
    val sources = probe?.sources.orEmpty()
    val calibrations = remember(sources) { sources.associateWith { controller.calibrationFor(it) } }

    AlertDialog(
        onDismissRequest = onDismiss,
        confirmButton = { TextButton(onClick = onDismiss) { Text("Close") } },
        title = { Text("Camera source") },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                if (sources.isEmpty()) Text(probeState)
                for (source in sources) {
                    val calibration = calibrations.getValue(source)
                    Row(
                        Modifier.fillMaxWidth().clickable {
                            controller.settingsStore.update { it.copy(sourceKey = source.key) }
                        }.padding(vertical = 4.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        RadioButton(selected = source == selected, onClick = {
                            controller.settingsStore.update { it.copy(sourceKey = source.key) }
                        })
                        Column {
                            Text("${source.key}: ${source.label}", fontSize = 13.sp)
                            val status = when (calibration.origin) {
                                CalibrationOrigin.CALIBRATED -> "calibrated"
                                CalibrationOrigin.FACTORY -> "factory"
                                CalibrationOrigin.UNCALIBRATED -> "uncalibrated"
                            }
                            Text(
                                "$status — ${calibration.description}",
                                fontSize = 11.sp,
                                color = if (calibration.yaml == null) {
                                    MaterialTheme.colorScheme.error
                                } else {
                                    MaterialTheme.colorScheme.onSurfaceVariant
                                },
                            )
                        }
                    }
                }
                Text(
                    "Kalibr results: adb push calib/<key>.yaml ${controller.calibrations.directory.path}/",
                    fontSize = 11.sp,
                    modifier = Modifier.padding(top = 8.dp),
                )
            }
        },
    )
}
