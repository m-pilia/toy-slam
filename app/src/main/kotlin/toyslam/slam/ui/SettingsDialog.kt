package toyslam.slam.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import toyslam.slam.AXES
import toyslam.slam.FRAME_RATES
import toyslam.slam.Settings
import toyslam.slam.SettingsStore
import kotlin.math.roundToInt

@Composable
fun SettingsDialog(store: SettingsStore, onDismiss: () -> Unit) {
    val settings by store.settings.collectAsStateWithLifecycle()
    val update = store::update
    AlertDialog(
        onDismissRequest = onDismiss,
        confirmButton = { TextButton(onClick = onDismiss) { Text("Close") } },
        title = { Text("Settings") },
        text = {
            Column(
                Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(4.dp),
            ) {
                Heading("Camera")
                Text("Frame rate", fontSize = 12.sp)
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    for (fps in FRAME_RATES) {
                        FilterChip(
                            selected = settings.fps == fps,
                            onClick = { update { it.copy(fps = fps) } },
                            label = { Text("$fps fps") },
                        )
                    }
                }
                Heading("Exposure")
                Toggle("Auto exposure", settings.autoExposure) { v -> update { it.copy(autoExposure = v) } }
                Labeled("Exposure %.1f ms".format(settings.exposureMs)) {
                    Slider(
                        value = settings.exposureMs,
                        onValueChange = { v -> update { it.copy(exposureMs = (v * 2).roundToInt() / 2f) } },
                        valueRange = 1f..15f,
                        enabled = !settings.autoExposure,
                    )
                }
                Labeled(if (settings.iso == 0) "ISO from auto exposure" else "ISO ${settings.iso}") {
                    Slider(
                        value = settings.iso.toFloat(),
                        onValueChange = { v -> update { it.copy(iso = (v / 50).roundToInt() * 50) } },
                        valueRange = 0f..3200f,
                        enabled = !settings.autoExposure,
                    )
                }

                Heading("IMU mount")
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                    AxisPicker("IMU +X along camera", settings.imuX) { v -> update { it.copy(imuX = v) } }
                    AxisPicker("IMU +Y along camera", settings.imuY) { v -> update { it.copy(imuY = v) } }
                }
                Text(
                    "Camera axes: x right, y down, z forward in the sensor image. " +
                        (settings.mountError() ?: "OK"),
                    fontSize = 11.sp,
                    color = if (settings.mountError() == null) {
                        MaterialTheme.colorScheme.onSurfaceVariant
                    } else {
                        MaterialTheme.colorScheme.error
                    },
                )
                Text("Camera position in the IMU frame (cm)", fontSize = 12.sp)
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    for (axis in 0..2) {
                        NumberField("xyz"[axis].toString(), settings.cameraInImuCm[axis]) { v ->
                            update { it.copy(cameraInImuCm = it.cameraInImuCm.toMutableList().also { list -> list[axis] = v }) }
                        }
                    }
                }

                Heading("VINS")
                Labeled("Feature publish rate ${settings.freq} Hz") {
                    Slider(
                        value = settings.freq.toFloat(),
                        onValueChange = { v -> update { it.copy(freq = v.roundToInt()) } },
                        valueRange = 5f..15f,
                    )
                }
                Labeled("Max features ${settings.maxCnt}") {
                    Slider(
                        value = settings.maxCnt.toFloat(),
                        onValueChange = { v -> update { it.copy(maxCnt = (v / 10).roundToInt() * 10) } },
                        valueRange = 50f..250f,
                    )
                }
                Toggle("Loop closure", settings.loopClosure) { v -> update { it.copy(loopClosure = v) } }
                Toggle("Estimate time offset (td)", settings.estimateTd) { v -> update { it.copy(estimateTd = v) } }
                Toggle("Rolling-shutter model", settings.rollingShutter) { v -> update { it.copy(rollingShutter = v) } }
                OutlinedButton(onClick = { update { Settings(sourceKey = it.sourceKey) } }) { Text("Defaults") }
            }
        },
    )
}

@Composable
private fun Heading(text: String) {
    Text(text, style = MaterialTheme.typography.titleSmall)
}

@Composable
private fun Labeled(label: String, content: @Composable () -> Unit) {
    Column {
        Text(label, fontSize = 12.sp)
        content()
    }
}

@Composable
private fun Toggle(label: String, checked: Boolean, onChange: (Boolean) -> Unit) {
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Switch(checked = checked, onCheckedChange = onChange)
        Text(label, fontSize = 13.sp)
    }
}

@Composable
private fun AxisPicker(label: String, value: String, onChange: (String) -> Unit) {
    var expanded by remember { mutableStateOf(false) }
    Column {
        Text(label, fontSize = 12.sp)
        Box {
            OutlinedButton(onClick = { expanded = true }) { Text(value) }
            DropdownMenu(expanded = expanded, onDismissRequest = { expanded = false }) {
                for (axis in AXES) {
                    DropdownMenuItem(text = { Text(axis) }, onClick = {
                        expanded = false
                        onChange(axis)
                    })
                }
            }
        }
    }
}

@Composable
private fun NumberField(label: String, value: Float, onChange: (Float) -> Unit) {
    var text by remember { mutableStateOf(value.toString()) }
    OutlinedTextField(
        value = text,
        onValueChange = {
            text = it
            it.toFloatOrNull()?.let(onChange)
        },
        label = { Text(label) },
        singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
        modifier = Modifier.width(90.dp),
    )
}
