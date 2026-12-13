package toyslam.slam.ui

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.PrimaryTabRow
import androidx.compose.material3.Surface
import androidx.compose.material3.Tab
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalView
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import toyslam.slam.SlamController

private val TABS = listOf("3D", "Sensors")

@Composable
fun SlamApp(controller: SlamController) {
    MaterialTheme(colorScheme = darkColorScheme()) {
        Surface(Modifier.fillMaxSize()) {
            var tab by rememberSaveable { mutableIntStateOf(0) }
            var dialog by rememberSaveable { mutableStateOf<String?>(null) }
            val run by controller.run.collectAsStateWithLifecycle()
            val view = LocalView.current
            DisposableEffect(run.kind) {
                view.keepScreenOn = run.kind != null
                onDispose { view.keepScreenOn = false }
            }

            Column {
                TopBar(controller, onDialog = { dialog = it })
                PrimaryTabRow(selectedTabIndex = tab) {
                    TABS.forEachIndexed { index, title ->
                        Tab(selected = tab == index, onClick = { tab = index }, text = { Text(title) })
                    }
                }
                Box(Modifier.weight(1f).fillMaxWidth()) {
                    when (tab) {
                        0 -> ThreeDTab()
                        else -> SensorsTab(controller)
                    }
                }
                StatusStrip(controller)
            }

            when (dialog) {
                "source" -> SourceSheet(controller, onDismiss = { dialog = null })
                "settings" -> SettingsDialog(controller.settingsStore, onDismiss = { dialog = null })
                "debug" -> DebugScreen(controller, onClose = { dialog = null })
            }
        }
    }
}
