package toyslam.spike.ui

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.PrimaryTabRow
import androidx.compose.material3.Surface
import androidx.compose.material3.Tab
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import toyslam.spike.SpikeController

private val TABS = listOf("Live", "Cameras")

@Composable
fun SpikeApp(controller: SpikeController, preview: PreviewSurface) {
    MaterialTheme(colorScheme = darkColorScheme()) {
        Surface(Modifier.fillMaxSize()) {
            var selected by rememberSaveable { mutableIntStateOf(0) }
            Column {
                PrimaryTabRow(selectedTabIndex = selected) {
                    TABS.forEachIndexed { index, title ->
                        Tab(selected = selected == index, onClick = { selected = index }, text = { Text(title) })
                    }
                }
                // The live screen stays composed under the cameras screen, so
                // the preview surface of a running camera is not destroyed.
                Box {
                    LiveScreen(controller, preview)
                    if (selected == 1) {
                        Surface(Modifier.fillMaxSize()) { CamerasScreen(controller) }
                    }
                }
            }
        }
    }
}
