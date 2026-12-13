package toyslam.slam.ui

import android.annotation.SuppressLint
import android.content.Context
import android.opengl.GLSurfaceView
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.FilterChip
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import toyslam.slam.gl.OrbitCamera
import toyslam.slam.gl.SlamRenderer

private const val FRAME_PERIOD_MS = 33L

/**
 * One finger orbits, pinch zooms, two fingers pan. Renders on demand at
 * ≤ 30 Hz.
 */
@SuppressLint("ViewConstructor")
private class SlamGlView(context: Context, private val renderer: SlamRenderer) : GLSurfaceView(context) {
    private val camera = renderer.camera
    private var lastX = 0f
    private var lastY = 0f
    private var lastPointers = 0
    private val scaleDetector = ScaleGestureDetector(context, object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
        override fun onScale(detector: ScaleGestureDetector): Boolean {
            camera.zoom(detector.scaleFactor)
            return true
        }
    })
    private val tick = object : Runnable {
        override fun run() {
            requestRender()
            postDelayed(this, FRAME_PERIOD_MS)
        }
    }

    init {
        setEGLContextClientVersion(3)
        setRenderer(renderer)
        renderMode = RENDERMODE_WHEN_DIRTY
    }

    override fun onAttachedToWindow() {
        super.onAttachedToWindow()
        post(tick)
    }

    override fun onDetachedFromWindow() {
        removeCallbacks(tick)
        super.onDetachedFromWindow()
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        scaleDetector.onTouchEvent(event)
        // Centroid of all pointers, so pans do not jump when fingers change.
        var x = 0f
        var y = 0f
        for (i in 0 until event.pointerCount) {
            x += event.getX(i)
            y += event.getY(i)
        }
        x /= event.pointerCount
        y /= event.pointerCount
        if (event.actionMasked == MotionEvent.ACTION_MOVE && event.pointerCount == lastPointers) {
            val dx = x - lastX
            val dy = y - lastY
            if (event.pointerCount == 1) {
                camera.orbit(dx, dy)
            } else {
                camera.pan(dx, dy, renderer.viewHeight)
            }
        }
        lastX = x
        lastY = y
        lastPointers = if (event.actionMasked == MotionEvent.ACTION_POINTER_UP) {
            event.pointerCount - 1
        } else {
            event.pointerCount
        }
        return true
    }
}

@Composable
fun ThreeDTab() {
    val context = LocalContext.current
    val renderer = remember { SlamRenderer(OrbitCamera()) }
    val view = remember { SlamGlView(context, renderer) }
    var follow by remember { mutableStateOf(renderer.camera.follow) }
    DisposableEffect(view) {
        view.onResume()
        onDispose { view.onPause() }
    }
    Box(Modifier.fillMaxSize()) {
        AndroidView(factory = { view }, modifier = Modifier.fillMaxSize())
        Row(
            Modifier.align(Alignment.TopEnd).padding(8.dp),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            FilterChip(
                selected = follow && renderer.camera.follow,
                onClick = {
                    renderer.camera.follow = !renderer.camera.follow
                    follow = renderer.camera.follow
                },
                label = { Text("Follow") },
            )
            OutlinedButton(onClick = renderer.camera::topDown) { Text("Top-down") }
            OutlinedButton(onClick = {
                renderer.camera.reset()
                follow = true
            }) { Text("Reset view") }
        }
    }
}
