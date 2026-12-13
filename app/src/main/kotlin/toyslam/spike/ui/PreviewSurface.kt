package toyslam.spike.ui

import android.content.Context
import android.util.Size
import android.view.Surface
import android.view.SurfaceHolder
import android.view.SurfaceView

/**
 * The camera preview `SurfaceView`. Camera sessions need the surface at its
 * final buffer size, so [request] waits until a fixed size has been applied.
 * Main thread only.
 */
class PreviewSurface(context: Context, private val onDestroyed: () -> Unit) : SurfaceHolder.Callback {
    val view = SurfaceView(context).also { it.holder.addCallback(this) }

    private var currentSize: Size? = null
    private var pending: Pair<Size, (Surface) -> Unit>? = null

    fun request(size: Size, onReady: (Surface) -> Unit) {
        pending = size to onReady
        view.holder.setFixedSize(size.width, size.height)
        deliverIfReady()
    }

    override fun surfaceCreated(holder: SurfaceHolder) = Unit

    override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) {
        currentSize = Size(width, height)
        deliverIfReady()
    }

    override fun surfaceDestroyed(holder: SurfaceHolder) {
        currentSize = null
        onDestroyed()
    }

    private fun deliverIfReady() {
        val (size, onReady) = pending ?: return
        if (size == currentSize) {
            pending = null
            onReady(view.holder.surface)
        }
    }
}
