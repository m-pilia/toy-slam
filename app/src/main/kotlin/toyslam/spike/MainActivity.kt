package toyslam.spike

import android.Manifest
import android.content.Intent
import android.content.pm.PackageManager
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.core.content.IntentCompat
import toyslam.spike.ui.PreviewSurface
import toyslam.spike.ui.SpikeApp

class MainActivity : ComponentActivity() {
    private lateinit var controller: SpikeController

    private val cameraPermission =
        registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            if (granted) controller.runProbe()
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        Native.init()
        controller = SpikeController(applicationContext)
        controller.imu.register()
        connectImu(intent)

        val preview = PreviewSurface(this, onDestroyed = controller::closeCamera)
        setContent { SpikeApp(controller, preview) }

        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
            controller.runProbe()
        } else {
            cameraPermission.launch(Manifest.permission.CAMERA)
        }
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        connectImu(intent)
    }

    override fun onStop() {
        controller.stopRecording()
        controller.closeCamera()
        super.onStop()
    }

    override fun onDestroy() {
        controller.imu.unregister()
        controller.release()
        super.onDestroy()
    }

    private fun connectImu(intent: Intent) {
        val attached = if (intent.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) {
            IntentCompat.getParcelableExtra(intent, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
        } else {
            null
        }
        controller.imu.connect(attached)
    }
}
