package toyslam.slam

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
import toyslam.slam.ui.SlamApp

class MainActivity : ComponentActivity() {
    private lateinit var controller: SlamController

    private val cameraPermission =
        registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            if (granted) controller.runProbe()
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        Native.init()
        controller = SlamController(applicationContext)
        controller.imu.register()
        connectImu(intent)

        setContent { SlamApp(controller) }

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
        // The camera is lost in the background anyway.
        controller.stop()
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
