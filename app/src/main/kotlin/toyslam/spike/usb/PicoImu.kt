package toyslam.spike.usb

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.hardware.usb.UsbRequest
import android.os.SystemClock
import android.util.Log
import androidx.core.content.IntentCompat
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import toyslam.spike.Native
import java.nio.ByteBuffer
import java.util.concurrent.TimeoutException

private const val VENDOR_ID = 0x1209
private const val PRODUCT_ID = 0x0001
private const val IN_ENDPOINT_ADDRESS = 0x81
private const val FEATURE_REPORT_LEN = 11
private const val REQUEST_COUNT = 4
private const val PACKET_SIZE = 64
private const val CONTROL_TIMEOUT_MS = 1000
private const val READ_TIMEOUT_MS = 100L

private const val HID_GET_REPORT = 0x01
private const val HID_SET_REPORT = 0x09
private const val HID_FEATURE_REPORT_TYPE = 0x0300
private const val REQUEST_TYPE_CLASS_INTERFACE_OUT = 0x21
private const val REQUEST_TYPE_CLASS_INTERFACE_IN = 0xA1

private data class SensorSetting(val reportId: Int, val name: String, val intervalMs: Int)

private val SENSOR_SETTINGS = listOf(
    SensorSetting(1, "accel", 5),
    SensorSetting(2, "gyro", 5),
    SensorSetting(3, "temperature", 1000),
)

data class ImuState(
    val connection: String = "disconnected",
    val defaults: List<String> = emptyList(),
    val readback: List<String> = emptyList(),
)

/**
 * pico-imu over USB host: permission, interface claim, feature setup and a
 * reader thread that forwards every input report to [Native.onImuReport].
 */
class PicoImu(private val context: Context) {
    private val usbManager = context.getSystemService(UsbManager::class.java)
    private val permissionAction = "${context.packageName}.USB_PERMISSION"
    private val mutableState = MutableStateFlow(ImuState())
    val state: StateFlow<ImuState> = mutableState

    @Volatile private var reader: Reader? = null

    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            val device = IntentCompat.getParcelableExtra(intent, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                ?: return
            when (intent.action) {
                permissionAction ->
                    if (intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                        start(device)
                    } else {
                        setConnection("permission denied")
                    }
                UsbManager.ACTION_USB_DEVICE_DETACHED ->
                    if (isPicoImu(device)) {
                        log(Log.INFO, "usb: pico-imu detached")
                        stop()
                    }
            }
        }
    }

    fun register() {
        val filter = IntentFilter().apply {
            addAction(permissionAction)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        context.registerReceiver(receiver, filter, Context.RECEIVER_NOT_EXPORTED)
    }

    fun unregister() {
        context.unregisterReceiver(receiver)
        stop()
    }

    /** Handles a `USB_DEVICE_ATTACHED` intent, or looks for an attached device. */
    fun connect(attached: UsbDevice? = null) {
        val device = attached?.takeIf(::isPicoImu)
            ?: usbManager.deviceList.values.firstOrNull(::isPicoImu)
        if (device == null) {
            setConnection("not found")
            return
        }
        log(Log.INFO, "usb: pico-imu attached (${device.deviceName})")
        if (usbManager.hasPermission(device)) {
            start(device)
        } else {
            setConnection("waiting for permission")
            // Mutable, so the system can add the device and grant extras.
            val intent = Intent(permissionAction).setPackage(context.packageName)
            val pending = PendingIntent.getBroadcast(context, 0, intent, PendingIntent.FLAG_MUTABLE)
            usbManager.requestPermission(device, pending)
        }
    }

    @Synchronized
    private fun start(device: UsbDevice) {
        if (reader?.isAlive == true) {
            return
        }
        reader = Reader(device).also { it.start() }
    }

    @Synchronized
    fun stop() {
        reader?.let {
            it.running = false
            it.join()
            setConnection("disconnected")
        }
        reader = null
    }

    private fun isPicoImu(device: UsbDevice) =
        device.vendorId == VENDOR_ID && device.productId == PRODUCT_ID

    private fun setConnection(connection: String) {
        mutableState.value = mutableState.value.copy(connection = connection)
    }

    private fun log(priority: Int, text: String) {
        Log.println(priority, Native.TAG, text)
        Native.logText(priority, text)
    }

    private inner class Reader(private val device: UsbDevice) : Thread("pico_imu") {
        @Volatile var running = true

        override fun run() {
            val connection = usbManager.openDevice(device)
            if (connection == null) {
                fail("openDevice failed")
                return
            }
            try {
                val (intf, endpoint) = findHidEndpoint() ?: run {
                    fail("no HID interface with IN endpoint 0x81")
                    return
                }
                // force = true detaches the kernel HID driver.
                val claimed = connection.claimInterface(intf, true)
                log(Log.INFO, "usb: claimInterface(${intf.id}, force) = $claimed")
                if (!claimed) {
                    fail("claimInterface failed")
                    return
                }
                try {
                    configureSensors(connection, intf.id)
                    readLoop(connection, endpoint)
                } finally {
                    disableSensors(connection, intf.id)
                    connection.releaseInterface(intf)
                }
            } finally {
                connection.close()
            }
        }

        private fun findHidEndpoint(): Pair<UsbInterface, UsbEndpoint>? {
            for (index in 0 until device.interfaceCount) {
                val intf = device.getInterface(index)
                if (intf.interfaceClass != UsbConstants.USB_CLASS_HID) {
                    continue
                }
                for (endpointIndex in 0 until intf.endpointCount) {
                    val endpoint = intf.getEndpoint(endpointIndex)
                    if (endpoint.address == IN_ENDPOINT_ADDRESS) {
                        return intf to endpoint
                    }
                }
            }
            return null
        }

        private fun configureSensors(connection: UsbDeviceConnection, interfaceId: Int) {
            val defaults = SENSOR_SETTINGS.map { getFeature(connection, interfaceId, it.reportId) }
            defaults.forEach { log(Log.INFO, "usb: default $it") }
            for (setting in SENSOR_SETTINGS) {
                val payload = Native.featureReport(setting.reportId, true, setting.intervalMs)
                val written = connection.controlTransfer(
                    REQUEST_TYPE_CLASS_INTERFACE_OUT, HID_SET_REPORT,
                    HID_FEATURE_REPORT_TYPE or setting.reportId, interfaceId,
                    payload, payload.size, CONTROL_TIMEOUT_MS,
                )
                if (written != payload.size) {
                    log(Log.WARN, "usb: SET_REPORT ${setting.name} returned $written")
                }
            }
            val readback = SENSOR_SETTINGS.map { getFeature(connection, interfaceId, it.reportId) }
            readback.forEach { log(Log.INFO, "usb: configured $it") }
            mutableState.value = ImuState(connection = "connected", defaults = defaults, readback = readback)
        }

        private fun getFeature(connection: UsbDeviceConnection, interfaceId: Int, reportId: Int): String {
            val buffer = ByteArray(FEATURE_REPORT_LEN)
            val read = connection.controlTransfer(
                REQUEST_TYPE_CLASS_INTERFACE_IN, HID_GET_REPORT,
                HID_FEATURE_REPORT_TYPE or reportId, interfaceId,
                buffer, buffer.size, CONTROL_TIMEOUT_MS,
            )
            return if (read < 0) {
                "report $reportId: GET_REPORT failed ($read)"
            } else {
                Native.describeFeature(buffer, read)
            }
        }

        private fun disableSensors(connection: UsbDeviceConnection, interfaceId: Int) {
            for (setting in SENSOR_SETTINGS) {
                val payload = Native.featureReport(setting.reportId, false, setting.intervalMs)
                connection.controlTransfer(
                    REQUEST_TYPE_CLASS_INTERFACE_OUT, HID_SET_REPORT,
                    HID_FEATURE_REPORT_TYPE or setting.reportId, interfaceId,
                    payload, payload.size, CONTROL_TIMEOUT_MS,
                )
            }
        }

        private fun readLoop(connection: UsbDeviceConnection, endpoint: UsbEndpoint) {
            val requests = List(REQUEST_COUNT) {
                UsbRequest().apply {
                    initialize(connection, endpoint)
                    clientData = ByteBuffer.allocateDirect(PACKET_SIZE)
                }
            }
            try {
                requests.forEach { it.queue(it.clientData as ByteBuffer) }
                while (running) {
                    val request = try {
                        connection.requestWait(READ_TIMEOUT_MS)
                    } catch (e: TimeoutException) {
                        continue
                    }
                    val hostRxNs = SystemClock.elapsedRealtimeNanos()
                    if (request == null) {
                        fail("transfer error")
                        return
                    }
                    val buffer = request.clientData as ByteBuffer
                    Native.onImuReport(buffer, buffer.position(), hostRxNs)
                    buffer.clear()
                    if (!request.queue(buffer)) {
                        fail("re-queue failed")
                        return
                    }
                }
                setConnection("disconnected")
            } finally {
                requests.forEach {
                    it.cancel()
                    it.close()
                }
            }
        }

        private fun fail(message: String) {
            log(Log.ERROR, "usb: $message")
            mutableState.value = ImuState(connection = "error: $message")
        }
    }
}
