package com.example.rlhexapod.servo

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.os.Build
import androidx.core.content.ContextCompat
import androidx.core.content.IntentCompat
import com.hoho.android.usbserial.driver.CdcAcmSerialDriver
import com.hoho.android.usbserial.driver.ProbeTable
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import java.io.IOException

/** The Maestro over USB host, on its first CDC port (Command). The library doesn't know Pololu's ids, hence the ProbeTable. */
class MaestroLink(private val context: Context) : ServoLink {
    private val usb = context.getSystemService(UsbManager::class.java)
    private val io = Any()
    private val readBuffer = ByteArray(64)

    private var connection: UsbDeviceConnection? = null
    private var productId = 0

    @Volatile private var port: UsbSerialPort? = null
    @Volatile private var channels = 18
    @Volatile private var statusText = "Not plugged in"

    override val connected get() = port != null
    override val channelCount get() = channels
    override val status get() = statusText

    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context, intent: Intent) {
            when (intent.action) {
                UsbManager.ACTION_USB_DEVICE_ATTACHED -> scan()
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    val device = IntentCompat.getParcelableExtra(intent, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                    if (device?.vendorId == MaestroProtocol.VENDOR_POLOLU) close("Unplugged")
                }
                ACTION_PERMISSION -> {
                    val device = IntentCompat.getParcelableExtra(intent, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                    if (device != null && intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                        open(device)
                    } else {
                        statusText = "USB permission refused. Replug the Maestro to be asked again."
                    }
                }
            }
        }
    }

    fun start() {
        val filter = IntentFilter().apply {
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
            addAction(ACTION_PERMISSION)
        }
        ContextCompat.registerReceiver(context, receiver, filter, ContextCompat.RECEIVER_NOT_EXPORTED)
        scan()
    }

    fun stop() {
        context.unregisterReceiver(receiver)
        close("Stopped")
    }

    /** Look for a plugged-in Maestro, asking for permission if needed. */
    fun scan() {
        if (connected) return
        val device = usb.deviceList.values.firstOrNull { it.vendorId == MaestroProtocol.VENDOR_POLOLU }
        if (device == null) {
            statusText = "Not plugged in"
        } else if (usb.hasPermission(device)) {
            open(device)
        } else {
            statusText = "Waiting for USB permission: answer the dialog on the phone"
            // The system fills in the extras, so this has to be mutable, and mutable needs an explicit package.
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
            val intent = Intent(ACTION_PERMISSION).setPackage(context.packageName)
            usb.requestPermission(device, PendingIntent.getBroadcast(context, 0, intent, flags))
        }
    }

    private fun open(device: UsbDevice) {
        synchronized(io) {
            if (port != null) return
            try {
                val table = ProbeTable().addProduct(device.vendorId, device.productId, CdcAcmSerialDriver::class.java)
                val driver = UsbSerialProber(table).probeDevice(device) ?: throw IOException("No serial driver for this board")
                val opened = usb.openDevice(device) ?: throw IOException("Android wouldn't open the device")
                val first = driver.ports[0]
                try {
                    first.open(opened)
                } catch (e: IOException) {
                    opened.close()
                    throw e
                }
                try {
                    first.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                } catch (_: Exception) {
                    // The Command port doesn't use the baud rate, so a board that refuses it still works.
                }
                connection = opened
                productId = device.productId
                channels = MaestroProtocol.channelCount(device.productId)
                port = first
                statusText = "Connected: product 0x%04X, %d channels".format(device.productId, channels)
            } catch (e: Exception) {
                statusText = "Couldn't open the Maestro: ${e.message}"
            }
        }
    }

    private fun close(why: String) {
        synchronized(io) {
            val open = port ?: run {
                statusText = why
                return
            }
            port = null
            try {
                open.close()
            } catch (_: Exception) {
            }
            try {
                connection?.close()
            } catch (_: Exception) {
            }
            connection = null
            statusText = why
        }
    }

    override fun fail(why: String) = close("USB error: $why")

    override fun write(targetsByChannel: IntArray) {
        val bytes = if (MaestroProtocol.isMini(productId)) {
            MaestroProtocol.setMultipleTargets(targetsByChannel)
        } else {
            MaestroProtocol.setTargetsOneByOne(targetsByChannel)
        }
        synchronized(io) {
            val open = port ?: throw IOException("Not connected")
            open.write(bytes, WRITE_TIMEOUT_MS)
        }
    }

    override fun writeLimits(speed: Int, acceleration: Int) {
        val bytes = MaestroProtocol.setLimits(channels, speed, acceleration)
        synchronized(io) {
            val open = port ?: throw IOException("Not connected")
            open.write(bytes, WRITE_TIMEOUT_MS)
        }
    }

    override fun readTarget(channel: Int) = request(MaestroProtocol.getPosition(channel))

    override fun readErrors() = request(MaestroProtocol.getErrors())

    private fun request(command: ByteArray): Int {
        synchronized(io) {
            val open = port ?: throw IOException("Not connected")
            // Two tries: a stale byte would shift the reply, so each try starts by emptying the line.
            repeat(2) {
                while (open.read(readBuffer, 1) > 0) {
                    // discard
                }
                open.write(command, WRITE_TIMEOUT_MS)
                var have = 0
                var low: Byte = 0
                val deadline = System.nanoTime() + READ_TIMEOUT_MS * 1_000_000L
                while (System.nanoTime() < deadline) {
                    val got = open.read(readBuffer, READ_TIMEOUT_MS)
                    for (i in 0 until got) {
                        if (have == 0) low = readBuffer[i] else return MaestroProtocol.word(low, readBuffer[i])
                        have++
                    }
                }
            }
            throw IOException("The Maestro didn't answer")
        }
    }

    private companion object {
        const val ACTION_PERMISSION = "com.example.rlhexapod.USB_PERMISSION"
        const val WRITE_TIMEOUT_MS = 15
        const val READ_TIMEOUT_MS = 20
    }
}
