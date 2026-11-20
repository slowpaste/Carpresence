package com.teleplisence.truck

import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbManager
import android.os.Handler
import android.os.Looper
import android.util.Log

/**
 * The D500 plugged straight into the phone through its stock USB board (CP2102 USB-serial).
 *
 * Checks once a second whether the board is attached; opens it at 230 400 baud 8N1 with the three
 * CP210x setup requests, reads the byte stream on its own thread, finds the 47-byte LD packets,
 * checks each one's CRC-8 (polynomial 0x4D) and hands the 42-byte body (speed .. end angle) on,
 * exactly what the XIAO forwards over Bluetooth.
 */
class LidarUsb(private val ctx: Context, private val onBody: (ByteArray, Int) -> Unit) {

    enum class State { NOT_ATTACHED, NO_PERMISSION, OPEN, ERROR }

    @Volatile var state = State.NOT_ATTACHED; private set
    @Volatile var error: String? = null; private set
    @Volatile var packetsPerSec = 0; private set
    @Volatile var badCrc = 0; private set
    @Volatile var lastPacketMs = 0L; private set

    private val usb = ctx.getSystemService(Context.USB_SERVICE) as UsbManager
    private val main = Handler(Looper.getMainLooper())
    private var conn: UsbDeviceConnection? = null
    private var device: UsbDevice? = null
    private var reader: Thread? = null
    @Volatile private var reading = false
    private var asked: UsbDevice? = null
    private var packets = 0

    private val tick = object : Runnable {
        override fun run() {
            packetsPerSec = packets; packets = 0
            check()
            main.postDelayed(this, 1000)
        }
    }

    fun start() { main.post(tick) }

    fun stop() { main.removeCallbacks(tick); close() }

    private fun find(): UsbDevice? = usb.deviceList.values.firstOrNull { it.vendorId == VID && it.productId == PID }

    private fun check() {
        val d = find()
        if (d == null) { if (device != null) close(); state = State.NOT_ATTACHED; asked = null; return }
        if (device != null && reading) return
        if (!usb.hasPermission(d)) {
            state = State.NO_PERMISSION
            // Ask once per plug-in (the dialog is mid-screen: answer it before the lidar covers it)
            if (asked != d) {
                asked = d
                val pi = PendingIntent.getBroadcast(ctx, 0, Intent(ACTION_PERMISSION).setPackage(ctx.packageName), PendingIntent.FLAG_IMMUTABLE)
                usb.requestPermission(d, pi)
            }
            return
        }
        open(d)
    }

    private fun open(d: UsbDevice) {
        close()
        try {
            val intf = d.getInterface(0)
            var inEp: UsbEndpoint? = null
            for (i in 0 until intf.endpointCount) {
                val ep = intf.getEndpoint(i)
                if (ep.type == UsbConstants.USB_ENDPOINT_XFER_BULK && ep.direction == UsbConstants.USB_DIR_IN) inEp = ep
            }
            val c = usb.openDevice(d) ?: throw IllegalStateException("could not open the USB device")
            if (inEp == null || !c.claimInterface(intf, true)) { c.close(); throw IllegalStateException("no serial interface") }
            // CP210x: enable the UART, 8N1, baud rate, DTR/RTS on
            ctl(c, 0x00, 0x0001)
            ctl(c, 0x03, 0x0800)
            val baud = byteArrayOf((BAUD and 0xFF).toByte(), (BAUD shr 8 and 0xFF).toByte(), (BAUD shr 16 and 0xFF).toByte(), (BAUD shr 24 and 0xFF).toByte())
            if (c.controlTransfer(0x41, 0x1E, 0, 0, baud, 4, 1000) < 0) throw IllegalStateException("could not set 230400 baud")
            ctl(c, 0x07, 0x0303)
            conn = c; device = d
            state = State.OPEN; error = null
            reading = true
            val ep = inEp
            reader = Thread({ readLoop(c, ep) }, "lidar-usb").apply { isDaemon = true; start() }
            Log.i(TAG, "D500 open on USB")
        } catch (t: Throwable) {
            state = State.ERROR; error = t.message
            Log.w(TAG, "open failed", t)
        }
    }

    private fun ctl(c: UsbDeviceConnection, req: Int, value: Int) {
        if (c.controlTransfer(0x41, req, value, 0, null, 0, 1000) < 0) throw IllegalStateException("CP2102 setup request $req failed")
    }

    private fun readLoop(c: UsbDeviceConnection, ep: UsbEndpoint) {
        val buf = ByteArray(16384)
        val pkt = ByteArray(47)
        var idx = 0
        while (reading) {
            val n = c.bulkTransfer(ep, buf, buf.size, 200)
            if (n < 0) {
                if (find() == null) break   // unplugged
                continue                    // timeout: no bytes this time
            }
            for (k in 0 until n) {
                val b = buf[k]
                if (idx == 0 && b != 0x54.toByte()) continue
                if (idx == 1 && b != 0x2C.toByte()) { idx = if (b == 0x54.toByte()) 1 else 0; if (idx == 1) pkt[0] = b; continue }
                pkt[idx++] = b
                if (idx == 47) {
                    idx = 0
                    var crc = 0
                    for (i in 0 until 46) crc = CRC[(crc xor (pkt[i].toInt() and 0xFF))]
                    if (crc != (pkt[46].toInt() and 0xFF)) { badCrc++; continue }
                    packets++
                    lastPacketMs = System.currentTimeMillis()
                    onBody(pkt, 2)
                }
            }
        }
        main.post { if (conn === c) { close(); state = if (find() == null) State.NOT_ATTACHED else State.ERROR } }
    }

    private fun close() {
        reading = false
        reader?.join(500); reader = null
        conn?.close(); conn = null; device = null
    }

    /** Bytes are arriving (the board is open and the lidar is spinning). */
    fun live() = state == State.OPEN && System.currentTimeMillis() - lastPacketMs < 1000

    companion object {
        const val TAG = "LidarUsb"
        const val VID = 0x10C4   // Silicon Labs
        const val PID = 0xEA60   // CP2102
        const val BAUD = 230400
        const val ACTION_PERMISSION = "com.teleplisence.truck.USB_PERMISSION"
        private val CRC = IntArray(256).also { t ->
            for (i in 0 until 256) {
                var c = i
                repeat(8) { c = if (c and 0x80 != 0) ((c shl 1) xor 0x4D) and 0xFF else (c shl 1) and 0xFF }
                t[i] = c
            }
        }
    }
}
