package com.teleplisence.truck

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.ParcelUuid
import android.os.SystemClock
import android.util.Log
import java.util.UUID

/**
 * BLE GATT client for the XIAO ESP32-C6 RC receiver (firmware/xiao_esp32c6_ble_rc).
 * Scans for the service UUID, connects, subscribes to telemetry and writes 8-byte control frames
 * without response. Reconnects on its own. If frames stop, the ESP32's 250 ms failsafe stops the truck.
 */
@SuppressLint("MissingPermission") // permissions are requested by MainActivity before the service starts
class BleLink(
    private val ctx: Context,
    private val onTelemetry: (ByteArray) -> Unit,
    private val onLidar: (ByteArray) -> Unit = {},
    private val onTof8: (ByteArray) -> Unit = {},
    private val onRearTest: (ByteArray) -> Unit = {},
    private val onConnected: () -> Unit = {},
) {

    enum class State { OFF, SCANNING, CONNECTING, READY }

    @Volatile var state = State.OFF; private set
    @Volatile var deviceName: String? = null; private set
    @Volatile var rssi = 0; private set
    @Volatile var writesPerSec = 0; private set
    @Volatile var lastError: String? = null; private set
    @Volatile var mtu = 23; private set
    @Volatile var lidarNotifiesPerSec = 0; private set
    @Volatile var lidarBytesPerSec = 0; private set
    private var lidarNotifies = 0
    private var lidarBytes = 0
    // GATT allows one descriptor write at a time: the CCCDs are written one after another
    private val cccdQueue = java.util.ArrayDeque<BluetoothGattDescriptor>()

    private val main = Handler(Looper.getMainLooper())
    private val adapter = (ctx.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager).adapter
    private var gatt: BluetoothGatt? = null
    private var control: BluetoothGattCharacteristic? = null
    private var rearTest: BluetoothGattCharacteristic? = null
    // Rear ToF test command ("t0", "tx 20 S", ...) waiting to go out ahead of the next control frame
    private val pendingRearCmd = java.util.concurrent.atomic.AtomicReference<ByteArray?>(null)
    @Volatile private var writeBusySince = 0L
    // Newest frame that arrived while a write was in flight; sent as soon as the link frees up
    private val pending = java.util.concurrent.atomic.AtomicReference<ByteArray?>(null)
    private var writes = 0
    private var running = false

    private val scanCb = object : ScanCallback() {
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            if (state != State.SCANNING) return
            rssi = result.rssi
            stopScan()
            connect(result.device)
        }
        override fun onScanFailed(errorCode: Int) {
            lastError = "scan failed ($errorCode)"
            state = State.OFF
            retryLater()
        }
    }

    fun start() {
        running = true
        main.post { startScan() }
        main.post(object : Runnable {
            override fun run() {
                writesPerSec = writes; writes = 0
                lidarNotifiesPerSec = lidarNotifies; lidarNotifies = 0
                lidarBytesPerSec = lidarBytes; lidarBytes = 0
                if (running) main.postDelayed(this, 1000)
            }
        })
    }

    fun stop() {
        running = false
        main.removeCallbacksAndMessages(null)
        stopScan()
        gatt?.close(); gatt = null; control = null
        state = State.OFF
    }

    /**
     * Called from any thread at up to ~50 Hz. Frames arrive in Wi-Fi bursts: if a write is still in
     * flight, the frame is parked (replacing any older parked one) and sent from the write callback,
     * so the ESP32 always gets the newest command without a backlog.
     */
    fun write(frame: ByteArray) {
        if (state != State.READY) return
        val now = SystemClock.elapsedRealtime()
        if (writeBusySince != 0L && now - writeBusySince < 100) { pending.set(frame); return }
        val cmd = pendingRearCmd.getAndSet(null)
        if (cmd != null && rearTest != null) { pending.set(frame); send(cmd, rearTest); return }
        send(frame)
    }

    /** Rear ToF bench test (firmware rearTestCommand): sent between control frames. False without it. */
    fun writeRearTest(cmd: String): Boolean {
        if (state != State.READY || rearTest == null) return false
        pendingRearCmd.set(cmd.take(15).toByteArray())
        if (writeBusySince == 0L) sendPending()
        return true
    }

    private fun sendPending() {
        val cmd = pendingRearCmd.getAndSet(null)
        if (cmd != null && rearTest != null) { send(cmd, rearTest); return }
        val f = pending.getAndSet(null) ?: return
        send(f)
    }

    @Synchronized
    private fun send(frame: ByteArray, target: BluetoothGattCharacteristic? = control) {
        val g = gatt ?: return
        val c = target ?: return
        writeBusySince = SystemClock.elapsedRealtime()
        val ok = if (Build.VERSION.SDK_INT >= 33) {
            g.writeCharacteristic(c, frame, BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE) == BluetoothGatt.GATT_SUCCESS
        } else {
            @Suppress("DEPRECATION")
            c.writeType = BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE
            @Suppress("DEPRECATION")
            c.value = frame
            @Suppress("DEPRECATION")
            g.writeCharacteristic(c)
        }
        if (ok) writes++ else writeBusySince = 0L
    }

    private fun startScan() {
        if (!running) return
        if (adapter == null || !adapter.isEnabled) {
            lastError = "Bluetooth is off"; state = State.OFF; retryLater(); return
        }
        state = State.SCANNING
        val filters = listOf(
            ScanFilter.Builder().setServiceUuid(ParcelUuid(SERVICE)).build(),
            ScanFilter.Builder().setDeviceName(NAME).build(),
        )
        val settings = ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build()
        runCatching { adapter.bluetoothLeScanner.startScan(filters, settings, scanCb) }
            .onFailure { lastError = it.message; state = State.OFF; retryLater() }
    }

    private fun stopScan() {
        runCatching { adapter?.bluetoothLeScanner?.stopScan(scanCb) }
    }

    private fun retryLater() { if (running) main.postDelayed({ if (state == State.OFF) startScan() }, 2000) }

    private fun connect(dev: BluetoothDevice) {
        state = State.CONNECTING
        deviceName = dev.name ?: dev.address
        gatt = dev.connectGatt(ctx, false, gattCb, BluetoothDevice.TRANSPORT_LE)
    }

    private val gattCb = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                onConnected()
                g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH) // ~7.5 ms interval
                // Large packets first (the lidar stream needs 213-byte notifications), then services
                mtu = 23
                if (!g.requestMtu(247)) g.discoverServices()
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                Log.i(TAG, "disconnected ($status)")
                g.close()
                main.post {
                    if (gatt === g) { gatt = null; control = null }
                    state = State.OFF
                    retryLater()
                }
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, newMtu: Int, status: Int) {
            if (status == BluetoothGatt.GATT_SUCCESS) mtu = newMtu
            Log.i(TAG, "MTU $newMtu (status $status)")
            g.discoverServices()
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            val svc = g.getService(SERVICE)
            val ctl = svc?.getCharacteristic(CONTROL)
            val tel = svc?.getCharacteristic(TELEMETRY)
            if (ctl == null || tel == null) { lastError = "service not found"; g.disconnect(); return }
            control = ctl
            cccdQueue.clear()
            g.setCharacteristicNotification(tel, true)
            tel.getDescriptor(CCCD)?.let { cccdQueue.add(it) }
            // Lidar only with room for a whole batch per notification (older firmware has no lidar characteristic)
            val lid = svc.getCharacteristic(LIDAR)
            if (lid != null && mtu - 3 >= LIDAR_NOTIFY_BYTES) {
                g.setCharacteristicNotification(lid, true)
                lid.getDescriptor(CCCD)?.let { cccdQueue.add(it) }
            } else if (lid != null) {
                lastError = "MTU $mtu too small for the lidar stream"
            }
            val tof8 = svc.getCharacteristic(TOF8)
            if (tof8 != null && mtu - 3 >= 202) {
                g.setCharacteristicNotification(tof8, true)
                tof8.getDescriptor(CCCD)?.let { cccdQueue.add(it) }
            }
            rearTest = svc.getCharacteristic(REAR_TEST)?.also { rt ->
                if (mtu - 3 >= 4 + 8 * 10) {
                    g.setCharacteristicNotification(rt, true)
                    rt.getDescriptor(CCCD)?.let { cccdQueue.add(it) }
                }
            }
            writeNextCccd(g)
            state = State.READY
            if (lid == null || mtu - 3 >= LIDAR_NOTIFY_BYTES) lastError = null
            Log.i(TAG, "ready: $deviceName, MTU $mtu, lidar ${lid != null}")
        }

        override fun onCharacteristicWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, status: Int) {
            writeBusySince = 0L
            sendPending()
        }

        override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, status: Int) {
            writeBusySince = 0L
            writeNextCccd(g)
        }

        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray) {
            when (c.uuid) {
                TELEMETRY -> onTelemetry(value)
                TOF8 -> onTof8(value)
                REAR_TEST -> onRearTest(value)
                LIDAR -> { lidarNotifies++; lidarBytes += value.size; onLidar(value) }
            }
        }

        @Deprecated("Deprecated in Java")
        @Suppress("DEPRECATION")
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic) {
            if (Build.VERSION.SDK_INT >= 33) return
            val v = c.value ?: return
            when (c.uuid) {
                TELEMETRY -> onTelemetry(v)
                TOF8 -> onTof8(v)
                REAR_TEST -> onRearTest(v)
                LIDAR -> { lidarNotifies++; lidarBytes += v.size; onLidar(v) }
            }
        }
    }

    private fun writeNextCccd(g: BluetoothGatt) {
        val d = cccdQueue.poll() ?: return
        writeBusySince = SystemClock.elapsedRealtime() // control frames wait for the descriptor write
        if (Build.VERSION.SDK_INT >= 33) {
            g.writeDescriptor(d, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)
        } else {
            @Suppress("DEPRECATION") d.value = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
            @Suppress("DEPRECATION") g.writeDescriptor(d)
        }
    }

    companion object {
        const val TAG = "BleLink"
        const val LIDAR_NOTIFY_BYTES = 3 + 5 * 42
        const val NAME = "SCX30-XIAO-C6"
        // Must match public/js/protocol.js and the firmware
        val SERVICE: UUID = UUID.fromString("4fafc201-1fb5-459e-8fcc-c5c9c331914b")
        val CONTROL: UUID = UUID.fromString("beb5483e-36e1-4688-b7f5-ea07361b26a8")
        val TELEMETRY: UUID = UUID.fromString("d8de624e-140f-4a22-8594-e2216b84a5f2")
        val LIDAR: UUID = UUID.fromString("6e1d5f0a-3c7b-4a8e-9f21-d500a1b2c3d4")
        val TOF8: UUID = UUID.fromString("c7d42a10-53a5-4b78-9a6b-0808a1b2c3d4")
        val REAR_TEST: UUID = UUID.fromString("a7e1c0de-52a5-4e7a-9b1c-7ea2a1b2c3d4")
        val CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")

        private val STATE_NAMES = mapOf(0 to "ARMING", 1 to "DISARMED", 2 to "READY", 3 to "FAILSAFE")

        /** T8 v1: canonical top-left first, millimetres and ST per-zone status. */
        fun decodeTof8(b: ByteArray): org.json.JSONObject? {
            if (b.size != 202 || b[0] != 0x54.toByte() || b[1] != 0x38.toByte() || b[2] != 1.toByte()) return null
            fun u8(i: Int) = b[i].toInt() and 0xFF
            val t = (0..3).fold(0L) { v, i -> v or (u8(4 + i).toLong() shl (8 * i)) }
            return org.json.JSONObject().put("seq", u8(3)).put("xiaoMs", t)
                .put("fovDeg", (u8(8) or (u8(9) shl 8)) / 100.0)
                .put("distancesMm", org.json.JSONArray((0..63).map { u8(10 + it * 2) or (u8(11 + it * 2) shl 8) }))
                .put("status", org.json.JSONArray((0..63).map { u8(138 + it) }))
        }

        /** Same fields as decodeTelemetryPacket() in protocol.js, as JSON. Null if the frame is bad. */
        fun decodeTelemetry(b: ByteArray): String? {
            if (b.size != 8 && b.size !in 11..20) return null
            if (b[0] != 0x5A.toByte()) return null
            var crc = 0
            for (i in 0 until 7) crc = crc xor (b[i].toInt() and 0xFF)
            if (crc != (b[7].toInt() and 0xFF)) return null
            fun u8(i: Int) = b[i].toInt() and 0xFF
            val st = u8(1)
            val ext = b.size >= 11
            return """{"stateCode":$st,"state":"${STATE_NAMES[st] ?: "UNKNOWN"}","escPwmUs":${u8(2) or (u8(3) shl 8)},""" +
                """"servoPwmUs":${u8(4) or (u8(5) shl 8)},"rxHz":${u8(6)},"leftCm":${if (ext) u8(8) else 255},""" +
                """"rightCm":${if (ext) u8(9) else 255},"rearCm":${if (ext) u8(10) else 255},""" +
                """"frontCm":${if (b.size >= 12) u8(11) else 255}""" +
                (if (b.size >= 14) ""","failsafeTrips":${u8(12)},"maxGapMs":${u8(13) * 10}""" else "") +
                (if (b.size >= 18) ""","xiaoMs":${u8(14).toLong() or (u8(15).toLong() shl 8) or (u8(16).toLong() shl 16) or (u8(17).toLong() shl 24)}""" else "") + "}"
        }

        /** Same check as decodeControlPacket(): magic 0xA5 and XOR CRC. */
        fun validControl(b: ByteArray): Boolean {
            if (b.size != 8 || b[0] != 0xA5.toByte()) return false
            var crc = 0
            for (i in 0 until 7) crc = crc xor (b[i].toInt() and 0xFF)
            return crc == (b[7].toInt() and 0xFF)
        }
    }
}
