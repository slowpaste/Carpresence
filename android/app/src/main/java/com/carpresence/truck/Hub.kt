package com.carpresence.truck

import android.util.Log
import org.json.JSONObject
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicReference

/**
 * Message hub between the phone's hardware (BLE link, camera, IMU) and WebSocket clients.
 *
 * Roles (same wire format as server.py, so the cockpit works unchanged):
 *   operator – a remote cockpit (index.html). Sends `control`; receives imu / ble_telemetry / video.
 *   brain    – the on-phone SLAM + navigation page (brain.html). Receives everything operators
 *              send plus all sensor data; its messages go to operators, its `control` goes to BLE.
 *
 * Video is sent as binary WebSocket frames holding one JPEG each.
 */
class Hub(private val onControl: (ByteArray, String) -> Unit) {

    enum class Role { OPERATOR, BRAIN }

    /** One connected client with its own sender thread so a slow link never blocks the camera. */
    class Client(val role: Role, private val sendText: (String) -> Unit, private val sendBinary: (ByteArray) -> Unit) {
        private val exec = Executors.newSingleThreadExecutor()
        private val pending = Array(2) { AtomicReference<ByteArray?>(null) } // [camera frame, brain map]
        private val queued = AtomicInteger(0)
        @Volatile var closed = false

        fun text(msg: String, droppable: Boolean = false) {
            if (closed) return
            if (droppable && queued.get() > 40) return // link is backed up: drop IMU, never control/status
            queued.incrementAndGet()
            exec.execute {
                queued.decrementAndGet()
                if (!closed) runCatching { sendText(msg) }.onFailure { closed = true }
            }
        }

        /** Latest-only per slot: if the previous one has not gone out yet, it is replaced. */
        fun binary(slot: Int, bytes: ByteArray) {
            if (closed) return
            if (pending[slot].getAndSet(bytes) != null) return
            exec.execute {
                val f = pending[slot].getAndSet(null) ?: return@execute
                if (!closed) runCatching { sendBinary(f) }.onFailure { closed = true }
            }
        }

        fun shutdown() { closed = true; exec.shutdownNow() }
    }

    private val clients = ConcurrentHashMap.newKeySet<Client>()

    fun add(c: Client) { clients.add(c); Log.i(TAG, "+${c.role} (${count(c.role)})") }
    fun remove(c: Client) { clients.remove(c); c.shutdown(); Log.i(TAG, "-${c.role} (${count(c.role)})") }
    fun count(role: Role) = clients.count { it.role == role && !it.closed }
    fun hasSubscribers() = clients.any { !it.closed }

    /** Text from a WebSocket client. */
    fun onClientText(from: Client, text: String) {
        val type = runCatching { JSONObject(text).optString("type") }.getOrNull() ?: return
        if (type == "control") {
            val arr = JSONObject(text).optJSONArray("packet") ?: return
            if (arr.length() != 8) return
            onControl(ByteArray(8) { arr.optInt(it).toByte() }, from.role.name.lowercase())
        }
        when (from.role) {
            // Operators' commands (goals, joystick, settings) also reach the brain
            Role.OPERATOR -> clients.forEach { if (it.role == Role.BRAIN) it.text(text) }
            // The brain's map / pose / path updates go to every operator
            Role.BRAIN -> if (type != "control") clients.forEach { if (it.role == Role.OPERATOR) it.text(text) }
        }
    }

    /** Sensor data from the phone itself, to everyone. */
    fun broadcast(text: String, droppable: Boolean = false) = clients.forEach { it.text(text, droppable) }
    fun broadcastVideo(jpeg: ByteArray) = clients.forEach { it.binary(SLOT_VIDEO, jpeg) }

    /** Binary from the brain (its map) goes to operators. */
    fun onClientBinary(from: Client, bytes: ByteArray) {
        if (from.role == Role.BRAIN) clients.forEach { if (it.role == Role.OPERATOR) it.binary(SLOT_MAP, bytes) }
    }

    fun prune() = clients.removeIf { c -> c.closed.also { if (it) c.shutdown() } }

    companion object {
        const val TAG = "Hub"
        const val SLOT_VIDEO = 0
        const val SLOT_MAP = 1
    }
}
