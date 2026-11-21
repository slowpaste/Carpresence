package com.teleplisence.truck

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
class Hub(private val onControl: (ByteArray, String, Long) -> Unit) {
    /** Sees brain_state from the brain and drive intents from operators (status ring guidance). */
    @Volatile var onWatch: ((String, JSONObject) -> Unit)? = null
    /** An operator acknowledges a rollover (safety course taken); true if it counted. */
    @Volatile var onRolloverAck: (() -> Boolean)? = null


    /** Control packets dropped for arriving too late (status: "staleControl"). */
    @Volatile var staleControl = 0

    enum class Role { OPERATOR, BRAIN, FACE }

    /** One connected client with its own sender thread so a slow link never blocks the camera. */
    class Client(val role: Role, private val sendText: (String) -> Unit, private val sendBinary: (ByteArray) -> Unit) {
        private val exec = Executors.newSingleThreadExecutor()
        private val pending = Array(2) { AtomicReference<ByteArray?>(null) } // [camera frame, brain map]
        private val queued = AtomicInteger(0)
        @Volatile var closed = false
        val id = nextId.incrementAndGet()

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

        companion object { private val nextId = AtomicInteger(0) }
    }

    private val clients = ConcurrentHashMap.newKeySet<Client>()

    fun add(c: Client) { clients.add(c); Log.i(TAG, "+${c.role} (${count(c.role)})") }
    fun remove(c: Client) {
        if (!clients.remove(c)) return
        c.shutdown()
        Log.i(TAG, "-${c.role} (${count(c.role)})")
        // An operator leaving mid-call hangs up the truck screen
        if (c.role == Role.OPERATOR) clients.forEach { if (it.role == Role.FACE) it.text("{\"type\":\"call_end\",\"from\":${c.id}}") }
    }
    fun count(role: Role) = clients.count { it.role == role && !it.closed }
    fun hasSubscribers() = clients.any { !it.closed }

    /** Text from a WebSocket client. */
    fun onClientText(from: Client, text: String) {
        val obj = runCatching { JSONObject(text) }.getOrNull() ?: return
        val type = obj.optString("type")
        if (type.startsWith("call_")) { routeCall(from, obj); return }
        // Honk: an operator's goose honk, played by the truck screen (face.html) on the loudspeaker
        if (type == "rollover_ack" && from.role == Role.OPERATOR) {
            val ok = runCatching { onRolloverAck?.invoke() }.getOrNull() == true
            from.text(JSONObject().put("type", "rollover_ack_result").put("ok", ok).toString())
            return
        }
        if (type == "honk") { if (from.role == Role.OPERATOR) clients.forEach { if (it.role == Role.FACE) it.text(text) }; return }
        if ((type == "brain_state" && from.role == Role.BRAIN) || (type == "drive" && from.role == Role.OPERATOR)) {
            runCatching { onWatch?.invoke(type, obj) }
        }
        // Lag measurement: answer on the same link with the phone's clock (never forwarded)
        if (type == "ping") {
            from.text(JSONObject().put("type", "pong").put("id", obj.opt("id")).put("t", obj.opt("t"))
                .put("phone", System.currentTimeMillis()).toString())
            return
        }
        if (type == "control") {
            val arr = obj.optJSONArray("packet") ?: return
            if (arr.length() != 8) return
            // Only a packet that took absurdly long is dropped: on this Wi-Fi a late frame is still
            // the newest word on the stick, and ControlPacer rides gaps smoothly. (E-STOP always goes.)
            val t = obj.optLong("t", 0L)
            val ttl = obj.optLong("ttl", STALE_CONTROL_MS).coerceIn(STALE_CONTROL_MS, 2000L)
            val estop = (arr.optInt(6) and 0x04) != 0
            if (t > 0 && !estop && System.currentTimeMillis() - t > ttl) { staleControl++; return }
            onControl(ByteArray(8) { arr.optInt(it).toByte() }, from.role.name.lowercase(), t)
        }
        when (from.role) {
            // Operators' commands (goals, joystick, settings) also reach the brain
            Role.OPERATOR -> clients.forEach { if (it.role == Role.BRAIN) it.text(text) }
            // The brain's map / pose / path updates go to every operator
            Role.BRAIN -> if (type != "control") clients.forEach { if (it.role == Role.OPERATOR) it.text(text) }
            Role.FACE -> {}
        }
    }

    /**
     * Telepresence call signalling (WebRTC offer/answer/ICE) between one operator and the truck
     * screen (face.html): operator → face messages get a `from` id; face → operator go by `to`.
     */
    private fun routeCall(from: Client, msg: JSONObject) {
        when (from.role) {
            Role.OPERATOR -> {
                // One truck screen answers: the newest (if a stale extra page is still connected, it
                // must not answer too, or the operator gets two answers to one offer)
                val face = clients.filter { it.role == Role.FACE && !it.closed }.maxByOrNull { it.id }
                if (face == null) { from.text("{\"type\":\"call_unavailable\"}"); return }
                face.text(msg.put("from", from.id).toString())
            }
            Role.FACE -> {
                val to = msg.optInt("to", -1)
                val out = msg.toString()
                clients.forEach { if (it.role == Role.OPERATOR && (to < 0 || it.id == to)) it.text(out) }
            }
            Role.BRAIN -> {}
        }
    }

    /** Sensor data from the phone itself, to operators and the brain (status also to the screen). */
    fun broadcast(text: String, droppable: Boolean = false, faceToo: Boolean = false) =
        clients.forEach { if (faceToo || it.role != Role.FACE) it.text(text, droppable) }
    /** Lidar revolutions: to the brain; to operators only while no brain maps (they then map for themselves). */
    fun broadcastLidar(text: String) {
        val brainUp = clients.any { it.role == Role.BRAIN && !it.closed }
        clients.forEach { if (it.role == Role.BRAIN || (!brainUp && it.role == Role.OPERATOR)) it.text(text, droppable = true) }
    }
    fun broadcastVideo(jpeg: ByteArray) = clients.forEach { if (it.role != Role.FACE) it.binary(SLOT_VIDEO, jpeg) }

    /** Binary from the brain (its map) goes to operators. */
    fun onClientBinary(from: Client, bytes: ByteArray) {
        if (from.role == Role.BRAIN) clients.forEach { if (it.role == Role.OPERATOR) it.binary(SLOT_MAP, bytes) }
    }

    fun prune() = clients.removeIf { c -> c.closed.also { if (it) c.shutdown() } }

    companion object {
        const val TAG = "Hub"
        const val STALE_CONTROL_MS = 1500L
        const val SLOT_VIDEO = 0
        const val SLOT_MAP = 1
    }
}
