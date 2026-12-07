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
class Hub(private val onControl: (ByteArray, String, Long, ControlPacer.Plan?) -> Unit) {
    /** Sees brain_state from the brain and drive intents from operators (status ring guidance). */
    @Volatile var onWatch: ((String, JSONObject) -> Unit)? = null
    /** Where the AI face should look, from the latest brain state (agent-body.js): bearings from the truck's heading. */
    @Volatile var faceHint: String? = null
    /** Rear ToF command (bench test or the trailer's rear-reflex switch) to the XIAO; false if it couldn't go. */
    @Volatile var onRearTestCmd: ((String) -> Boolean)? = null
    /** An operator acknowledges a rollover (safety course taken); true if it counted. */
    @Volatile var onRolloverAck: (() -> Boolean)? = null
    @Volatile var onRolloverOverride: (() -> Unit)? = null
    /** Wi-Fi networks for the phone (TruckWifi): (type, request, from the truck's own Wi-Fi) → reply. */
    @Volatile var onWifi: ((String, JSONObject, Boolean) -> JSONObject)? = null
    /** Raw sensor log of a run (RunRecorder): sees what goes out, started / ended by operators. */
    @Volatile var recorder: RunRecorder? = null


    /** Control packets dropped for arriving too late (status: "staleControl"). */
    @Volatile var staleControl = 0

    enum class Role { OPERATOR, BRAIN, FACE }

    /** One connected client with its own sender thread so a slow link never blocks the camera. */
    /** [remoteIp]: the peer's address for local WebSocket clients, null through the relay. */
    class Client(val role: Role, private val sendText: (String) -> Unit, private val sendBinary: (ByteArray) -> Unit, val remoteIp: String? = null) {
        private val exec = Executors.newSingleThreadExecutor()
        private val pending = Array(2) { AtomicReference<ByteArray?>(null) } // [camera frame, brain map]
        private val queued = AtomicInteger(0)
        @Volatile var closed = false
        /** Camera frames wanted: an operator can turn them off ({type:'video', on:false}), e.g. an AI agent via the relay that only needs a picture now and then. */
        @Volatile var video = true
        @Volatile var lidar = false // an operator page that asked for the raw lidar even while the brain runs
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

    /** Someone takes camera frames (the face screen never does): otherwise the camera needn't encode any. */
    fun wantsVideo() = clients.any { !it.closed && it.role != Role.FACE && it.video }

    /** Text from a WebSocket client. */
    fun onClientText(from: Client, text: String) {
        val obj = runCatching { JSONObject(text) }.getOrNull() ?: return
        val type = obj.optString("type")
        // Calls and the AI's face (agent_*): between one operator and the truck screen
        if (type.startsWith("call_") || type.startsWith("agent_")) { routeCall(from, obj); return }
        // Run log: an operator starts / ends a recording, or deletes an old one
        if (from.role == Role.OPERATOR && (type == "run_start" || type == "run_stop" || type == "run_delete" || type == "run_list")) {
            val rec = recorder ?: return
            Thread {
                val reply = JSONObject().put("type", "run_state")
                when (type) {
                    "run_start" -> reply.put("started", rec.start())
                    "run_stop" -> reply.put("stopped", rec.stop())
                    "run_delete" -> reply.put("deleted", rec.delete(obj.optString("name")))
                    else -> {}
                }
                reply.put("recording", rec.recordingJson() ?: JSONObject.NULL).put("runs", rec.list())
                broadcast(reply.toString())
            }.start()
            return
        }
        if (from.role == Role.OPERATOR && type == "lidar_sub") { from.lidar = obj.optBoolean("on", true); return }
        // The brain asks for frames only while camera visual odometry is on
        if ((from.role == Role.OPERATOR || from.role == Role.BRAIN) && type == "video") { from.video = obj.optBoolean("on", true); return }
        // Wi-Fi networks: answered to the asking operator only (never broadcast or recorded: passwords)
        if (from.role == Role.OPERATOR && (type == "wifi_list" || type == "wifi_add" || type == "wifi_remove")) {
            val h = onWifi ?: return
            val direct = DirectHotspot.isDirectClient(from.remoteIp)
            Thread { runCatching { from.text(h(type, obj, direct).toString()) }.onFailure { Log.w(TAG, "wifi", it) } }.start()
            return
        }
        if (from.role == Role.BRAIN && type == "brain_state") recorder?.text(text)
        // Honk: an operator's goose honk, played by the truck screen (face.html) on the loudspeaker
        if (type == "rollover_ack" && from.role == Role.OPERATOR) {
            val ok = runCatching { onRolloverAck?.invoke() }.getOrNull() == true
            from.text(JSONObject().put("type", "rollover_ack_result").put("ok", ok).toString())
            return
        }
        if (type == "rollover_override" && from.role == Role.OPERATOR) {
            runCatching { onRolloverOverride?.invoke() }
            from.text(JSONObject().put("type", "rollover_ack_result").put("ok", true).toString())
            // falls through: the brain (role=brain) also gets it and starts a fresh map
        }
        // Rear ToF commands: the bench test (trailertof.html, an operator) and the trailer's rear-reflex
        // switch (the brain). The command goes to the XIAO; test readings come back as rear_test
        if (type == "rear_test_cmd" && (from.role == Role.OPERATOR || from.role == Role.BRAIN)) {
            val ok = runCatching { onRearTestCmd?.invoke(obj.optString("cmd")) }.getOrNull() == true
            from.text(JSONObject().put("type", "rear_test_ack").put("cmd", obj.optString("cmd")).put("ok", ok).toString())
            return
        }
        if (type == "honk") { if (from.role == Role.OPERATOR) clients.forEach { if (it.role == Role.FACE) it.text(text) }; return }
        if (type == "brain_state" && from.role == Role.BRAIN) runCatching { faceHint = gazeHint(obj.optJSONObject("data")) }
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
            val packet = ByteArray(8) { arr.optInt(it).toByte() }
            recorder?.control(packet, from.role.name.lowercase())
            onControl(packet, from.role.name.lowercase(), t, if (from.role == Role.BRAIN) planOf(obj) else null)
        }
        when (from.role) {
            // Operators' commands (goals, joystick, settings) also reach the brain
            Role.OPERATOR -> clients.forEach { if (it.role == Role.BRAIN) it.text(text) }
            // The brain's map / pose / path updates go to every operator
            Role.BRAIN -> if (type != "control") clients.forEach { if (it.role == Role.OPERATOR) it.text(text) }
            Role.FACE -> {}
        }
    }

    /** The brain's next commands (short-plan.js), each a valid, non-E-STOP frame; null if any isn't. */
    private fun planOf(obj: JSONObject): ControlPacer.Plan? {
        val arr = obj.optJSONArray("plan") ?: return null
        val step = obj.optLong("planStepMs", 0L)
        if (arr.length() !in 1..20 || step !in 20L..100L) return null
        val frames = ArrayList<ByteArray>(arr.length())
        for (k in 0 until arr.length()) {
            val a = arr.optJSONArray(k) ?: return null
            if (a.length() != 8) return null
            val f = ByteArray(8) { a.optInt(it).toByte() }
            if (!BleLink.validControl(f) || ControlPacer.isEstop(f)) return null
            frames.add(f)
        }
        return ControlPacer.Plan(frames, step)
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
                if (face == null) { from.text(JSONObject().put("type", if (msg.optString("type").startsWith("agent_")) "agent_unavailable" else "call_unavailable").toString()); return }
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
    fun broadcast(text: String, droppable: Boolean = false, faceToo: Boolean = false) {
        recorder?.text(text)
        clients.forEach { if (faceToo || it.role != Role.FACE) it.text(text, droppable) }
    }
    /** Lidar revolutions: to the brain; to operators only while no brain maps (they then map for themselves). */
    fun broadcastLidar(text: String) {
        recorder?.text(text)
        val brainUp = clients.any { it.role == Role.BRAIN && !it.closed }
        clients.forEach { if (it.role == Role.BRAIN || (it.role == Role.OPERATOR && (!brainUp || it.lidar))) it.text(text, droppable = true) }
    }
    fun broadcastVideo(jpeg: ByteArray, sensorNs: Long = 0L) {
        recorder?.frame(jpeg, sensorNs)
        val stamped = FrameStamp.encode(jpeg, sensorNs, ClockSync.nowMs(), System.currentTimeMillis().toDouble(), frameSeq.incrementAndGet())
        clients.forEach { if (it.role != Role.FACE && it.video) it.binary(SLOT_VIDEO, stamped) }
    }

    /** Binary from the brain (its map) goes to operators. */
    fun onClientBinary(from: Client, bytes: ByteArray) {
        if (from.role == Role.BRAIN) clients.forEach { if (it.role == Role.OPERATOR) it.binary(SLOT_MAP, bytes) }
    }

    fun prune() = clients.removeIf { c -> c.closed.also { if (it) c.shutdown() } }

    /** {v, auto, next:[bearing, dist], goal, people:[[b, d]...], follow}: bearings in radians, + to the left. */
    private fun gazeHint(d: JSONObject?): String? {
        val pose = d?.optJSONObject("pose") ?: return null
        val x = pose.optDouble("x", 0.0); val y = pose.optDouble("y", 0.0); val th = pose.optDouble("theta", 0.0)
        fun rel(px: Double, py: Double): org.json.JSONArray {
            var b = Math.atan2(py - y, px - x) - th
            while (b > Math.PI) b -= 2 * Math.PI
            while (b < -Math.PI) b += 2 * Math.PI
            return org.json.JSONArray().put(Math.round(b * 1000) / 1000.0).put(Math.round(Math.hypot(px - x, py - y) * 100) / 100.0)
        }
        val out = JSONObject().put("v", pose.optDouble("v", 0.0)).put("auto", d.optBoolean("autonomyActive"))
        // The next point of the planned path that is a little way off (the first ones are underfoot)
        d.optJSONArray("plannedPath")?.let { path ->
            for (i in 0 until minOf(path.length(), 12)) {
                val p = path.optJSONObject(i) ?: continue
                if (Math.hypot(p.optDouble("x") - x, p.optDouble("y") - y) > 0.25) { out.put("next", rel(p.optDouble("x"), p.optDouble("y"))); break }
            }
        }
        d.optJSONObject("goal")?.let { out.put("goal", rel(it.optDouble("x"), it.optDouble("y"))) }
        val people = org.json.JSONArray()
        d.optJSONArray("people")?.let { ps ->
            (0 until ps.length()).mapNotNull { ps.optJSONArray(it) }.map { rel(it.optDouble(0), it.optDouble(1)) }
                .sortedBy { it.optDouble(1) }.take(5).forEach { people.put(it) }
        }
        out.put("people", people)
        d.optJSONObject("follow")?.takeIf { it.optBoolean("active") }?.optJSONObject("person")?.let { out.put("follow", rel(it.optDouble("x"), it.optDouble("y"))) }
        return out.toString()
    }

    companion object {
        private val frameSeq = AtomicInteger(0)
        const val TAG = "Hub"
        const val STALE_CONTROL_MS = 1500L
        const val SLOT_VIDEO = 0
        const val SLOT_MAP = 1
    }
}
