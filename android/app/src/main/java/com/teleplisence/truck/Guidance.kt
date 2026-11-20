package com.teleplisence.truck

import org.json.JSONObject
import kotlin.math.PI
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * Where the truck is being sent and steered, as directions in the body frame (rad, CCW from
 * straight ahead) for the status ring: the goal, the next stretch of the planned path, what the
 * operator asks for and what actually goes to the ESC and servo. All taken on the phone from
 * traffic it already routes (brain_state, drive intents, control frames).
 */
class Guidance {
    class Pointer(val phi: Double, val strength: Double, val ms: Long)

    @Volatile var goal: Pointer? = null; private set
    @Volatile var goalDistM = 0.0; private set
    @Volatile var path: Pointer? = null; private set
    @Volatile var input: Pointer? = null; private set
    @Volatile var output: Pointer? = null; private set
    @Volatile var goalReachedMs = 0L; private set
    private var wasReached = false

    /** brain_state from the brain (10 Hz). */
    fun onBrainState(obj: JSONObject) {
        val d = obj.optJSONObject("data") ?: return
        val now = System.currentTimeMillis()
        val pose = d.optJSONObject("pose") ?: return
        val px = pose.optDouble("x"); val py = pose.optDouble("y"); val th = pose.optDouble("theta")
        if (px.isNaN() || py.isNaN() || th.isNaN()) return
        fun bearing(x: Double, y: Double) = wrap(atan2(y - py, x - px) - th)

        val reached = d.optBoolean("goalReached")
        if (reached && !wasReached) goalReachedMs = now
        wasReached = reached
        val g = d.optJSONObject("goal")
        goal = if (g != null && !reached) {
            goalDistM = hypot(g.optDouble("x") - px, g.optDouble("y") - py)
            Pointer(bearing(g.optDouble("x"), g.optDouble("y")), 1.0, now)
        } else null

        // The path's next stretch: the first waypoint at least LOOK m away (else the last one)
        val p = d.optJSONArray("plannedPath")
        path = null
        if (p != null && p.length() > 0 && !reached) {
            var pick: JSONObject? = null
            for (k in 0 until p.length()) {
                val w = p.optJSONObject(k) ?: continue
                pick = w
                if (hypot(w.optDouble("x") - px, w.optDouble("y") - py) >= LOOK) break
            }
            pick?.let { path = Pointer(bearing(it.optDouble("x"), it.optDouble("y")), 1.0, now) }
        }
    }

    /** The operator's stick as an assisted-driving intent: {v (m/s), k (1/m), steering}. */
    fun onDriveIntent(obj: JSONObject) {
        val v = obj.optDouble("v"); val k = obj.optDouble("k")
        if (v.isNaN() || k.isNaN()) return
        val steer = obj.optDouble("steering").takeIf { !it.isNaN() } ?: steeringForCurvature(k)
        input = motion(steer, (v / FULL_SPEED).coerceIn(-1.0, 1.0))
    }

    /** A control frame on its way to the ESP32 (raw: also the operator's input; else the brain's). */
    fun onControlFrame(f: ByteArray, from: String) {
        if (f.size != 8) return
        fun i16(o: Int) = ((f[o].toInt() and 0xFF) or (f[o + 1].toInt() shl 8)).toShort().toInt()
        val estop = (f[6].toInt() and 0x04) != 0
        val p = if (estop) null else motion(i16(2) / 1000.0, i16(4) / 1000.0)
        output = p
        if (from == "operator") input = p
    }

    /**
     * Direction the truck moves for a steering (+ = right) and throttle (+ = forward) command:
     * forward follows the front wheels; reversing with the wheels turned right goes back and right.
     */
    private fun motion(steer: Double, throttle: Double): Pointer? {
        if (kotlin.math.abs(throttle) < 0.02 && kotlin.math.abs(steer) < 0.05) return null
        val wheel = steer * MAX_STEER_RAD
        val phi = if (throttle < 0) wrap(PI + wheel) else -wheel
        return Pointer(phi, kotlin.math.abs(throttle), System.currentTimeMillis())
    }

    private fun steeringForCurvature(k: Double) = (-atan(k * WHEELBASE) / MAX_STEER_RAD).coerceIn(-1.0, 1.0)

    companion object {
        const val LOOK = 0.30          // m ahead along the path
        const val MAX_STEER_RAD = 0.56 // navigation.js DEFAULT_VEHICLE
        const val WHEELBASE = 0.099    // m (SCX30, vehicle-spec.js)
        const val FULL_SPEED = 0.5     // m/s shown as full strength
        fun wrap(a: Double): Double { var x = a; while (x > PI) x -= 2 * PI; while (x < -PI) x += 2 * PI; return x }
    }
}
