package com.teleplisence.truck

import kotlin.math.PI
import kotlin.math.tanh

/**
 * The truck screen's picture as a heavy mass on soft springs inside the screen. The phone's IMU
 * is in the screen itself, so its (gravity-free) acceleration is exactly what the picture's
 * frame does. The picture is pulled toward the screen's centre by a soft spring (~0.6 Hz) and
 * slowed by damping against the *world* (like air), not against the phone:
 *     w' = −k·r − c·w        (w = the picture's own velocity)
 *     r' = w − v_phone       (r = where it is on the screen; v_phone = ∫a, slowly leaking)
 * So a shove leaves the picture behind, where the phone was (opposite to the push), and it then
 * eases back with only a small settle. (Damping against the phone instead drags the picture
 * along with it, and a stiff bouncy spring gets flung forward by the stop at the end of a push:
 * both looked like the picture followed the push.) Yaw works the same way with a rotational
 * spring, straight from the gyro; motion out of the screen becomes a small zoom.
 *
 * Vehicle frame throughout (x forward = screen up, y left = screen left, z up = out of the
 * screen), metres / radians; [StrengthLevel] scales it to the screen (1.0 = true scale).
 */
class Sway {
    enum class StrengthLevel(val label: String, val gain: Double) {
        OFF("off", 0.0), GENTLE("gentle", 0.3), NORMAL("normal", 0.6), LIVELY("lively", 1.0)
    }

    private val k = (2 * PI * 0.6).let { it * it }
    private val c = 2 * 1.4 * Math.sqrt(k)
    private val kr = (2 * PI * 0.6).let { it * it }
    private val cr = 2 * 1.4 * Math.sqrt(kr)

    /** The picture's offset on the screen (m), its own velocity, and the phone's (leaky) velocity: x, y, z. */
    private val r = DoubleArray(3)
    private val w = DoubleArray(3)
    private val vPhone = DoubleArray(3)
    /** Yaw of the picture relative to the screen (rad, CCW) and the picture's own yaw rate. */
    private var th = 0.0
    private var u = 0.0
    /** Slow average of the yaw rate: a steady turn fades out, so the picture straightens up. */
    private var yawSlow = 0.0

    /**
     * Advance by dt with the latest vehicle-frame linear acceleration (m/s², gravity removed)
     * and yaw rate (rad/s). A null sample (IMU stale) lets the springs settle.
     */
    fun step(dt0: Double, a: DoubleArray?, yawRate: Double) {
        var left = dt0.coerceIn(0.0, 0.1)
        val fin = DoubleArray(3) { i -> a?.get(i)?.let { if (kotlin.math.abs(it) < NOISE) 0.0 else it } ?: 0.0 }
        val yaw = if (a != null) yawRate else 0.0
        while (left > 1e-6) {
            val h = minOf(left, 0.004)
            for (i in 0..2) {
                vPhone[i] += h * (fin[i] - vPhone[i] / PHONE_V_TAU_S)
                w[i] += h * (-k * r[i] - c * w[i])
                r[i] += h * (w[i] - vPhone[i])
            }
            yawSlow += h * (yaw - yawSlow) / PHONE_V_TAU_S
            // In the frame that turns with the steady part of the turn, only its changes move the picture
            u += h * (-kr * th - cr * u)
            th += h * (u - (yaw - yawSlow))
            left -= h
        }
    }

    /** Screen offsets: px right, px down, clockwise degrees and a zoom factor (1 = none). */
    data class Pose(val dxPx: Float, val dyPx: Float, val rotDeg: Float, val zoom: Float)

    /**
     * [pxPerM]: the screen's real pixel density, so "lively" is true scale.
     * [limitPx]: soft limit on the slide (well past the overscan: black edges may show on big hits).
     */
    fun pose(level: StrengthLevel, pxPerM: Double, limitPx: Double): Pose {
        if (level == StrengthLevel.OFF) return Pose(0f, 0f, 0f, 1f)
        val g = level.gain
        fun soft(x: Double, lim: Double) = lim * tanh(x / lim)
        val dx = soft(-r[1] * pxPerM * g, limitPx)          // vehicle left → screen left
        val dy = soft(-r[0] * pxPerM * g, limitPx)          // vehicle forward → screen up
        val rot = soft(-Math.toDegrees(th) * g, 12.0)       // CCW yaw → anticlockwise on screen
        val zoom = 1 + soft(r[2] / VIEW_DIST_M * g, 0.10)
        return Pose(dx.toFloat(), dy.toFloat(), rot.toFloat(), zoom.toFloat())
    }

    fun reset() { r.fill(0.0); w.fill(0.0); vPhone.fill(0.0); th = 0.0; u = 0.0; yawSlow = 0.0 }

    companion object {
        const val PHONE_V_TAU_S = 1.5  // the integrated phone velocity leaks away (sensor bias would drift)
        const val NOISE = 0.08         // m/s²: sensor noise floor, so a still phone doesn't drift
        const val VIEW_DIST_M = 0.4    // someone looking down at the truck
        const val OVERSCAN = 1.08f     // picture enlarged so small sways never show an edge
        const val LIMIT_FRACTION = 0.3 // biggest slide, as a fraction of the picture's short side
    }
}
