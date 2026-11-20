package com.teleplisence.truck

import kotlin.math.PI
import kotlin.math.tanh

/**
 * The truck screen's picture as a mass hung on springs inside the screen. The phone's IMU is in
 * the screen itself, so its accelerometer is exactly what the picture's frame feels: in the
 * screen's frame the picture obeys  r'' = −f − k·r − c·r'  (f = specific force, gravity
 * included, so on a slope it sags downhill), and a rotational spring lags yaw the same way.
 * Motion out of the screen becomes a small zoom (the picture moving toward or away from you).
 *
 * The driver also tries to sit upright: on a slope (the in-plane gravity, learned slowly and
 * only while the truck isn't accelerating) the picture leans a little toward the high side and
 * holds there, while bumps and jolts still knock it about as above.
 *
 * Everything is in the vehicle frame (x forward = screen up, y left = screen left, z up = out of
 * the screen) and in metres / radians; [StrengthLevel] scales it to the screen.
 */
class Sway {
    enum class StrengthLevel(val label: String, val gain: Double) {
        OFF("off", 0.0), GENTLE("gentle", 0.3), NORMAL("normal", 0.6), LIVELY("lively", 1.0)
    }

    // Linear spring: ~2.5 Hz, lightly damped (a bounce or two, like a seat)
    private val k = (2 * PI * 2.5).let { it * it }
    private val c = 2 * 0.25 * Math.sqrt(k)
    // Rotational spring: ~2 Hz
    private val kr = (2 * PI * 2.0).let { it * it }
    private val cr = 2 * 0.25 * Math.sqrt(kr)

    /** Displacement (m) and velocity of the picture relative to the screen: x, y, z. */
    private val r = DoubleArray(3)
    private val v = DoubleArray(3)
    /** Relative yaw (rad, CCW) and the picture's absolute yaw rate. */
    private var th = 0.0
    private var u = 0.0
    /** Slow average of the in-plane force, taken off so a long slope doesn't pin the picture. */
    private val slow = DoubleArray(2)

    /**
     * Advance by dt with the latest vehicle-frame specific force (m/s², z includes +1 g) and yaw
     * rate (rad/s). A null sample (IMU stale) lets the springs settle.
     */
    fun step(dt0: Double, f: DoubleArray?, yawRate: Double) {
        var left = dt0.coerceIn(0.0, 0.1)
        val fx: Double; val fy: Double; val fz: Double
        if (f != null) {
            // Only while the truck isn't accelerating (total ≈ 1 g) is the in-plane force the slope
            val calm = kotlin.math.abs(Math.sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) - G) < 0.6
            if (calm) {
                val a = (dt0 / SLOPE_TAU_S).coerceAtMost(1.0)
                slow[0] += a * (f[0] - slow[0]); slow[1] += a * (f[1] - slow[1])
            }
            // Jolts: the force minus the slope. Upright: a steady push toward the high side (the
            // in-plane gravity reading points uphill), so the picture settles at UPRIGHT·slope/k
            fx = f[0] - slow[0] * (1 + UPRIGHT); fy = f[1] - slow[1] * (1 + UPRIGHT); fz = f[2] - G
        } else { fx = 0.0; fy = 0.0; fz = 0.0 }
        val w = if (f != null) yawRate else 0.0
        val fin = doubleArrayOf(fx, fy, fz)
        while (left > 1e-6) {
            val h = minOf(left, 0.004)
            for (i in 0..2) { v[i] += h * (-fin[i] - k * r[i] - c * v[i]); r[i] += h * v[i] }
            u += h * (-kr * th - cr * (u - w))
            th += h * (u - w)
            left -= h
        }
    }

    /** Screen offsets: px right, px down, clockwise degrees and a zoom factor (1 = none). */
    data class Pose(val dxPx: Float, val dyPx: Float, val rotDeg: Float, val zoom: Float)

    /**
     * [pxPerM]: the screen's real pixel density, so "normal" is a fraction of true scale.
     * [limitPx]: soft limit on the slide (well past the overscan: black edges may show on big hits).
     */
    fun pose(level: StrengthLevel, pxPerM: Double, limitPx: Double): Pose {
        if (level == StrengthLevel.OFF) return Pose(0f, 0f, 0f, 1f)
        val g = level.gain
        fun soft(x: Double, lim: Double) = lim * tanh(x / lim)
        val lim = limitPx
        val dx = soft(-r[1] * pxPerM * g, lim)        // vehicle left → screen left
        val dy = soft(-r[0] * pxPerM * g, lim)        // vehicle forward → screen up
        val rot = soft(-Math.toDegrees(th) * g / 0.3, 8.0) // CCW yaw → anticlockwise on screen
        val zoom = 1 + soft(r[2] / VIEW_DIST_M * g / 0.3, 0.10)
        return Pose(dx.toFloat(), dy.toFloat(), rot.toFloat(), zoom.toFloat())
    }

    fun reset() { r.fill(0.0); v.fill(0.0); th = 0.0; u = 0.0 }

    companion object {
        const val G = 9.81
        const val SLOPE_TAU_S = 0.35  // s: how quickly the driver notices a slope (a person reacts in ~0.3 s)
        const val UPRIGHT = 0.35     // how hard the driver leans against a slope
        const val VIEW_DIST_M = 0.4  // someone looking down at the truck
        const val OVERSCAN = 1.08f   // picture enlarged so small sways never show an edge
        const val LIMIT_FRACTION = 0.3 // biggest slide, as a fraction of the picture's short side
    }
}
