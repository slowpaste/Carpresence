package com.teleplisence.truck

import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tanh

/**
 * The truck screen's picture moves like a seated driver's head, driven by the phone's IMU (which
 * sits in the screen, on the roof, so it feels exactly what the cabin does).
 *
 * The torso is a pendulum standing on the hips (head [L] above them), for each of the two
 * horizontal directions (sideways, fore-aft). Per unit of the head's mass and lever:
 *
 *   ψ'' = −K·(ψ − θ) − C·(ψ' − θ')      seat and spine: a soft, damped pull toward the cabin
 *         + (g/L)·sin ψ                  gravity: a leaning torso is pulled further over
 *         − (a/L)·cos ψ                  the hips accelerated with the cabin: the head lags
 *         − U·ψ_seen − Cu·ψ'             the driver's muscles hold it upright in the world,
 *                                        reacting to how it has looked over the last ~0.25 s
 *
 * ψ = the torso's lean from vertical, θ = the cabin's (from the gyro, kept honest by gravity
 * while the truck isn't accelerating), a = the cabin's acceleration without gravity. The picture
 * shows the head relative to the cabin: L·sin(ψ − θ).
 *
 * So the head's inertia dominates quick events: the cabin rolls under it on a bump (the head
 * ends up on the high side) and a jolt throws it the other way; then the seat pulls it along
 * and the muscles straighten it, leaving it a little toward the high side on a steady slope.
 * Gravity only wins slowly. Twisting (yaw) and bouncing (zoom) are simple springs.
 *
 * Vehicle frame (x forward = screen up, y left = screen left, z up = out of the screen).
 */
class Sway {
    enum class StrengthLevel(val label: String, val gain: Double) {
        OFF("off", 0.0), GENTLE("gentle", 0.3), NORMAL("normal", 0.6), LIVELY("lively", 1.0)
    }

    // Torso: ~1.5 Hz on the seat, well damped (tuned so a bump snaps and settles, never wobbles)
    private val wn2 = (2 * PI * 1.5).let { it * it }
    private val U = 45.0                 // muscles: hold upright (beats gravity's g/L ≈ 16)
    private val K = wn2 + G / L - U      // seat/spine stiffness, so the whole is ~1.5 Hz
    private val C = 9.0                  // seat/spine damping
    private val Cu = 7.0                 // muscles' damping
    // Twist and bounce: plain springs
    private val kr = (2 * PI * 2.0).let { it * it }
    private val cr = 2 * 0.3 * sqrt(kr)
    private val kz = (2 * PI * 2.5).let { it * it }
    private val cz = 2 * 0.35 * sqrt(kz)

    /** Per horizontal axis (0 = fore-aft, 1 = sideways): cabin lean θ, torso lean ψ and its rate, what the driver sees. */
    private val th = DoubleArray(2)
    private val psi = DoubleArray(2)
    private val om = DoubleArray(2)
    private val seen = DoubleArray(2)
    private var tiltKnown = false
    /** Bounce (m) and its rate; twist of the head against the cabin (rad, CCW) and the head's own yaw rate. */
    private var z = 0.0; private var vz = 0.0
    private var yawRel = 0.0; private var yawHead = 0.0

    /**
     * Advance by dt with the latest vehicle-frame accelerometer reading [f] (m/s², gravity
     * included) and gyro [gyro] (rad/s). Nulls (IMU stale) let everything settle.
     */
    fun step(dt0: Double, f: DoubleArray?, gyro: DoubleArray?) {
        var left = dt0.coerceIn(0.0, 0.1)
        if (f == null || gyro == null) {
            // Nothing to go on: the cabin is assumed still at its last lean
            while (left > 1e-6) { val h = minOf(left, 0.004); integrate(h, doubleArrayOf(0.0, 0.0), doubleArrayOf(0.0, 0.0), 0.0, 0.0); left -= h }
            return
        }
        // Cabin lean rates: pitch (gyro y) tips the top forward (+x); roll (gyro x) tips it to −y
        val rate = doubleArrayOf(gyro[1], -gyro[0])
        // Lean from gravity: the reading points "up", so it leans away from the way the top tips
        val acc = doubleArrayOf(atan2(-f[0], f[2]), atan2(-f[1], f[2]))
        val calm = Math.abs(sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) - G) < 0.6
        if (!tiltKnown) { th[0] = acc[0]; th[1] = acc[1]; psi.fill(0.0); seen.fill(0.0); tiltKnown = true }
        while (left > 1e-6) {
            val h = minOf(left, 0.004)
            for (i in 0..1) {
                th[i] += h * rate[i]
                if (calm) th[i] += h * (acc[i] - th[i]) / TILT_TAU_S
            }
            // The cabin's own acceleration: the reading minus gravity at this lean
            val aLin = doubleArrayOf(f[0] + G * sin(th[0]), f[1] + G * sin(th[1]))
            val aZ = f[2] - G * cos(th[0]) * cos(th[1])
            integrate(h, rate, aLin, aZ, gyro[2])
            left -= h
        }
    }

    private fun integrate(h: Double, rate: DoubleArray, aLin: DoubleArray, aZ: Double, yawRate: Double) {
        for (i in 0..1) {
            seen[i] += h * (psi[i] - seen[i]) / REACT_S
            val acc = -K * (psi[i] - th[i]) - C * (om[i] - rate[i]) +
                (G / L) * sin(psi[i]) - (aLin[i] / L) * cos(psi[i]) -
                U * seen[i] - Cu * om[i]
            om[i] += h * acc
            psi[i] += h * om[i]
            psi[i] = psi[i].coerceIn(th[i] - 1.0, th[i] + 1.0) // a torso only bends so far
        }
        vz += h * (-aZ - kz * z - cz * vz); z += h * vz
        yawHead += h * (-kr * yawRel - cr * (yawHead - yawRate))
        yawRel += h * (yawHead - yawRate)
    }

    /** Screen offsets: px right, px down, clockwise degrees and a zoom factor (1 = none). */
    data class Pose(val dxPx: Float, val dyPx: Float, val rotDeg: Float, val zoom: Float)

    /** Head offset from its place in the cabin (m): fore-aft (+ forward), sideways (+ left). */
    fun headOffset() = DoubleArray(2) { L * sin(psi[it] - th[it]) }

    /**
     * [pxPerM]: the screen's real pixel density. [limitPx]: soft limit on the slide (big hits
     * may show black edges).
     */
    fun pose(level: StrengthLevel, pxPerM: Double, limitPx: Double): Pose {
        if (level == StrengthLevel.OFF) return Pose(0f, 0f, 0f, 1f)
        val g = level.gain
        fun soft(x: Double, lim: Double) = lim * tanh(x / lim)
        val head = headOffset()
        val dx = soft(-head[1] * DISPLAY * pxPerM * g, limitPx) // head to the left → picture left
        val dy = soft(-head[0] * DISPLAY * pxPerM * g, limitPx) // head forward → picture up
        val rot = soft(-Math.toDegrees(yawRel) * g / 0.3, 8.0)  // CCW twist → anticlockwise
        val zoom = 1 + soft(z / VIEW_DIST_M * g / 0.3, 0.10)
        return Pose(dx.toFloat(), dy.toFloat(), rot.toFloat(), zoom.toFloat())
    }

    fun reset() {
        th.fill(0.0); psi.fill(0.0); om.fill(0.0); seen.fill(0.0); tiltKnown = false
        z = 0.0; vz = 0.0; yawRel = 0.0; yawHead = 0.0
    }

    companion object {
        const val G = 9.81
        const val L = 0.6              // m: hips to head of a seated adult
        const val REACT_S = 0.25       // s: how quickly the driver straightens up
        const val TILT_TAU_S = 1.0     // s: gravity corrects the gyro's idea of the cabin's lean
        const val DISPLAY = 0.12       // screen metres per metre of head movement at full strength
        const val VIEW_DIST_M = 0.4    // someone looking down at the truck (bounce → zoom)
        const val OVERSCAN = 1.08f     // picture enlarged so small sways never show an edge
        const val LIMIT_FRACTION = 0.3 // biggest slide, as a fraction of the picture's short side
    }
}
