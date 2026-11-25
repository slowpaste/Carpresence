package com.teleplisence.truck

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.view.View
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * The bottom half of the screen, under the D500: only a rim shows around the lidar, so it is a
 * status ring seen from outside the truck. Everything is drawn by direction from the lidar's
 * centre (screen up = truck forward, screen right = truck right), black in the middle.
 *
 * Layers, lowest first:
 *  - link: blue breathing = online, truck connected; blue comet = looking for the truck (BLE). The blue is
 *    the SCX30 Bronco's paint (hue 214°, sampled from Axial's AXI-2048T1 photo, brightened to glow);
 *    amber pulse = connecting to the server; dim red = no network; brighter while someone drives
 *  - 360° proximity: red toward anything within 25 cm of the body, flashing under 4 cm
 *  - tilt: amber on the downhill side from 10°, flashing red from 20°
 *  - pointers (narrow, on top): white (pulsing) = toward the goal; cyan = the planned path's next 30 cm;
 *    amber = where the motors are taking the truck (wider = more throttle); violet core = what
 *    the operator asks for (apart from amber when assist or the brain overrides). Green fills
 *    the ring for a moment when a goal is reached.
 *  - bump: a white flash when the IMU feels a jolt (collision / drop)
 */
class StatusRingView(ctx: Context) : View(ctx) {
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val hole = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.BLACK }
    private val colors = IntArray(N + 1)
    private val stops = FloatArray(N + 1) { it.toFloat() / N }
    private val start = System.nanoTime()
    private var lastStatusMs = 0L
    private var link = Link.OFFLINE
    private var driving = false

    private enum class Link { OFFLINE, CONNECTING, NO_TRUCK, READY }

    init { setBackgroundColor(Color.BLACK) }

    private fun readStatus() {
        val now = System.currentTimeMillis()
        if (now - lastStatusMs < 500) return
        lastStatusMs = now
        val st = TruckService.latestStatus
        val relay = st?.optJSONObject("relay")?.optString("state") ?: ""
        val ble = st?.optJSONObject("ble")?.optString("state") ?: ""
        val wifi = st?.optJSONObject("server")?.optJSONArray("addresses")?.length() ?: 0
        link = when {
            st == null || (wifi == 0 && relay != "ONLINE") -> Link.OFFLINE
            relay != "ONLINE" && relay != "" && relay != "OFF" -> Link.CONNECTING
            ble != "READY" -> Link.NO_TRUCK
            else -> Link.READY
        }
        driving = (st?.optJSONObject("ble")?.optInt("controlHz") ?: 0) > 0
    }

    override fun onDraw(c: Canvas) {
        readStatus()
        val t = (System.nanoTime() - start) / 1e9
        val w = width.toFloat()
        val h = height.toFloat()
        val cx = w / 2
        val cy = h / 2
        val sur = TruckService.instance?.surroundings
        val (tiltRad, downhill) = sur?.tilt() ?: (0.0 to 0.0)
        val gd = TruckService.instance?.guidance
        val nowMs = System.currentTimeMillis()
        fun live(p: Guidance.Pointer?, maxMs: Long) = p?.takeIf { nowMs - it.ms < maxMs }
        val goalP = live(gd?.goal, 1500)
        val pathP = live(gd?.path, 1500)
        val outP = live(gd?.output, 400)
        val inP = live(gd?.input, 400)
        val reachedAge = if (gd != null) (nowMs - gd.goalReachedMs) / 1000.0 else 99.0
        val bumpAge = if (sur != null) (System.currentTimeMillis() - sur.bumpMs) / 1000.0 else 99.0
        for (k in 0 until N) {
            // Screen angle (canvas: 0 = right, clockwise) → truck direction (CCW from forward)
            val alpha = k * 2 * PI / N
            val phi = atan2(-cos(alpha), -sin(alpha))
            var r = 0.0; var g = 0.0; var b = 0.0
            fun mix(cr: Int, cg: Int, cb: Int, a: Double) {
                val aa = a.coerceIn(0.0, 1.0)
                r = r * (1 - aa) + cr * aa; g = g * (1 - aa) + cg * aa; b = b * (1 - aa) + cb * aa
            }
            // Link
            when (link) {
                // The truck's blue (as the comet while looking for it), clearly breathing: a steady
                // dim tint just looked like a grey LCD black
                Link.READY -> mix(BRONCO_R, BRONCO_G, BRONCO_B, (if (driving) 0.45 else 0.10) + (if (driving) 0.10 else 0.22) * (0.5 + 0.5 * sin(t * 1.6)))
                Link.NO_TRUCK -> {
                    val head = (t * 1.4) % (2 * PI)
                    var d = abs(alpha - head); if (d > PI) d = 2 * PI - d
                    mix(BRONCO_R, BRONCO_G, BRONCO_B, 0.10 + 0.7 * exp(-d * d * 3))
                }
                Link.CONNECTING -> mix(245, 158, 11, 0.12 + 0.18 * (0.5 + 0.5 * sin(t * 4)))
                Link.OFFLINE -> mix(185, 28, 28, 0.10 + 0.06 * sin(t * 1.2))
            }
            // 360° proximity
            val clear = sur?.clearanceAt(phi) ?: Double.POSITIVE_INFINITY
            if (clear < NEAR) {
                val lvl = ((NEAR - clear) / (NEAR - TOUCH)).coerceIn(0.0, 1.0)
                val flash = if (clear < TOUCH) 0.75 + 0.25 * sin(t * 18) else 1.0
                mix(244, 63, 94, (0.25 + 0.75 * lvl) * flash)
            }
            // Tilt toward the downhill side
            val tiltDeg = Math.toDegrees(tiltRad)
            if (tiltDeg > TILT_WARN) {
                var d = abs(phi - downhill); if (d > PI) d = 2 * PI - d
                val spread = exp(-d * d * 1.5)
                if (tiltDeg > TILT_DANGER) mix(239, 68, 68, spread * (0.6 + 0.4 * sin(t * 10)))
                else mix(245, 158, 11, spread * min(1.0, 0.3 + 0.7 * (tiltDeg - TILT_WARN) / (TILT_DANGER - TILT_WARN)))
            }
            // Pointers
            fun pointer(p: Guidance.Pointer?, halfWidthRad: Double, cr: Int, cg: Int, cb: Int, a: Double) {
                if (p == null) return
                var d = abs(phi - p.phi); if (d > PI) d = 2 * PI - d
                if (d < halfWidthRad) mix(cr, cg, cb, a * (1 - 0.5 * d / halfWidthRad))
            }
            pointer(pathP, Math.toRadians(6.0), 34, 211, 238, 0.9)
            pointer(goalP, Math.toRadians(8.0), 248, 250, 252, 0.75 + 0.25 * sin(t * 3))
            outP?.let { pointer(it, Math.toRadians(5.0 + 12.0 * it.strength), 250, 204, 21, 0.95) }
            pointer(inP, Math.toRadians(3.5), 192, 132, 252, 1.0)
            if (reachedAge < 1.2) mix(34, 197, 94, 0.8 * (1 - reachedAge / 1.2))
            // Bump
            if (bumpAge < 0.7) mix(255, 255, 255, 1 - bumpAge / 0.7)
            colors[k] = Color.rgb(r.toInt(), g.toInt(), b.toInt())
        }
        // One fill: a sweep gradient through the per-direction colours
        colors[N] = colors[0]
        paint.shader = android.graphics.SweepGradient(cx, cy, colors, stops)
        c.drawRect(0f, 0f, w, h, paint)
        // Dark under the lidar's footprint (the visible rim starts at its edge)
        c.drawCircle(cx, cy, min(w, h) * HOLE, hole)
        leak?.invalidate()
        postInvalidateOnAnimation()
    }

    /** Drawn above this view's top edge by [GlowLeak], so the glow fades into the screen above. */
    var leak: View? = null

    /** The ring's colour where it meets the top edge at [x] (this view's coordinates). */
    fun colorAtTop(x: Float): Int {
        if (width == 0) return Color.BLACK
        var a = atan2(-height / 2.0, x - width / 2.0)      // sweep angle: 0 = right, clockwise
        if (a < 0) a += 2 * PI
        val f = a / (2 * PI) * N
        val i = f.toInt().coerceIn(0, N - 1)
        val j = (i + 1) % N
        val k = (f - i).toFloat()
        val c0 = colors[i]; val c1 = colors[j]
        fun ch(sh: Int) = (((c0 shr sh) and 0xff) * (1 - k) + ((c1 shr sh) and 0xff) * k).toInt()
        return Color.rgb(ch(16), ch(8), ch(0))
    }

    companion object {
        // The truck's blue: #2674d9 (Axial SCX30 Ford Bronco, blue AXI-2048T1)
        const val BRONCO_R = 38; const val BRONCO_G = 116; const val BRONCO_B = 217
        const val N = 96
        const val NEAR = 0.25   // m: starts glowing
        const val TOUCH = 0.04  // m: flashing
        const val TILT_WARN = 10.0   // deg: amber starts
        const val TILT_DANGER = 20.0 // deg: flashing red
        const val HOLE = 0.40f  // fraction of the short side kept black in the middle
    }
}

/**
 * The status ring's glow leaking up into the screen above it (no hard line where the ring's half
 * ends): each column continues the ring's colour at that point of its edge, fading out upward.
 * Exactly the ring's colour at the seam, so there is no step, then a quick fade and a long soft
 * tail (the QR code above only gets a faint tint). Takes no touches.
 */
class GlowLeak(ctx: Context, private val ring: StatusRingView) : View(ctx) {
    private val band = Paint(Paint.ANTI_ALIAS_FLAG)
    private val fade = Paint().apply { xfermode = android.graphics.PorterDuffXfermode(android.graphics.PorterDuff.Mode.DST_IN) }
    private val cols = IntArray(SAMPLES)
    private val pos = FloatArray(SAMPLES) { it / (SAMPLES - 1f) }
    private var fadeH = -1f
    /** Kept clear of the glow while showing (the QR code: full contrast for cameras). */
    var exclude: View? = null
    private val ex = android.graphics.Rect()
    private val me = android.graphics.Rect()

    init { isClickable = false; isFocusable = false; ring.leak = this }

    override fun onDraw(c: Canvas) {
        val w = width.toFloat(); val h = height.toFloat()
        val reach = minOf(h, resources.displayMetrics.density * REACH_DP)
        val top = h - reach
        for (i in 0 until SAMPLES) cols[i] = ring.colorAtTop(pos[i] * ring.width)
        val outer = c.save()
        exclude?.let { v ->
            if (v.isShown && v.getGlobalVisibleRect(ex) && getGlobalVisibleRect(me)) {
                ex.offset(-me.left, -me.top)
                c.clipOutRect(ex)
            }
        }
        val layer = c.saveLayer(0f, top, w, h, null)
        band.shader = android.graphics.LinearGradient(0f, 0f, w, 0f, cols, pos, android.graphics.Shader.TileMode.CLAMP)
        c.drawRect(0f, top, w, h, band)
        if (fadeH != reach) {
            fadeH = reach
            // Strong right at the edge, then a long soft tail
            fade.shader = android.graphics.LinearGradient(0f, h, 0f, top,
                intArrayOf(0xFF000000.toInt(), 0x8C000000.toInt(), 0x2E000000, 0x10000000, 0x00000000), floatArrayOf(0f, 0.12f, 0.35f, 0.6f, 1f),
                android.graphics.Shader.TileMode.CLAMP)
        }
        c.drawRect(0f, top, w, h, fade)
        c.restoreToCount(layer)
        c.restoreToCount(outer)
    }

    companion object {
        const val SAMPLES = 24
        const val REACH_DP = 110f
    }
}
