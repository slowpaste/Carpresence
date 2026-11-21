package com.teleplisence.truck

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * What is close to the truck, all the way round, worked out on the phone itself from the D500
 * revolutions and the side/rear ToF readings (no brain needed), plus tilt and bumps from the IMU.
 * The status ring on the screen under the lidar ([StatusRingView]) draws from this.
 *
 * Same geometry as public/js/proximity.js: body frame x forward, y left, origin under the
 * wheelbase midpoint; clearance = distance from the body outline (162 × 72 mm).
 */
class Surroundings {
    /** Clearance (m) per direction sector, CCW from straight ahead; Infinity = nothing close. */
    val sectors = DoubleArray(SECTORS) { Double.POSITIVE_INFINITY }
    @Volatile var lidarMs = 0L; private set
    @Volatile var tofMs = 0L; private set
    private val lidarSec = DoubleArray(SECTORS) { Double.POSITIVE_INFINITY }
    private val tofSec = DoubleArray(SECTORS) { Double.POSITIVE_INFINITY }

    /** Gravity in the vehicle frame (low-passed) and the latest bump strength (m/s² off 1 g). */
    private val grav = doubleArrayOf(0.0, 0.0, 9.81)
    @Volatile var bump = 0.0; private set
    @Volatile var bumpMs = 0L; private set

    /** One D500 revolution: angles in 0.01° (D500, clockwise), distances in mm. */
    @Synchronized
    fun onRevolution(a: IntArray, d: IntArray, n: Int) {
        lidarSec.fill(Double.POSITIVE_INFINITY)
        for (k in 0 until n) {
            val mm = d[k]
            if (mm < MIN_MM || mm > 1500) continue
            val rel = Math.toRadians(-a[k] / 100.0) + ZERO_YAW_RAD
            add(lidarSec, LIDAR_X + mm / 1000.0 * cos(rel), mm / 1000.0 * sin(rel), selfCheck = true)
        }
        lidarMs = System.currentTimeMillis()
        merge()
    }

    /** Perimeter ToFs (and the front board) from the ESP32 telemetry (cm, 255 = nothing / not fitted). */
    @Synchronized
    fun onToF(leftCm: Int, rightCm: Int, rearCm: Int, frontCm: Int = 255) {
        tofSec.fill(Double.POSITIVE_INFINITY)
        fun beam(cm: Int, x: Double, y: Double, ang: Double) {
            if (cm <= 0 || cm >= 120) return
            val r = max(0.03, cm / 100.0)
            add(tofSec, x + r * cos(ang), y + r * sin(ang), selfCheck = false)
        }
        // Measured mounts (same as vehicle-spec.js LAYOUT.tofs)
        beam(leftCm, 0.005, 0.038, Math.toRadians(60.0))
        beam(rightCm, 0.005, -0.038, Math.toRadians(-60.0))
        beam(rearCm, -0.079, 0.0, Math.PI)
        beam(frontCm, 0.079, 0.0, 0.0) // front board on the hood (floor echoes filtered on the ESP32)
        tofMs = System.currentTimeMillis()
        merge()
    }

    /** Vehicle-frame acceleration (m/s², 50 Hz averages). */
    fun onAccel(ax: Double, ay: Double, az: Double) {
        val dev = abs(sqrt(ax * ax + ay * ay + az * az) - 9.81)
        if (dev > 4.0) { bump = dev; bumpMs = System.currentTimeMillis() }
        grav[0] += 0.08 * (ax - grav[0]); grav[1] += 0.08 * (ay - grav[1]); grav[2] += 0.08 * (az - grav[2])
    }

    /** Tilt from level (rad) and the downhill direction (rad, CCW from forward). */
    fun tilt(): Pair<Double, Double> {
        val h = hypot(grav[0], grav[1])
        return atan2(h, grav[2]) to atan2(-grav[1], -grav[0]).let { if (h < 1e-3) 0.0 else it }
    }

    private fun add(sec: DoubleArray, x: Double, y: Double, selfCheck: Boolean) {
        val dx = abs(x) - HL
        val dy = abs(y) - HW
        val dist = if (dx <= 0 && dy <= 0) max(dx, dy) else hypot(max(dx, 0.0), max(dy, 0.0))
        if (selfCheck && dist < -0.01) return // the truck itself
        val c = max(0.0, dist)
        if (c > 0.6) return
        val s = (((atan2(y, x) / (2 * Math.PI)) * SECTORS).let { if (it < 0) it + SECTORS else it }).toInt() % SECTORS
        if (c < sec[s]) sec[s] = c
    }

    private fun merge() {
        val now = System.currentTimeMillis()
        val lid = now - lidarMs < STALE_MS
        val tof = now - tofMs < STALE_MS
        for (s in 0 until SECTORS) sectors[s] = minOf(if (lid) lidarSec[s] else Double.POSITIVE_INFINITY, if (tof) tofSec[s] else Double.POSITIVE_INFINITY)
    }

    /** Clearance at an angle (rad, CCW from forward), or Infinity if the data is stale. */
    @Synchronized
    fun clearanceAt(phi: Double): Double {
        val now = System.currentTimeMillis()
        if (now - lidarMs > STALE_MS && now - tofMs > STALE_MS) return Double.POSITIVE_INFINITY
        val s = (((phi / (2 * Math.PI)) * SECTORS).let { var v = it % SECTORS; if (v < 0) v += SECTORS; v }).toInt() % SECTORS
        // A point lights its neighbours a little too, so a single return isn't a hairline
        return minOf(sectors[s], sectors[(s + 1) % SECTORS] + 0.02, sectors[(s + SECTORS - 1) % SECTORS] + 0.02)
    }

    companion object {
        const val SECTORS = 48
        const val HL = 0.081
        const val HW = 0.036
        const val LIDAR_X = -0.029              // D500 centre, measured (vehicle-spec.js LAYOUT.d500Centre)
        val ZERO_YAW_RAD = -Math.PI / 2         // its 270° mark faces forward (brain-link.js)
        const val MIN_MM = 100                  // same cut as the brain: nearer is the truck / phone
        const val STALE_MS = 600L
    }
}
