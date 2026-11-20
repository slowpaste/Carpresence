package com.teleplisence.truck

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import kotlin.math.atan2
import kotlin.math.cos

/**
 * Phone IMU → vehicle body frame (x forward, y left, z up), 50 Hz averages.
 *
 * Mount (public/js/vehicle-spec.js LAYOUT): the phone lies flat on the roof, screen up, its top
 * end (main camera) toward the hood. Android device axes: x = screen right, y = screen top,
 * z = out of the screen. So device y → vehicle +x (forward), device x → vehicle −y (right),
 * device z → vehicle +z (up). "Level" then measures how the roof actually sits and stores the
 * small rotation that makes gravity point straight down the vehicle z axis ([level], row-major).
 *
 * Output matches the sim/vslam convention: accel = specific force (+g on z at rest),
 * gyro = right-hand body rates (rad/s), compassHeadingRad = CCW from magnetic north.
 */
class ImuSource(
    ctx: Context,
    private val onSample: (String) -> Unit,
    /**
     * Each 50 Hz sample in the vehicle frame: accelerometer (m/s², gravity included), gyro (rad/s)
     * and the fused linear acceleration (gravity removed; zeros if the phone has no such sensor).
     */
    private val onMotion: ((DoubleArray, DoubleArray, DoubleArray) -> Unit)? = null,
) : SensorEventListener {

    /** Correction rotation from "Level" (identity until calibrated), applied after the nominal mount. */
    @Volatile var level = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    @Volatile var rateHz = 0; private set

    private val sm = ctx.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val thread = HandlerThread("imu").apply { start() }
    private val handler = Handler(thread.looper)

    private val accSum = DoubleArray(3); private var accN = 0
    private val gyrSum = DoubleArray(3); private var gyrN = 0
    private val linSum = DoubleArray(3); private var linN = 0
    private var lastEmitNs = 0L
    private var emitted = 0; private var emitWindowNs = 0L
    private var headingRad: Double? = null
    private var headingAccDeg = 12.0
    private val rotM = FloatArray(9)

    // Level calibration: raw device-frame gravity averaged while the truck stands on flat floor
    private val calSum = DoubleArray(3); @Volatile private var calN = -1
    private val accLast = DoubleArray(3)

    /** Starts averaging raw accelerometer readings; call [finishLevelCalibration] ~2 s later. */
    fun beginLevelCalibration() { calSum.fill(0.0); calN = 0 }

    /**
     * Rotation that takes the measured gravity onto the vehicle z axis (smallest rotation that
     * does so). Returns (nose-up, roll) of the roof in radians, or null if the phone is not lying
     * roughly flat (> 25°) or the reading is too short.
     */
    fun finishLevelCalibration(): Pair<Double, Double>? {
        val n = calN; calN = -1
        if (n < 50) return null
        val v = nominal(DoubleArray(3) { calSum[it] / n })
        val norm = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        if (norm < 5) return null
        val u = DoubleArray(3) { v[it] / norm }
        if (u[2] < cos(Math.toRadians(25.0))) return null
        // Rodrigues: axis k = u × z, sin = |k|, cos = u·z
        val k = doubleArrayOf(u[1], -u[0], 0.0)
        val sn = Math.hypot(k[0], k[1]); val cs = u[2]
        level = if (sn < 1e-9) doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0) else {
            val kx = doubleArrayOf(0.0, -k[2], k[1], k[2], 0.0, -k[0], -k[1], k[0], 0.0)
            val f = (1 - cs) / (sn * sn)
            DoubleArray(9) { i ->
                val (row, col) = i / 3 to i % 3
                var kk = 0.0
                for (j in 0..2) kk += kx[row * 3 + j] * kx[j * 3 + col]
                (if (row == col) 1.0 else 0.0) + kx[i] + f * kk
            }
        }
        return Math.asin(u[0]) to atan2(u[1], u[2])
    }

    fun start() {
        sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let { sm.registerListener(this, it, 5000, handler) }
        sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE)?.let { sm.registerListener(this, it, 5000, handler) }
        sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)?.let { sm.registerListener(this, it, 20000, handler) }
        sm.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION)?.let { sm.registerListener(this, it, 5000, handler) }
    }

    fun stop() { sm.unregisterListener(this); thread.quitSafely() }

    /** Device frame → vehicle frame for the flat, screen-up, top-forward mount (before levelling). */
    private fun nominal(d: DoubleArray) = doubleArrayOf(d[1], -d[0], d[2])

    /** Device-frame vector → vehicle frame. */
    private fun toVehicle(d: DoubleArray): DoubleArray {
        val v = nominal(d); val L = level
        return DoubleArray(3) { i -> L[i * 3] * v[0] + L[i * 3 + 1] * v[1] + L[i * 3 + 2] * v[2] }
    }

    override fun onSensorChanged(e: SensorEvent) {
        when (e.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                for (i in 0..2) { accSum[i] += e.values[i].toDouble(); accLast[i] = e.values[i].toDouble() }
                accN++
                if (calN >= 0) { for (i in 0..2) calSum[i] += accLast[i]; calN++ }
            }
            Sensor.TYPE_GYROSCOPE -> {
                for (i in 0..2) gyrSum[i] += e.values[i].toDouble(); gyrN++
                if (e.timestamp - lastEmitNs >= 19_000_000L) emit(e.timestamp)
            }
            Sensor.TYPE_LINEAR_ACCELERATION -> { for (i in 0..2) linSum[i] += e.values[i].toDouble(); linN++ }
            Sensor.TYPE_ROTATION_VECTOR -> {
                SensorManager.getRotationMatrixFromVector(rotM, e.values)
                // Vehicle forward in device coordinates: first row of the device→vehicle matrix
                // (level × nominal; nominal's rows are device y, −x, z)
                val L = level
                val f = doubleArrayOf(-L[1], L[0], L[2])
                val east = rotM[0] * f[0] + rotM[1] * f[1] + rotM[2] * f[2]
                val north = rotM[3] * f[0] + rotM[4] * f[1] + rotM[5] * f[2]
                headingRad = atan2(-east, north) // CCW from north
                if (e.values.size >= 5 && e.values[4] > 0) headingAccDeg = Math.toDegrees(e.values[4].toDouble())
            }
        }
    }

    private fun emit(tNs: Long) {
        if (accN == 0 || gyrN == 0) return
        val a = toVehicle(DoubleArray(3) { accSum[it] / accN })
        val g = toVehicle(DoubleArray(3) { gyrSum[it] / gyrN })
        accSum.fill(0.0); gyrSum.fill(0.0); accN = 0; gyrN = 0
        lastEmitNs = tNs
        emitted++
        if (tNs - emitWindowNs >= 1_000_000_000L) { rateHz = emitted; emitted = 0; emitWindowNs = tNs }
        val h = headingRad
        val lin = if (linN > 0) toVehicle(DoubleArray(3) { linSum[it] / linN }) else DoubleArray(3)
        linSum.fill(0.0); linN = 0
        onMotion?.invoke(a, g, lin)
        onSample(
            """{"type":"imu","data":{"t":${tNs / 1e9},"frame":"vehicle",""" +
                """"gyro":{"x":${f(g[0])},"y":${f(g[1])},"z":${f(g[2])}},""" +
                """"accel":{"x":${f(a[0])},"y":${f(a[1])},"z":${f(a[2])}},""" +
                """"compassHeadingRad":${if (h == null) "null" else f(h)},"compassAccuracyDeg":${f(headingAccDeg)}}}"""
        )
    }

    private fun f(v: Double) = String.format(java.util.Locale.ROOT, "%.5f", v)

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}
}
