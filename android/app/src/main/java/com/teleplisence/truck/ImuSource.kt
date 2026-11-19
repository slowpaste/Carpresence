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
import kotlin.math.sin

/**
 * Phone IMU → vehicle body frame (x forward, y left, z up), 50 Hz averages.
 *
 * Mount (public/js/vehicle-spec.js LAYOUT): the phone stands sideways at the windshield, screen
 * facing forward, leaning back by `tiltRad`, front camera at the truck's left (or right) end.
 * Android device axes: x = screen right, y = screen top, z = out of the screen.
 * Camera on the left:  device y → vehicle +y, device z → forward tilted up, device x → down tilted forward.
 * Camera on the right: the same rotated 180° about the screen normal.
 *
 * Output matches the sim/vslam convention: accel = specific force (+g on z at rest),
 * gyro = right-hand body rates (rad/s), compassHeadingRad = CCW from magnetic north.
 */
class ImuSource(ctx: Context, private val onSample: (String) -> Unit) : SensorEventListener {

    @Volatile var cameraOnLeft = true
    @Volatile var tiltRad = 0.1396
    @Volatile var rateHz = 0; private set

    private val sm = ctx.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val thread = HandlerThread("imu").apply { start() }
    private val handler = Handler(thread.looper)

    private val accSum = DoubleArray(3); private var accN = 0
    private val gyrSum = DoubleArray(3); private var gyrN = 0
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
     * Mount tilt that makes gravity point straight down the vehicle z axis (only the lean-back
     * angle is modelled). Returns (tiltRad, residual roll in rad), or null if the reading is unusable.
     */
    fun finishLevelCalibration(): Pair<Double, Double>? {
        val n = calN; calN = -1
        if (n < 50) return null
        val a = DoubleArray(3) { calSum[it] / n }
        val sg = if (cameraOnLeft) 1.0 else -1.0
        val tilt = atan2(a[2], -sg * a[0])
        if (Math.abs(tilt) > 0.6) return null // > 35°: phone not in the windshield mount
        tiltRad = tilt
        val v = toVehicle(a)
        return tilt to atan2(v[1], v[2])
    }

    fun start() {
        sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let { sm.registerListener(this, it, 5000, handler) }
        sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE)?.let { sm.registerListener(this, it, 5000, handler) }
        sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)?.let { sm.registerListener(this, it, 20000, handler) }
    }

    fun stop() { sm.unregisterListener(this); thread.quitSafely() }

    /** Device-frame vector → vehicle frame. */
    private fun toVehicle(d: DoubleArray): DoubleArray {
        val s = sin(tiltRad); val c = cos(tiltRad)
        val sg = if (cameraOnLeft) 1.0 else -1.0
        // columns: device x, y, z expressed in the vehicle frame
        val x = doubleArrayOf(sg * s, 0.0, -sg * c)
        val y = doubleArrayOf(0.0, sg, 0.0)
        val z = doubleArrayOf(c, 0.0, s)
        return DoubleArray(3) { i -> x[i] * d[0] + y[i] * d[1] + z[i] * d[2] }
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
            Sensor.TYPE_ROTATION_VECTOR -> {
                SensorManager.getRotationMatrixFromVector(rotM, e.values)
                // Vehicle forward in device coordinates is the first row of the device→vehicle matrix
                val s = sin(tiltRad); val c = cos(tiltRad); val sg = if (cameraOnLeft) 1.0 else -1.0
                val f = doubleArrayOf(sg * s, 0.0, c)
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
