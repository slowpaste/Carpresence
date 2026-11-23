package com.teleplisence.truck

import android.os.SystemClock

/**
 * Turns the XIAO's lidar notifications into whole D500 revolutions.
 *
 * A notification is [0x4C, seq, n] followed by n 42-byte packets, each the checksummed body of
 * one LD packet: speed (deg/s) u16, start angle (0.01 deg) u16, 12 x (distance mm u16,
 * intensity u8), end angle u16, all little-endian. The 12 points are spread evenly from the
 * start to the end angle. When a packet starts at a smaller angle than the previous one, the
 * head has come round and the collected revolution is sent on as
 * {"type":"lidar","seq":n,"rpm":r,"a":[0.01 deg...],"d":[mm...],"i":[intensity...]}.
 * Angles are the sensor's own: clockwise seen from above, 0 at its marked front.
 */
class LidarAssembler(
    /** Each complete revolution as raw arrays (angles 0.01°, mm, count), before it is sent on. */
    private val onRevolution: ((IntArray, IntArray, Int) -> Unit)? = null,
    private val emit: (String) -> Unit,
) {
    private val a = IntArray(MAX_POINTS)
    private val d = IntArray(MAX_POINTS)
    private val i = IntArray(MAX_POINTS)
    private var n = 0
    private var lastStart = -1
    private var lastSeq = -1
    private var seq = 0
    private var scans = 0
    private var windowStart = SystemClock.elapsedRealtime()

    @Volatile var scansPerSec = 0; private set
    @Volatile var lastPoints = 0; private set
    @Volatile var lostBatches = 0; private set
    @Volatile var rpm = 0; private set

    // When each revolution was measured, on the phone's sensor clock (the IMU's): from the D500's
    // own packet stamps over USB (mapped with [usbClock]), or the notification's arrival over BLE
    // (the XIAO drops the stamp) minus a typical BLE delay
    private val usbClock = ClockSync(wrapMs = 30_000)
    private val bleClock = ClockSync(wrapMs = 30_000)
    private var pktMs = 0.0      // the latest packet's time
    private var revEndMs = 0.0   // the last packet of the revolution being collected
    private var source = "ble"

    @Synchronized
    fun onNotify(b: ByteArray) {
        if (b.size < 3 || b[0] != 0x4C.toByte()) return
        val arrival = ClockSync.nowMs()
        pktMs = arrival - BLE_DELAY_MS
        source = "ble"
        val s = b[1].toInt() and 0xFF
        if (lastSeq >= 0 && s != (lastSeq + 1) and 0xFF) lostBatches += ((s - lastSeq - 1) and 0xFF)
        lastSeq = s
        val count = b[2].toInt() and 0xFF
        // Newer firmware passes the D500's own timestamp through (44-byte packets): exact times
        val size = if (count > 0 && b.size >= 3 + count * PKT_STAMPED) PKT_STAMPED else PKT
        if (b.size < 3 + count * size) return
        for (p in 0 until count) {
            val o = 3 + p * size
            if (size == PKT_STAMPED) { pktMs = bleClock.toLocal(u16(b, o + 42).toLong(), arrival); source = "ble-stamped" }
            packet(b, o)
        }
        updateRate()
    }

    /** One packet body (42 bytes from [o]) straight from the D500 on the phone's USB port. */
    @Synchronized
    fun onBody(b: ByteArray, o: Int) {
        val now = ClockSync.nowMs()
        pktMs = if (b.size >= o + 44) usbClock.toLocal(u16(b, o + 42).toLong(), now) else now
        source = "usb"
        packet(b, o); updateRate()
    }

    private fun updateRate() {
        val now = SystemClock.elapsedRealtime()
        if (now - windowStart >= 1000) { scansPerSec = scans; scans = 0; windowStart = now }
    }

    private fun u16(b: ByteArray, o: Int) = (b[o].toInt() and 0xFF) or ((b[o + 1].toInt() and 0xFF) shl 8)

    private fun packet(b: ByteArray, o: Int) {
        val speed = u16(b, o)
        val start = u16(b, o + 2)
        var end = u16(b, o + 40)
        if (start >= 36000 || end >= 36000) return
        if (lastStart >= 0 && start < lastStart) flush(speed)
        lastStart = start
        revEndMs = pktMs
        if (end < start) end += 36000
        val step = (end - start) / 11.0
        for (k in 0 until 12) {
            if (n >= MAX_POINTS) break
            a[n] = ((start + step * k).toInt()) % 36000
            d[n] = u16(b, o + 4 + k * 3)
            i[n] = b[o + 6 + k * 3].toInt() and 0xFF
            n++
        }
    }

    private fun flush(speedDegPerSec: Int) {
        if (n >= MIN_POINTS) {
            rpm = speedDegPerSec / 6
            onRevolution?.invoke(a, d, n)
            val sb = StringBuilder(n * 14 + 64)
            // t: when its last point was measured (s, phone sensor clock); dur: one turn (s)
            val dur = if (speedDegPerSec > 0) 360.0 / speedDegPerSec else 0.1
            sb.append("{\"type\":\"lidar\",\"seq\":").append(seq++).append(",\"rpm\":").append(rpm)
                .append(",\"t\":").append(String.format(java.util.Locale.US, "%.4f", revEndMs / 1000.0))
                .append(",\"dur\":").append(String.format(java.util.Locale.US, "%.4f", dur))
                .append(",\"clk\":\"").append(source).append("\",\"a\":[")
            for (k in 0 until n) { if (k > 0) sb.append(','); sb.append(a[k]) }
            sb.append("],\"d\":[")
            for (k in 0 until n) { if (k > 0) sb.append(','); sb.append(d[k]) }
            sb.append("],\"i\":[")
            for (k in 0 until n) { if (k > 0) sb.append(','); sb.append(i[k]) }
            sb.append("]}")
            lastPoints = n
            scans++
            emit(sb.toString())
        }
        n = 0
    }

    companion object {
        const val PKT = 42
        const val PKT_STAMPED = 44
        const val BLE_DELAY_MS = 15.0 // typical notify-to-callback delay on the XIAO link
        const val MAX_POINTS = 1200 // a slow head can give ~900 points per turn
        const val MIN_POINTS = 60   // a revolution with fewer was cut short by lost batches
    }
}
