package com.teleplisence.truck

/**
 * Smooths control frames over a jittery link before they go to the ESP32.
 *
 * The cockpit sends a frame every ~33 ms, stamped with when it left (phone clock). Wi-Fi delivers
 * them in clumps: nothing for 100-250 ms, then several at once. Passed straight on, the servo and
 * ESC move in steps, and any gap over the ESP32's 250 ms failsafe cuts the throttle.
 *
 * So each stamped frame is played out at its send time + the fastest transit seen lately +
 * [DELAY_MS] (a small fixed latency that absorbs most of the clumping; a frame later than that
 * goes out on arrival), and [tick] is called every 20 ms to re-send the current frame, so short gaps
 * never reach the ESP32's failsafe. The phone does the safety cut instead: nothing new for
 * [HOLD_MS] → throttle 0 with the steering where it was; nothing for [STOP_MS] → stop sending
 * (the ESP32's own failsafe takes over). E-STOP frames skip the queue.
 *
 * Frames without a stamp (the on-phone brain) are played on arrival, with the same keep-alive.
 */
class ControlPacer {
    private class Item(val frame: ByteArray, val playAt: Long)

    private val queue = ArrayDeque<Item>()
    private val transits = ArrayDeque<LongArray>() // [arrival, transit] over the last BASE_WINDOW_MS
    private var current: ByteArray? = null
    private var lastArrival = 0L

    /** A frame arrives at [now]; [sentAt] is its send time on the phone clock (0 = unknown). */
    @Synchronized
    fun offer(frame: ByteArray, sentAt: Long, now: Long) {
        lastArrival = now
        if (isEstop(frame)) { queue.clear(); current = frame; return }
        var playAt = now
        if (sentAt > 0) {
            val transit = now - sentAt
            transits.addLast(longArrayOf(now, transit))
            while (transits.isNotEmpty() && now - transits.first()[0] > BASE_WINDOW_MS) transits.removeFirst()
            val base = transits.minOf { it[1] }
            playAt = (sentAt + base + DELAY_MS).coerceIn(now, now + DELAY_MS)
        }
        // Keep play order: never schedule before something already queued
        queue.lastOrNull()?.let { if (playAt < it.playAt) playAt = it.playAt }
        queue.addLast(Item(frame, playAt))
    }

    /** Called every ~20 ms: the frame to write to the ESP32 now, or null to stay quiet. */
    @Synchronized
    fun tick(now: Long): ByteArray? {
        while (queue.isNotEmpty() && queue.first().playAt <= now) current = queue.removeFirst().frame
        val f = current ?: return null
        val quiet = now - lastArrival
        if (quiet > STOP_MS) { current = null; queue.clear(); return null }
        if (quiet > HOLD_MS && !isEstop(f)) return withoutThrottle(f)
        return f
    }

    companion object {
        const val DELAY_MS = 120L         // added above the fastest recent transit
        const val BASE_WINDOW_MS = 10_000L
        const val HOLD_MS = 400L          // nothing new for this long: throttle 0, steering held
        const val STOP_MS = 3_000L        // then stop sending; the ESP32 failsafe takes over
        const val TICK_MS = 20L

        fun isEstop(f: ByteArray) = (f[6].toInt() and 0x04) != 0

        /** Same frame with throttle 0 (bytes 4-5) and the CRC (XOR of bytes 0-6) redone. */
        fun withoutThrottle(f: ByteArray): ByteArray {
            val g = f.copyOf()
            g[4] = 0; g[5] = 0
            var crc = 0
            for (i in 0 until 7) crc = crc xor (g[i].toInt() and 0xFF)
            g[7] = crc.toByte()
            return g
        }
    }
}
