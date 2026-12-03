package com.teleplisence.truck

/**
 * Smooths control frames over a jittery link before they go to the ESP32.
 *
 * The cockpit sends a frame every ~33 ms, stamped with when it left (phone clock). Wi-Fi delivers
 * them in clumps: nothing for 100-250 ms, then several at once. Passed straight on, the servo and
 * ESC move in steps, and any gap over the ESP32's 250 ms failsafe cuts the throttle.
 *
 * So each stamped frame is played out at its send time + the fastest transit seen lately + a
 * margin ([marginMs]) that absorbs most of the clumping; a frame later than that goes out on
 * arrival. The margin adapts like a VoIP jitter buffer: it covers ~95 % of the recent lateness
 * (between [MIN_MARGIN_MS] and [MAX_MARGIN_MS]), grows at once when the link gets bumpy and
 * shrinks slowly when it calms down, so a steady link costs little delay.
 * Steps in the output are limited to hand speed ([STEER_FULL_MS] / [THROTTLE_FULL_MS] for a full
 * sweep), so a late clump comes out as a quick ramp, never slower than a finger or thumb;
 * easing off the throttle is never limited.
 * [tick] is called every 20 ms to re-send the current frame, so short gaps
 * never reach the ESP32's failsafe. Consistent movement comes first: through a gap the last
 * command is held in full for [HOLD_MS], then its throttle fades to 0 by [FADE_END_MS] (steering
 * held); only after [STOP_MS] of silence does the phone stop sending and leave it to the ESP32's
 * own failsafe. E-STOP frames skip the queue.
 *
 * Frames without a stamp (the on-phone brain) are played on arrival, with the same keep-alive.
 * Autonomy frames from the brain bring a [Plan]: if the next frame doesn't come, the plan is played
 * (the path goes on, easing to a stop) instead of holding the last command, then throttle 0.
 */
class ControlPacer {
    /** Commands for the moments after a frame, [stepMs] apart, ending in throttle 0. */
    class Plan(val frames: List<ByteArray>, val stepMs: Long)

    private class Item(val frame: ByteArray, val playAt: Long)

    private val queue = ArrayDeque<Item>()
    private val transits = ArrayDeque<LongArray>() // [arrival, transit] over the last BASE_WINDOW_MS
    private val lateness = ArrayDeque<LongArray>() // [arrival, transit − base] over MARGIN_WINDOW_MS
    private var current: ByteArray? = null
    private var lastArrival = 0L
    private var lastOut: ByteArray? = null
    private var lastMarginUpdate = 0L
    private var plan: Plan? = null

    /** The current playout margin (ms) above the fastest recent transit. */
    @Volatile var marginMs = MAX_MARGIN_MS.toDouble(); private set

    /** A frame arrives at [now]; [sentAt] is its send time on the phone clock (0 = unknown). */
    @Synchronized
    fun offer(frame: ByteArray, sentAt: Long, now: Long, plan: Plan? = null) {
        lastArrival = now
        this.plan = plan // any newer frame (a driver's, E-STOP) ends a running plan
        if (isEstop(frame)) { queue.clear(); current = frame; return }
        var playAt = now
        if (sentAt > 0) {
            val transit = now - sentAt
            transits.addLast(longArrayOf(now, transit))
            while (transits.isNotEmpty() && now - transits.first()[0] > BASE_WINDOW_MS) transits.removeFirst()
            val base = transits.minOf { it[1] }
            updateMargin(transit - base, now)
            val m = marginMs.toLong()
            playAt = (sentAt + base + m).coerceIn(now, now + m)
        }
        // Keep play order: never schedule before something already queued
        queue.lastOrNull()?.let { if (playAt < it.playAt) playAt = it.playAt }
        queue.addLast(Item(frame, playAt))
    }

    private fun updateMargin(late: Long, now: Long) {
        lateness.addLast(longArrayOf(now, late))
        while (lateness.isNotEmpty() && now - lateness.first()[0] > MARGIN_WINDOW_MS) lateness.removeFirst()
        if (lateness.size < 10) return // not enough to judge yet: keep the (safe) start value
        val sorted = lateness.map { it[1] }.sorted()
        val target = (sorted[(sorted.size * 95 / 100).coerceAtMost(sorted.size - 1)] + 10)
            .toDouble().coerceIn(MIN_MARGIN_MS.toDouble(), MAX_MARGIN_MS.toDouble())
        val dt = if (lastMarginUpdate == 0L) 0L else now - lastMarginUpdate
        lastMarginUpdate = now
        marginMs = if (target >= marginMs) target else maxOf(target, marginMs - SHRINK_MS_PER_S * dt / 1000.0)
    }

    /** Called every ~20 ms: the frame to write to the ESP32 now, or null to stay quiet. */
    @Synchronized
    fun tick(now: Long): ByteArray? {
        while (queue.isNotEmpty() && queue.first().playAt <= now) current = queue.removeFirst().frame
        val f = current ?: run { lastOut = null; return null }
        val quiet = now - lastArrival
        if (quiet > STOP_MS) { current = null; plan = null; queue.clear(); lastOut = null; return null }
        if (isEstop(f)) { lastOut = f; return f }
        var out = f
        val p = plan
        if (p != null && quiet > PLAN_AFTER_MS) {
            val k = (quiet / p.stepMs).toInt() - 1
            out = if (k < p.frames.size) p.frames[k.coerceAtLeast(0)] else withoutThrottle(p.frames.last())
        } else if (quiet > HOLD_MS) {
            val k = 1.0 - (quiet - HOLD_MS).toDouble() / (FADE_END_MS - HOLD_MS)
            out = withThrottleScaled(f, k.coerceIn(0.0, 1.0))
        }
        out = handSpeed(lastOut, out)
        lastOut = out
        return out
    }

    companion object {
        const val MAX_MARGIN_MS = 120L    // playout margin above the fastest recent transit: start / cap
        const val MIN_MARGIN_MS = 20L
        const val MARGIN_WINDOW_MS = 5_000L
        const val SHRINK_MS_PER_S = 10.0  // a calmer link lowers the margin gradually
        const val BASE_WINDOW_MS = 10_000L
        const val STEER_FULL_MS = 40L     // centre to full lock (lock to lock 80 ms ≈ the servo itself; a thumb flick ≈ 100 ms)
        const val THROTTLE_FULL_MS = 60L  // 0 to full throttle, no slower (a trigger squeeze ≈ 80+ ms)
        const val HOLD_MS = 600L          // a gap this long is ridden through at the last command
        const val FADE_END_MS = 1_500L    // then the throttle fades to 0 by here (steering held)
        const val STOP_MS = 3_000L        // then stop sending; the ESP32 failsafe takes over
        const val TICK_MS = 20L
        const val PLAN_AFTER_MS = 80L     // later than the brain's usual 33 ms by this much: its plan takes over

        fun isEstop(f: ByteArray) = (f[6].toInt() and 0x04) != 0

        private fun steerOf(f: ByteArray) = ((f[2].toInt() and 0xFF) or (f[3].toInt() shl 8)).toShort().toInt()
        private fun thrOf(f: ByteArray) = ((f[4].toInt() and 0xFF) or (f[5].toInt() shl 8)).toShort().toInt()

        /**
         * [next] with steering and throttle moved from [prev] by at most a hand's speed per tick.
         * Throttle moving toward 0 (or reversing through it, down to 0) is never held back.
         */
        fun handSpeed(prev: ByteArray?, next: ByteArray): ByteArray {
            if (prev == null) return next
            val sMax = (1000 * TICK_MS / STEER_FULL_MS).toInt()
            val tMax = (1000 * TICK_MS / THROTTLE_FULL_MS).toInt()
            val ps = steerOf(prev); val ns = steerOf(next)
            val pt = thrOf(prev); val nt = thrOf(next)
            val s = ps + (ns - ps).coerceIn(-sMax, sMax)
            val t = when {
                kotlin.math.abs(nt) <= kotlin.math.abs(pt) && (nt == 0 || (nt > 0) == (pt > 0)) -> nt // easing off
                (nt > 0) != (pt > 0) && pt != 0 -> 0.coerceIn(minOf(pt, nt), maxOf(pt, nt))           // through zero: cut at once
                else -> pt + (nt - pt).coerceIn(-tMax, tMax)
            }
            if (s == ns && t == nt) return next
            val g = next.copyOf()
            g[2] = s.toByte(); g[3] = (s shr 8).toByte(); g[4] = t.toByte(); g[5] = (t shr 8).toByte()
            var crc = 0
            for (i in 0 until 7) crc = crc xor (g[i].toInt() and 0xFF)
            g[7] = crc.toByte()
            return g
        }

        /** Same frame with throttle 0 (bytes 4-5) and the CRC (XOR of bytes 0-6) redone. */
        fun withoutThrottle(f: ByteArray) = withThrottleScaled(f, 0.0)

        /** Same frame with its throttle (int16 LE, bytes 4-5) times [k], CRC redone. */
        fun withThrottleScaled(f: ByteArray, k: Double): ByteArray {
            val g = f.copyOf()
            val thr = ((f[4].toInt() and 0xFF) or (f[5].toInt() shl 8)).toShort().toInt()
            val v = Math.round(thr * k).toInt()
            g[4] = v.toByte(); g[5] = (v shr 8).toByte()
            var crc = 0
            for (i in 0 until 7) crc = crc xor (g[i].toInt() and 0xFF)
            g[7] = crc.toByte()
            return g
        }
    }
}
