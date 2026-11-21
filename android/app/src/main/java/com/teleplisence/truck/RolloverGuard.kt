package com.teleplisence.truck

/**
 * Stops all input while the truck is on its side or upside down.
 *
 * Trips when the (low-passed) tilt stays above [TRIP_DEG] for [TRIP_MS], so a jump or a bump
 * doesn't. Releases only after it has stayed under [CLEAR_DEG] for [CLEAR_MS] *and* the
 * incoming throttle is back near zero, so a truck set back on its wheels with the trigger still
 * held doesn't lurch off.
 */
class RolloverGuard {
    @Volatile var tripped = false; private set
    private var overSince = -1L
    private var underSince = -1L

    /** [tiltDeg] from level, [throttle] of the frame about to go out (−1000..1000). True = block it. */
    @Synchronized
    fun update(tiltDeg: Double, now: Long, throttle: Int): Boolean {
        if (!tripped) {
            if (tiltDeg > TRIP_DEG) {
                if (overSince < 0) overSince = now
                if (now - overSince >= TRIP_MS) { tripped = true; underSince = -1L }
            } else overSince = -1L
        } else {
            if (tiltDeg < CLEAR_DEG) {
                if (underSince < 0) underSince = now
                if (now - underSince >= CLEAR_MS && kotlin.math.abs(throttle) <= THROTTLE_IDLE) { tripped = false; overSince = -1L }
            } else underSince = -1L
        }
        return tripped
    }

    companion object {
        const val TRIP_DEG = 60.0
        const val TRIP_MS = 300L
        const val CLEAR_DEG = 30.0
        const val CLEAR_MS = 1_000L
        const val THROTTLE_IDLE = 50   // of 1000

        /** The same frame with steering and throttle at neutral (flags kept), CRC redone. */
        fun neutral(f: ByteArray): ByteArray {
            val g = f.copyOf()
            g[2] = 0; g[3] = 0; g[4] = 0; g[5] = 0
            var crc = 0
            for (i in 0 until 7) crc = crc xor (g[i].toInt() and 0xFF)
            g[7] = crc.toByte()
            return g
        }
    }
}
