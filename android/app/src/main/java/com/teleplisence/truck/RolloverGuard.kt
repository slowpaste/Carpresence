package com.teleplisence.truck

/**
 * Stops all input while the truck is on its side or upside down, and keeps it stopped until a
 * driver has acknowledged it.
 *
 *  - OK → FALLEN when the (low-passed) tilt stays above [TRIP_DEG] for [TRIP_MS], so a jump or a
 *    bump doesn't trip it.
 *  - FALLEN → WAIT_ACK once it has stayed under [CLEAR_DEG] (stably flat again) for [CLEAR_MS].
 *    Tipping past [CLEAR_DEG] again goes back to FALLEN.
 *  - WAIT_ACK → OK after a driver acknowledges ([ack]) *and* the incoming throttle is back near
 *    zero, so a truck set back on its wheels with the trigger still held doesn't lurch off.
 *
 * The brain pauses mapping while this isn't OK (and takes back what it mapped while falling).
 */
class RolloverGuard {
    enum class State { OK, FALLEN, WAIT_ACK }

    @Volatile var state = State.OK; private set
    val tripped get() = state != State.OK
    private var overSince = -1L
    private var underSince = -1L
    @Volatile private var acked = false
    // A driver overrode the guard: it doesn't trip again until the truck has been flat once
    @Volatile private var overridden = false

    /** [tiltDeg] from level, [throttle] of the frame about to go out (−1000..1000, 0 if none). True = block input. */
    @Synchronized
    fun update(tiltDeg: Double, now: Long, throttle: Int): Boolean {
        when (state) {
            State.OK -> {
                if (overridden) { if (tiltDeg < CLEAR_DEG) overridden = false; overSince = -1L }
                else if (tiltDeg > TRIP_DEG) {
                    if (overSince < 0) overSince = now
                    if (now - overSince >= TRIP_MS) { state = State.FALLEN; underSince = -1L; acked = false }
                } else overSince = -1L
            }
            State.FALLEN -> {
                if (tiltDeg < CLEAR_DEG) {
                    if (underSince < 0) underSince = now
                    if (now - underSince >= CLEAR_MS) state = State.WAIT_ACK
                } else underSince = -1L
            }
            State.WAIT_ACK -> {
                if (tiltDeg >= CLEAR_DEG) { state = State.FALLEN; underSince = -1L; acked = false }
                else if (acked && kotlin.math.abs(throttle) <= THROTTLE_IDLE) { state = State.OK; overSince = -1L; acked = false }
            }
        }
        return tripped
    }

    /** A driver confirms (safety course taken). Only counts once the truck is flat again. */
    @Synchronized
    fun ack(): Boolean {
        if (state != State.WAIT_ACK) return false
        acked = true
        return true
    }

    /** A driver takes control back whatever the tilt (cockpit: click outside the notice). */
    @Synchronized
    fun override() {
        state = State.OK; overSince = -1L; underSince = -1L; acked = false; overridden = true
    }

    /** Acknowledged, waiting only for the throttle to be released. */
    val waitingForThrottle get() = state == State.WAIT_ACK && acked

    companion object {
        const val TRIP_DEG = 70.0      // really over (on its side is 90°; steep climbs stay well under)
        const val TRIP_MS = 500L
        const val CLEAR_DEG = 35.0     // "on its wheels again" (generous: it may be set down on uneven ground)
        const val CLEAR_MS = 1_000L    // ... and stays so for this long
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
