package com.teleplisence.truck

/**
 * Maps another device's clock (the D500's packet stamps, the XIAO's millis) onto the phone's
 * sensor clock (SystemClock.elapsedRealtimeNanos, the same base as the IMU's SensorEvent times).
 *
 * Each message gives `arrival − remote` = offset + transport delay. The smallest of those is the
 * best guess of the offset (the message that was delayed least); it is allowed to creep up slowly
 * ([DRIFT_MS_PER_S], for crystal drift) so one lucky sample doesn't pin it forever.
 * [wrapMs] unwraps counters that roll over (D500: 30 000 ms; XIAO: 2^32 ms).
 */
class ClockSync(private val wrapMs: Long = 0L) {
    private var offsetMs = Double.NaN
    private var lastArrivalMs = 0.0
    private var lastRaw = -1L
    private var wrapBase = 0L

    /** A reconnected device may have rebooted; its old clock offset no longer applies. */
    @Synchronized
    fun reset() {
        offsetMs = Double.NaN
        lastArrivalMs = 0.0
        lastRaw = -1L
        wrapBase = 0L
    }

    /** Local (phone sensor clock) time in ms for a remote stamp that arrived at [arrivalMs]. */
    @Synchronized
    fun toLocal(remoteRaw: Long, arrivalMs: Double): Double {
        var remote = remoteRaw
        if (wrapMs > 0) {
            remote = remoteRaw + wrapBase
            if (lastRaw >= 0 && remoteRaw < lastRaw - wrapMs / 2) remote += wrapMs
            else if (lastRaw >= 0 && remoteRaw > lastRaw + wrapMs / 2 && wrapBase >= wrapMs) remote -= wrapMs
            // A delayed packet from the previous epoch must not advance the wrap twice.
            if (lastRaw < 0 || remote >= wrapBase + lastRaw) {
                wrapBase = remote - remoteRaw
                lastRaw = remoteRaw
            }
        }
        val sample = arrivalMs - remote
        offsetMs = if (offsetMs.isNaN() || arrivalMs - lastArrivalMs > 5_000) sample
        else minOf(offsetMs + (arrivalMs - lastArrivalMs) / 1000.0 * DRIFT_MS_PER_S, sample)
        lastArrivalMs = arrivalMs
        return remote + offsetMs
    }

    /** Current transport delay estimate for a message stamped [remote] arriving at [arrivalMs] (ms). */
    val offset get() = offsetMs

    companion object {
        const val DRIFT_MS_PER_S = 0.2
        fun nowMs() = android.os.SystemClock.elapsedRealtimeNanos() / 1e6
    }
}
