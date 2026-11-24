package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Test

class ClockSyncTest {
    @Test fun findsTheOffsetFromTheLeastDelayedMessages() {
        val c = ClockSync()
        // Remote clock 1000 ms behind; delays 5..40 ms, the shortest 5 ms
        val delays = listOf(30.0, 12.0, 5.0, 40.0, 22.0, 9.0, 33.0)
        var last = 0.0
        delays.forEachIndexed { k, d -> val remote = k * 100L; last = c.toLocal(remote, remote + 1000.0 + d) }
        // The last one (sent at 600, delay 33) maps to about 600 + 1000 + 5 (+ the allowed creep)
        assertEquals(1605.0, last, 1.0)
    }

    @Test fun unwrapsTheD500Counter() {
        val c = ClockSync(wrapMs = 30_000)
        c.toLocal(29_990, 50_000.0)
        val t = c.toLocal(10, 50_020.0) // wrapped: 20 ms later
        assertEquals(50_020.0, t, 0.5)
    }

    @Test fun rebootedXiaoUsesTheNewConnectionClock() {
        val c = ClockSync(wrapMs = 1L shl 32)
        c.toLocal(600_000, 900_000.0)
        c.reset() // BLE reconnect after a warm reset, with no five-second silence
        assertEquals(901_000.0, c.toLocal(100, 901_000.0), 0.01)
        assertEquals(901_200.0, c.toLocal(300, 901_200.0), 0.01)
    }

    @Test fun interleavedNotificationsAcrossMillisRolloverDoNotWrapTwice() {
        val wrap = 1L shl 32
        val c = ClockSync(wrapMs = wrap)
        c.toLocal(wrap - 10, 50_000.0)
        assertEquals(50_020.0, c.toLocal(10, 50_020.0), 0.01)
        assertEquals(49_995.0, c.toLocal(wrap - 15, 50_025.0), 0.01)
        assertEquals(50_040.0, c.toLocal(30, 50_040.0), 0.01)
    }
}
