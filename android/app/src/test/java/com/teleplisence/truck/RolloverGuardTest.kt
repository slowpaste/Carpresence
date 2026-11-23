package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class RolloverGuardTest {

    @Test fun briefSpikeDoesNotTrip() {
        val g = RolloverGuard()
        assertFalse(g.update(80.0, 0, 600))
        assertFalse(g.update(80.0, 200, 600))
        assertFalse(g.update(10.0, 250, 600))
        assertFalse(g.update(80.0, 400, 600))
    }

    @Test fun fallenStaysBlockedUntilFlatAcknowledgedAndIdle() {
        val g = RolloverGuard()
        g.update(90.0, 0, 0)
        assertTrue("tripped", g.update(90.0, RolloverGuard.TRIP_MS, 0))
        assertEquals(RolloverGuard.State.FALLEN, g.state)
        assertFalse("no ack while still on its side", g.ack())
        // Set back down: flat, but only stable after CLEAR_MS
        g.update(5.0, 1000, 0)
        g.update(5.0, 1000 + RolloverGuard.CLEAR_MS - 100, 0); assertEquals(RolloverGuard.State.FALLEN, g.state)
        g.update(5.0, 1000 + RolloverGuard.CLEAR_MS, 0)
        assertEquals(RolloverGuard.State.WAIT_ACK, g.state)
        // Flat for a long time but nobody acknowledged: still blocked
        assertTrue(g.update(5.0, 60_000, 0))
        assertTrue(g.ack())
        // Acknowledged with the trigger held: waits for it to be released
        assertTrue(g.update(5.0, 60_020, 600))
        assertTrue(g.waitingForThrottle)
        assertFalse(g.update(5.0, 60_040, 0))
        assertEquals(RolloverGuard.State.OK, g.state)
    }

    @Test fun tippingAgainBeforeTheAckStartsOver() {
        val g = RolloverGuard()
        g.update(170.0, 0, 0); g.update(170.0, RolloverGuard.TRIP_MS + 100, 0)
        g.update(3.0, 1000, 0); g.update(3.0, 1000 + RolloverGuard.CLEAR_MS, 0)
        assertEquals(RolloverGuard.State.WAIT_ACK, g.state)
        g.update(60.0, 3000, 0)
        assertEquals(RolloverGuard.State.FALLEN, g.state)
        assertFalse(g.ack())
    }

    @Test fun overrideGivesControlBackWhileStillTipped() {
        val g = RolloverGuard()
        g.update(170.0, 0, 0); g.update(170.0, RolloverGuard.TRIP_MS + 100, 0)
        assertEquals(RolloverGuard.State.FALLEN, g.state)
        g.override()
        assertFalse(g.update(170.0, 1000, 600))
        assertFalse(g.update(170.0, 5000, 600)) // doesn't trip again while it's still over
        g.update(3.0, 6000, 0)                  // upright once: armed again
        g.update(170.0, 7000, 0)
        assertTrue(g.update(170.0, 7000 + RolloverGuard.TRIP_MS, 0))
    }

    @Test fun neutralKeepsAValidFrame() {
        val f = byteArrayOf(0xA5.toByte(), 7, 0x10, 0x02, 0x20, 0x03, 0x83.toByte(), 0)
        var crc = 0; for (i in 0 until 7) crc = crc xor (f[i].toInt() and 0xFF); f[7] = crc.toByte()
        val n = RolloverGuard.neutral(f)
        assertTrue(BleLink.validControl(n))
        assertTrue(n[2].toInt() == 0 && n[3].toInt() == 0 && n[4].toInt() == 0 && n[5].toInt() == 0 && n[6] == f[6])
    }
}
