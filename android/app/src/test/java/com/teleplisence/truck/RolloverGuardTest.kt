package com.teleplisence.truck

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

    @Test fun onItsSideTripsAndStaysUntilUprightAndIdle() {
        val g = RolloverGuard()
        g.update(90.0, 0, 600)
        assertTrue("tripped", g.update(90.0, RolloverGuard.TRIP_MS, 600))
        // Righted, but the trigger is still held: stays blocked
        g.update(5.0, 1000, 600)
        assertTrue(g.update(5.0, 2500, 600))
        // Trigger released: clears
        assertFalse(g.update(5.0, 2600, 0))
    }

    @Test fun mustStayUprightForASecond() {
        val g = RolloverGuard()
        g.update(170.0, 0, 0); g.update(170.0, 400, 0)
        g.update(5.0, 1000, 0)
        assertTrue(g.update(5.0, 1500, 0))
        assertFalse(g.update(5.0, 2000, 0))
    }

    @Test fun neutralKeepsAValidFrame() {
        val f = byteArrayOf(0xA5.toByte(), 7, 0x10, 0x02, 0x20, 0x03, 0x83.toByte(), 0)
        var crc = 0; for (i in 0 until 7) crc = crc xor (f[i].toInt() and 0xFF); f[7] = crc.toByte()
        val n = RolloverGuard.neutral(f)
        assertTrue(BleLink.validControl(n))
        assertTrue(n[2].toInt() == 0 && n[3].toInt() == 0 && n[4].toInt() == 0 && n[5].toInt() == 0 && n[6] == f[6])
    }
}
