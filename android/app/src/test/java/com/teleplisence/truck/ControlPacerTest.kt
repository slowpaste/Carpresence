package com.teleplisence.truck

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ControlPacerTest {
    /** A valid control frame: steering and throttle (−1000..1000), armed, optional E-STOP. */
    private fun frame(steer: Int, thr: Int, estop: Boolean = false): ByteArray {
        val b = ByteArray(8)
        b[0] = 0xA5.toByte(); b[1] = 1
        b[2] = steer.toByte(); b[3] = (steer shr 8).toByte()
        b[4] = thr.toByte(); b[5] = (thr shr 8).toByte()
        b[6] = (0x01 or (if (estop) 0x04 else 0)).toByte()
        var crc = 0
        for (i in 0 until 7) crc = crc xor (b[i].toInt() and 0xFF)
        b[7] = crc.toByte()
        return b
    }
    private fun steer(f: ByteArray) = ((f[2].toInt() and 0xFF) or (f[3].toInt() shl 8)).toShort().toInt()
    private fun thr(f: ByteArray) = ((f[4].toInt() and 0xFF) or (f[5].toInt() shl 8)).toShort().toInt()

    @Test fun clumpedFramesComeOutEvenlySpaced() {
        val p = ControlPacer()
        // Sent every 33 ms with steering 0, 100, 200, ...; frame 0 arrives quickly (sets the base),
        // frames 1-5 are held up and arrive together at 200 ms
        p.offer(frame(0, 500), sentAt = 1000, now = 1010)
        for (k in 1..5) p.offer(frame(k * 100, 500), sentAt = 1000L + 33 * k, now = 1210)
        // Played at sentAt + 10 (base) + 120 = 1130 + 33k: frames 1-2 are already due on arrival
        // (the newer wins), 3-5 then step out ~33 ms apart instead of all at once
        val seen = mutableListOf<Pair<Long, Int>>()
        var t = 1210L
        while (t <= 1400) { p.tick(t)?.let { val s = steer(it); if (seen.lastOrNull()?.second != s) seen.add(t to s) }; t += 10 }
        assertEquals(listOf(200, 300, 400, 500), seen.map { it.second })
        val times = seen.map { it.first }
        assertTrue("spread out: $times", times.zipWithNext().all { (a, b) -> b - a in 20..50 })
    }

    @Test fun shortGapKeepsSendingTheLastCommand() {
        val p = ControlPacer()
        p.offer(frame(300, 600), 0, now = 0)
        val f = p.tick(200)!!
        assertEquals(300, steer(f)); assertEquals(600, thr(f))
    }

    @Test fun longGapFadesThrottleButHoldsSteering() {
        val p = ControlPacer()
        p.offer(frame(-700, 800), 0, now = 0)
        assertEquals("held in full", 800, thr(p.tick(ControlPacer.HOLD_MS)!!))
        val mid = p.tick((ControlPacer.HOLD_MS + ControlPacer.FADE_END_MS) / 2)!!
        assertEquals(-700, steer(mid)); assertEquals(400, thr(mid))
        assertTrue("valid CRC", BleLink.validControl(mid))
        val f = p.tick(ControlPacer.FADE_END_MS + 20)!!
        assertEquals(-700, steer(f)); assertEquals(0, thr(f))
        assertTrue("valid CRC", BleLink.validControl(f))
        assertNull("then silent", p.tick(ControlPacer.STOP_MS + 20))
    }

    @Test fun estopGoesOutAtOnce() {
        val p = ControlPacer()
        p.offer(frame(0, 900), sentAt = 1000, now = 1005)
        p.tick(1005)
        val e = frame(0, 0, estop = true)
        p.offer(e, sentAt = 1040, now = 1045)
        assertArrayEquals(e, p.tick(1046))
    }

    @Test fun veryLateFrameGoesOutOnArrival() {
        val p = ControlPacer()
        p.offer(frame(0, 0), sentAt = 1000, now = 1010)   // base 10 ms
        p.offer(frame(400, 0), sentAt = 1033, now = 1500) // 467 ms in transit
        assertEquals(400, steer(p.tick(1500)!!))
    }
}
