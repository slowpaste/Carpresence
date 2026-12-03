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

    @Test fun steadyLinkLowersTheMargin() {
        val p = ControlPacer()
        var t = 0L
        for (k in 0 until 300) { p.offer(frame(0, 0), sentAt = 1000 + t, now = 1010 + t + (k % 3)); t += 33 } // ±2 ms jitter, 10 s
        assertTrue("margin ${p.marginMs}", p.marginMs < 40)
        // Then a clumpy patch: back up at once
        p.offer(frame(0, 0), sentAt = 1000 + t, now = 1010 + t + 100)
        for (k in 0 until 9) { t += 33; p.offer(frame(0, 0), sentAt = 1000 + t, now = 1010 + t + 100) }
        assertTrue("margin ${p.marginMs}", p.marginMs >= 100)
    }

    @Test fun aBrainHiccupPlaysItsPlanThenStops() {
        val p = ControlPacer()
        val plan = ControlPacer.Plan(listOf(frame(100, 500), frame(200, 500), frame(300, 250), frame(300, 0)), 50)
        p.offer(frame(0, 500), 0, now = 0, plan = plan)
        assertEquals("not yet", 0, steer(p.tick(60)!!))
        assertEquals(100, steer(p.tick(99)!!))
        assertEquals(200, steer(p.tick(140)!!))
        val f3 = p.tick(160)!!
        assertEquals(300, steer(f3)); assertEquals(250, thr(f3))
        assertEquals(0, thr(p.tick(210)!!))
        val end = p.tick(900)!!
        assertEquals("no throttle after the plan", 0, thr(end)); assertEquals("steering held", 300, steer(end))
        assertTrue("valid CRC", BleLink.validControl(end))
        assertNull("then silent", p.tick(ControlPacer.STOP_MS + 20))
    }

    @Test fun theNextFrameOrADriverEndsThePlan() {
        val p = ControlPacer()
        val plan = ControlPacer.Plan(listOf(frame(500, 500), frame(500, 0)), 50)
        p.offer(frame(0, 500), 0, now = 0, plan = plan)
        p.tick(90)
        p.offer(frame(-200, 300), 0, now = 95) // a driver: no plan
        p.tick(280) // (500 to -200 takes two ticks at hand speed)
        val f = p.tick(300)!!
        assertEquals(-200, steer(f)); assertEquals("rides the gap as before", 300, thr(f))
        p.offer(frame(0, 500), 0, now = 310, plan = plan)
        val e = frame(0, 0, estop = true)
        p.offer(e, 0, now = 315)
        assertArrayEquals(e, p.tick(500))
    }

    @Test fun jumpsComeOutAtHandSpeed() {
        val p = ControlPacer()
        p.offer(frame(0, 0), 0, now = 0); p.tick(0)
        p.offer(frame(1000, 1000), 0, now = 1)
        val steps = (1..5).map { p.tick(it * 20L)!! }
        assertEquals(listOf(500, 1000, 1000), steps.take(3).map { steer(it) })
        assertEquals(listOf(333, 666, 999, 1000), steps.take(4).map { thr(it) })
        assertTrue(steps.all { BleLink.validControl(it) })
    }

    @Test fun easingOffAndReversingAreNotHeldBack() {
        val p = ControlPacer()
        p.offer(frame(0, 900), 0, now = 0); p.tick(0)
        p.offer(frame(0, 100), 0, now = 1)
        assertEquals("release at once", 100, thr(p.tick(20)!!))
        p.offer(frame(0, -900), 0, now = 21)
        assertEquals("through zero: cut first", 0, thr(p.tick(40)!!))
        assertEquals(-333, thr(p.tick(60)!!))
    }
}
