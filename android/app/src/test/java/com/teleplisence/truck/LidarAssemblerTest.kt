package com.teleplisence.truck

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** Feeds the assembler notifications shaped exactly like the firmware's (5 LD packets each). */
class LidarAssemblerTest {
    // 4500 points/s at 10 rev/s: 450 points per turn (the real D500 gives ~500), 0.8° apart
    private val stepCdeg = 80
    private fun distAt(cdeg: Int) = 500 + cdeg / 20 // mm, unique per angle so we can check placement

    private fun packet(startCdeg: Int): ByteArray {
        val b = ByteArray(42)
        fun put16(o: Int, v: Int) { b[o] = (v and 0xFF).toByte(); b[o + 1] = ((v shr 8) and 0xFF).toByte() }
        put16(0, 3600) // 3600 deg/s = 10 rev/s
        put16(2, startCdeg % 36000)
        for (k in 0 until 12) {
            val ang = (startCdeg + k * stepCdeg) % 36000
            put16(4 + k * 3, distAt(ang)); b[6 + k * 3] = 200.toByte()
        }
        put16(40, (startCdeg + 11 * stepCdeg) % 36000)
        return b
    }

    @Test fun assemblesWholeRevolutionsAcrossTheZeroCrossing() {
        val out = mutableListOf<JSONObject>()
        val asm = LidarAssembler { out.add(JSONObject(it)) }
        // Start mid-turn (as after power-up), run ~3.2 turns
        var start = 20000
        var seq = 0
        repeat(120 / 5) {
            val n = ByteArray(3 + 5 * 42)
            n[0] = 0x4C; n[1] = (seq++ and 0xFF).toByte(); n[2] = 5
            for (p in 0 until 5) { packet(start).copyInto(n, 3 + p * 42); start += 12 * stepCdeg }
            asm.onNotify(n)
        }
        // First (partial) turn is emitted too once it is long enough; then whole turns
        assertTrue("expected at least 2 revolutions, got ${out.size}", out.size >= 2)
        val full = out[1]
        val a = full.getJSONArray("a"); val d = full.getJSONArray("d")
        assertTrue("points per turn ${a.length()}", a.length() in 440..460)
        assertEquals(60, full.getInt("rpm") / 10) // 600 rpm
        var wraps = 0
        for (k in 0 until a.length()) {
            val ang = a.getInt(k)
            assertTrue(ang in 0 until 36000)
            assertEquals("distance at ${ang}", distAt(ang).toDouble(), d.getInt(k).toDouble(), 1.0)
            if (k > 0 && ang < a.getInt(k - 1)) wraps++
        }
        // The packet straddling 0° stays with the turn it started in: at most one wrap, at the very end
        assertTrue("wraps $wraps", wraps <= 1)
        // Consecutive turns don't overlap: the next turn starts after this one's last angle
        val next = out[2].getJSONArray("a")
        assertTrue(next.getInt(0) > a.getInt(a.length() - 1))
        assertEquals(0, asm.lostBatches)
    }

    @Test fun readsStampedPacketsFromNewerFirmware() {
        val out = mutableListOf<JSONObject>()
        val asm = LidarAssembler { out.add(JSONObject(it)) }
        var start = 0
        var stamp = 29_900 // wraps at 30 000 during the run
        repeat(120 / 5) { s ->
            val n = ByteArray(3 + 5 * 44)
            n[0] = 0x4C; n[1] = s.toByte(); n[2] = 5
            for (p in 0 until 5) {
                packet(start).copyInto(n, 3 + p * 44)
                n[3 + p * 44 + 42] = (stamp and 0xFF).toByte(); n[3 + p * 44 + 43] = ((stamp shr 8) and 0xFF).toByte()
                start += 12 * stepCdeg; stamp = (stamp + 3) % 30_000
            }
            asm.onNotify(n)
        }
        assertTrue(out.size >= 2)
        val full = out[1]
        assertEquals("ble-stamped", full.getString("clk"))
        assertEquals(0.1, full.getDouble("dur"), 1e-6)
        val a = full.getJSONArray("a"); val d = full.getJSONArray("d")
        assertTrue("points per turn ${a.length()}", a.length() in 440..460)
        for (k in 0 until a.length()) assertEquals(distAt(a.getInt(k)).toDouble(), d.getInt(k).toDouble(), 1.0)
    }

    @Test fun countsLostBatches() {
        val asm = LidarAssembler { }
        for (s in listOf(0, 1, 4)) asm.onNotify(byteArrayOf(0x4C, s.toByte(), 0))
        assertEquals(2, asm.lostBatches)
    }
}
