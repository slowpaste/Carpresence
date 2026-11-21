package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SurroundingsTest {
    /** D500 angle (0.01°) for a truck direction (deg, CCW from forward): rel = −a + zeroYaw. */
    private fun d500(dirDeg: Double) = (((-(dirDeg - Math.toDegrees(Surroundings.ZERO_YAW_RAD))) % 360 + 360) % 360 * 100).toInt()

    private fun one(dirDeg: Double, mm: Int): Surroundings {
        val s = Surroundings()
        val a = IntArray(100) { d500(dirDeg) }
        val d = IntArray(100) { mm }
        s.onRevolution(a, d, 100)
        return s
    }

    @Test fun wallAheadLightsFrontOnly() {
        val s = one(0.0, 200) // 20 cm ahead of the lidar: front edge at 8.1 cm, lidar at −2.3 → ~9.6 cm
        assertEquals(0.096, s.clearanceAt(0.0), 0.01)
        assertTrue(s.clearanceAt(Math.PI) == Double.POSITIVE_INFINITY)
        assertTrue(s.clearanceAt(Math.PI / 2) == Double.POSITIVE_INFINITY)
    }

    @Test fun leftIsLeft() {
        val s = one(90.0, 150) // 15 cm to the left: side at 3.6 cm → ~11.4 cm
        assertEquals(0.114, s.clearanceAt(Math.toRadians(100.0)), 0.01)
        assertTrue(s.clearanceAt(-Math.PI / 2) == Double.POSITIVE_INFINITY)
    }

    @Test fun rightToF() {
        val s = Surroundings()
        s.onToF(255, 5, 255)
        val c = (-90..0 step 5).minOf { s.clearanceAt(Math.toRadians(it.toDouble())) }
        assertTrue("right ToF lights the right side: $c", c < 0.06)
        assertTrue(s.clearanceAt(Math.PI / 2) == Double.POSITIVE_INFINITY)
    }

    @Test fun frontBoardLightsAhead() {
        val s = Surroundings()
        s.onToF(255, 255, 255, 10)
        assertTrue("ahead: ${s.clearanceAt(0.0)}", s.clearanceAt(0.0) < 0.12)
        assertTrue(s.clearanceAt(Math.PI) == Double.POSITIVE_INFINITY)
    }

    @Test fun tiltPointsDownhill() {
        val s = Surroundings()
        // Nose down 30°: gravity has a forward component
        repeat(200) { s.onAccel(-9.81 * Math.sin(Math.toRadians(30.0)), 0.0, 9.81 * Math.cos(Math.toRadians(30.0))) }
        val (tilt, dir) = s.tilt()
        assertEquals(30.0, Math.toDegrees(tilt), 1.0)
        assertEquals(0.0, Math.toDegrees(dir), 5.0)
    }
}
