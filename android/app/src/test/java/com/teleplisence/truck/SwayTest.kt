package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SwayTest {
    private val pxPerM = 400 / 0.0254 // a 400 dpi screen
    private val margin = 30.0
    private fun run(s: Sway, secs: Double, f: DoubleArray?, yaw: Double = 0.0) { repeat((secs / 0.016).toInt()) { s.step(0.016, f, yaw) } }
    private fun pose(s: Sway) = s.pose(Sway.StrengthLevel.NORMAL, pxPerM, margin)

    @Test fun pullingAwayPushesPictureDown() {
        val s = Sway(); run(s, 0.15, doubleArrayOf(3.0, 0.0, 9.81))
        assertTrue("dy ${pose(s).dyPx}", pose(s).dyPx > 3)
        assertEquals(0f, pose(s).dxPx, 0.5f)
    }

    @Test fun leftTurnPushesPictureRight() {
        // Turning left: the centripetal force points left (+y); the picture swings out to the right
        val s = Sway(); run(s, 0.15, doubleArrayOf(0.0, 3.0, 9.81))
        assertTrue("dx ${pose(s).dxPx}", pose(s).dxPx > 3)
    }

    @Test fun settlesBackAndStaysInMargin() {
        val s = Sway(); run(s, 0.2, doubleArrayOf(20.0, -20.0, 30.0))
        val p = pose(s)
        assertTrue(kotlin.math.abs(p.dxPx) <= margin * 0.6 && kotlin.math.abs(p.dyPx) <= margin * 0.6)
        assertTrue(p.zoom in 0.97f..1.03f)
        run(s, 3.0, doubleArrayOf(0.0, 0.0, 9.81))
        assertEquals(0f, pose(s).dxPx, 0.3f); assertEquals(0f, pose(s).dyPx, 0.3f)
    }

    @Test fun yawOnsetLagsClockwise() {
        val s = Sway(); run(s, 0.08, doubleArrayOf(0.0, 0.0, 9.81), yaw = 2.0) // starting to turn left (CCW)
        assertTrue("rot ${pose(s).rotDeg}", pose(s).rotDeg > 0.2)
        run(s, 3.0, doubleArrayOf(0.0, 0.0, 9.81), yaw = 2.0) // steady turn: recentred
        assertEquals(0f, pose(s).rotDeg, 0.05f)
    }

    @Test fun offDoesNothing() {
        val s = Sway(); run(s, 0.2, doubleArrayOf(5.0, 5.0, 15.0), 3.0)
        assertEquals(Sway.Pose(0f, 0f, 0f, 1f), s.pose(Sway.StrengthLevel.OFF, pxPerM, margin))
    }
}
