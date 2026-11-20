package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SwayTest {
    private val pxPerM = 400 / 0.0254 // a 400 dpi screen
    private val margin = 200.0
    private fun run(s: Sway, secs: Double, f: DoubleArray?, yaw: Double = 0.0) { repeat((secs / 0.016).toInt()) { s.step(0.016, f, yaw) } }
    private fun pose(s: Sway) = s.pose(Sway.StrengthLevel.NORMAL, pxPerM, margin)

    @Test fun pullingAwayMovesPictureUp() { // mirrored, as it looks right on the truck
        val s = Sway(); run(s, 0.15, doubleArrayOf(3.0, 0.0, 9.81))
        assertTrue("dy ${pose(s).dyPx}", pose(s).dyPx < -3)
        assertEquals(0f, pose(s).dxPx, 0.5f)
    }

    @Test fun sidewaysIsMirrored() {
        // +y specific force: the picture goes screen-left. The opposite of the first version, which
        // moved with a push on the truck; this direction was checked by hand on the real phone
        val s = Sway(); run(s, 0.15, doubleArrayOf(0.0, 3.0, 9.81))
        assertTrue("dx ${pose(s).dxPx}", pose(s).dxPx < -3)
    }

    @Test fun settlesBackAndStaysInMargin() {
        val s = Sway(); run(s, 0.2, doubleArrayOf(20.0, -20.0, 30.0))
        val p = pose(s)
        assertTrue(kotlin.math.abs(p.dxPx) <= margin && kotlin.math.abs(p.dyPx) <= margin)
        assertTrue(p.zoom in 0.9f..1.1f)
        run(s, 3.0, doubleArrayOf(0.0, 0.0, 9.81))
        assertEquals(0f, pose(s).dxPx, 0.3f); assertEquals(0f, pose(s).dyPx, 0.3f)
    }

    @Test fun yawOnsetLagsClockwise() {
        val s = Sway(); run(s, 0.08, doubleArrayOf(0.0, 0.0, 9.81), yaw = 2.0) // starting to turn left (CCW)
        assertTrue("rot ${pose(s).rotDeg}", pose(s).rotDeg < -0.2)
        run(s, 3.0, doubleArrayOf(0.0, 0.0, 9.81), yaw = 2.0) // steady turn: recentred
        assertEquals(0f, pose(s).rotDeg, 0.05f)
    }

    @Test fun offDoesNothing() {
        val s = Sway(); run(s, 0.2, doubleArrayOf(5.0, 5.0, 15.0), 3.0)
        assertEquals(Sway.Pose(0f, 0f, 0f, 1f), s.pose(Sway.StrengthLevel.OFF, pxPerM, margin))
    }
}
