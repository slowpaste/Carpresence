package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SwayTest {
    private val pxPerM = 400 / 0.0254 // a 400 dpi screen
    private val limit = 200.0
    private fun run(s: Sway, secs: Double, a: DoubleArray?, yaw: Double = 0.0) { repeat((secs / 0.016).toInt()) { s.step(0.016, a, yaw) } }
    private fun pose(s: Sway) = s.pose(Sway.StrengthLevel.NORMAL, pxPerM, limit)
    private val still = doubleArrayOf(0.0, 0.0, 0.0)

    /** A shove to the left (from the right): accelerate, then stop just as sharply. */
    private fun shoveLeft(s: Sway) { run(s, 0.1, doubleArrayOf(0.0, 4.0, 0.0)); run(s, 0.1, doubleArrayOf(0.0, -4.0, 0.0)) }

    @Test fun shoveLeavesPictureBehind() {
        val s = Sway(); shoveLeft(s)
        fun pose(s: Sway) = s.pose(Sway.StrengthLevel.NORMAL, pxPerM, 1e6) // unclamped: the true motion
        // The phone moved left; the picture stayed where the phone was: to the right on the screen
        assertTrue("dx ${pose(s).dxPx}", pose(s).dxPx > 5)
        // ...and eases back with at most a small settle past centre (not flung the other way)
        val after = pose(s).dxPx
        var minDx = Float.MAX_VALUE
        repeat(300) { s.step(0.016, still, 0.0); minDx = minOf(minDx, pose(s).dxPx) }
        assertTrue("overshoot $minDx after $after", minDx > -0.25f * after)
        assertEquals(0f, pose(s).dxPx, 0.05f * after) // a slow tail, gone in a few more seconds
        repeat(600) { s.step(0.016, still, 0.0) }
        assertEquals(0f, pose(s).dxPx, 1f)
    }

    @Test fun pullingAwayLeavesPictureBehind() {
        val s = Sway(); run(s, 0.15, doubleArrayOf(3.0, 0.0, 0.0))
        assertTrue("dy ${pose(s).dyPx}", pose(s).dyPx > 3) // forward motion: picture drops back (down)
        assertEquals(0f, pose(s).dxPx, 0.5f)
    }

    @Test fun staysWithinLimit() {
        val s = Sway(); run(s, 0.3, doubleArrayOf(30.0, -30.0, 30.0))
        val p = pose(s)
        assertTrue(kotlin.math.abs(p.dxPx) <= limit && kotlin.math.abs(p.dyPx) <= limit)
        assertTrue(p.zoom in 0.9f..1.1f)
    }

    @Test fun stillPhoneDoesNotDrift() {
        val s = Sway(); run(s, 5.0, doubleArrayOf(0.05, -0.05, 0.05))
        assertEquals(0f, pose(s).dxPx, 0.01f); assertEquals(0f, pose(s).dyPx, 0.01f)
    }

    @Test fun yawOnsetLagsClockwise() {
        val s = Sway(); run(s, 0.15, still, yaw = 2.0) // starting to turn left (CCW)
        assertTrue("rot ${pose(s).rotDeg}", pose(s).rotDeg > 0.5)
        run(s, 12.0, still, yaw = 2.0) // steady turn: straightens up
        assertEquals(0f, pose(s).rotDeg, 0.1f)
    }

    @Test fun offDoesNothing() {
        val s = Sway(); run(s, 0.2, doubleArrayOf(5.0, 5.0, 5.0), 3.0)
        assertEquals(Sway.Pose(0f, 0f, 0f, 1f), s.pose(Sway.StrengthLevel.OFF, pxPerM, limit))
    }
}
