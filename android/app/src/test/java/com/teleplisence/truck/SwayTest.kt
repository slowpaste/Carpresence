package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

class SwayTest {
    private val g = 9.81
    private val pxPerM = 270 / 0.0254 // the NX1's ~270 dpi
    private val limit = 1e6           // unclamped: the true motion
    private fun pose(s: Sway) = s.pose(Sway.StrengthLevel.NORMAL, pxPerM, limit)
    private val noTurn = doubleArrayOf(0.0, 0.0, 0.0)
    /** Accelerometer reading with the cabin's top leaning toward +y by [roll] rad, plus a sideways push. */
    private fun f(roll: Double = 0.0, ay: Double = 0.0, ax: Double = 0.0) = doubleArrayOf(ax, -g * sin(roll) + ay, g * cos(roll))
    private fun run(s: Sway, secs: Double, f: DoubleArray, gyro: DoubleArray = noTurn) { repeat((secs / 0.016).toInt()) { s.step(0.016, f, gyro) } }

    @Test fun stillAndLevelStaysCentred() {
        val s = Sway(); run(s, 5.0, f())
        assertEquals(0f, pose(s).dxPx, 0.01f); assertEquals(0f, pose(s).dyPx, 0.01f)
    }

    @Test fun steadySlopeLeansSlightlyUphill() {
        // Parked with the top leaning toward +y (left side low): the driver holds a little to the right
        val roll = Math.toRadians(15.0)
        val s = Sway(); run(s, 6.0, f(roll))
        val head = s.headOffset()[1]
        assertTrue("uphill (−y) and modest: $head m", head < -0.02 && head > -0.08)
        assertTrue("picture to the right: ${pose(s).dxPx}", pose(s).dxPx > 5)
    }

    @Test fun bumpRollLeavesHeadBehindThenSettles() {
        // Level, then the cabin rolls 10° toward +y in 50 ms (a wheel dropping into a hole)
        val s = Sway(); run(s, 2.0, f())
        val target = Math.toRadians(10.0)
        var roll = 0.0
        repeat(3) { roll += target / 3; s.step(0.016, f(roll), doubleArrayOf(-(target / 0.048), 0.0, 0.0)) }
        val rightAfter = s.headOffset()[1]
        // Inertia: the head stays where it was, so against the cabin it is on the high side, by
        // nearly the whole roll (L·θ ≈ 10 cm), far more than gravity or the lean would put it
        assertTrue("head left behind: $rightAfter m", rightAfter < -0.06)
        run(s, 6.0, f(roll))
        val settled = s.headOffset()[1]
        assertTrue("settles to a small uphill lean: $settled m", settled < 0 && settled > rightAfter / 2)
    }

    @Test fun sidewaysJoltThrowsHeadTheOtherWay() {
        // The cabin is shoved toward +y (left): the head lags to the right, then comes back
        val s = Sway(); run(s, 1.0, f()); run(s, 0.1, f(ay = 6.0))
        assertTrue("head right: ${s.headOffset()[1]}", s.headOffset()[1] < -0.005)
        assertTrue("picture right: ${pose(s).dxPx}", pose(s).dxPx > 2)
        run(s, 6.0, f())
        assertEquals(0.0, s.headOffset()[1], 0.002)
    }

    @Test fun brakingThrowsHeadForward() {
        val s = Sway(); run(s, 1.0, f()); run(s, 0.2, f(ax = -5.0))
        assertTrue("head forward: ${s.headOffset()[0]}", s.headOffset()[0] > 0.005)
        assertTrue("picture up: ${pose(s).dyPx}", pose(s).dyPx < -2)
    }

    @Test fun yawOnsetLagsClockwise() {
        val s = Sway(); run(s, 1.0, f()); run(s, 0.08, f(), doubleArrayOf(0.0, 0.0, 2.0))
        assertTrue("rot ${pose(s).rotDeg}", pose(s).rotDeg > 0.2)
    }

    @Test fun offDoesNothing() {
        val s = Sway(); run(s, 0.2, f(ay = 5.0), doubleArrayOf(1.0, 1.0, 3.0))
        assertEquals(Sway.Pose(0f, 0f, 0f, 1f), s.pose(Sway.StrengthLevel.OFF, pxPerM, 30.0))
    }
}
