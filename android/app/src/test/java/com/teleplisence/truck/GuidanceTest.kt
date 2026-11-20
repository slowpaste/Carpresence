package com.teleplisence.truck

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class GuidanceTest {
    private fun frame(steer: Int, thr: Int, estop: Boolean = false): ByteArray {
        val b = ByteArray(8)
        b[0] = 0xA5.toByte()
        b[2] = (steer and 0xFF).toByte(); b[3] = (steer shr 8).toByte()
        b[4] = (thr and 0xFF).toByte(); b[5] = (thr shr 8).toByte()
        b[6] = (0x03 or if (estop) 0x04 else 0).toByte()
        return b
    }
    private fun deg(r: Double) = Math.toDegrees(r)

    @Test fun forwardRightPointsRight() {
        val g = Guidance(); g.onControlFrame(frame(1000, 500), "brain")
        assertEquals(-32.1, deg(g.output!!.phi), 0.5)
        assertEquals(0.5, g.output!!.strength, 1e-9)
        assertNull(g.input) // the brain's command is not operator input
    }

    @Test fun reverseRightGoesBackRight() {
        val g = Guidance(); g.onControlFrame(frame(1000, -400), "operator")
        assertEquals(-147.9, deg(g.output!!.phi), 0.5)
        assertEquals(g.output!!.phi, g.input!!.phi, 1e-9)
    }

    @Test fun estopClears() {
        val g = Guidance(); g.onControlFrame(frame(0, 800), "operator"); g.onControlFrame(frame(0, 800, estop = true), "operator")
        assertNull(g.output)
    }

    @Test fun goalAndPathBearings() {
        val g = Guidance()
        // Truck at (1, 1) facing +y (90°); goal at (0, 1) is to its left; path heads ahead first
        g.onBrainState(JSONObject("""{"type":"brain_state","data":{"pose":{"x":1,"y":1,"theta":${Math.PI / 2}},
            "goal":{"x":0,"y":1},"goalReached":false,
            "plannedPath":[{"x":1,"y":1.1},{"x":1,"y":1.4},{"x":0,"y":1.4}]}}"""))
        assertEquals(90.0, deg(g.goal!!.phi), 0.1)
        assertEquals(0.0, deg(g.path!!.phi), 0.1)
    }

    @Test fun driveIntentSteersFromCurvature() {
        val g = Guidance()
        g.onDriveIntent(JSONObject("""{"type":"drive","v":0.25,"k":-3.0}""")) // clockwise = right
        assert(g.input!!.phi < 0) { "right turn points right: ${g.input!!.phi}" }
        assertEquals(0.5, g.input!!.strength, 1e-9)
    }
}
