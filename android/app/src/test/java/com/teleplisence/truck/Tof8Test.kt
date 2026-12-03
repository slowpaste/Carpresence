package com.teleplisence.truck

import org.junit.Assert.*
import org.junit.Test

class Tof8Test {
    @Test fun canonicalFrameKeepsEveryZoneAndTimestamp() {
        val b = ByteArray(202)
        b[0] = 0x54; b[1] = 0x38; b[2] = 1; b[3] = 42
        b[4] = 0x78; b[5] = 0x56; b[6] = 0x34; b[7] = 0x12
        b[8] = 0x70; b[9] = 0x17 // 6000 centidegrees
        for (i in 0..63) {
            val mm = 700 + i
            b[10 + i * 2] = (mm and 255).toByte(); b[11 + i * 2] = (mm shr 8).toByte()
            b[138 + i] = if (i == 9) 255.toByte() else 5
        }
        val f = BleLink.decodeTof8(b)!!
        assertEquals(42, f.getInt("seq")); assertEquals(0x12345678L, f.getLong("xiaoMs"))
        assertEquals(60.0, f.getDouble("fovDeg"), 0.001)
        assertEquals(700, f.getJSONArray("distancesMm").getInt(0))
        assertEquals(763, f.getJSONArray("distancesMm").getInt(63))
        assertEquals(255, f.getJSONArray("status").getInt(9))
    }
    @Test fun ignoresTruncatedOrUnknownFrames() {
        assertNull(BleLink.decodeTof8(ByteArray(201)))
        assertNull(BleLink.decodeTof8(ByteArray(202)))
    }
}
