package com.teleplisence.truck

import org.junit.Assert.*
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder

class FrameStampTest {
    @Test fun ordinaryJpegDecoderAcceptsStampedImage() {
        val image = java.awt.image.BufferedImage(80, 50, java.awt.image.BufferedImage.TYPE_INT_RGB)
        val buffer = java.io.ByteArrayOutputStream()
        javax.imageio.ImageIO.write(image, "jpeg", buffer)
        val stamped = FrameStamp.encode(buffer.toByteArray(), 1_000_000_000, 1080.0, 2000.0, 1)
        val decoded = javax.imageio.ImageIO.read(java.io.ByteArrayInputStream(stamped))
        assertEquals(80, decoded.width); assertEquals(50, decoded.height)
    }
    @Test fun preservesJpegAndUsesExposureTime() {
        val jpeg = byteArrayOf(-1, -40, 11, 12, -1, -39)
        val out = FrameStamp.encode(jpeg, 1_000_000_000, 1080.0, 1700000000000.0, 42)
        val b = ByteBuffer.wrap(out).order(ByteOrder.BIG_ENDIAN)
        assertEquals(0xffef, b.getShort(2).toInt() and 65535)
        assertEquals(30, b.getShort(4).toInt())
        assertEquals(0x43505631, b.getInt(6))
        b.order(ByteOrder.LITTLE_ENDIAN)
        assertEquals(42, b.getInt(10)); assertEquals(1000.0, b.getDouble(14), 0.0)
        assertEquals(1699999999920.0, b.getDouble(22), 0.0)
        assertEquals(1, out[30].toInt())
        assertArrayEquals(jpeg.copyOfRange(2, jpeg.size), out.copyOfRange(34, out.size))
    }
    @Test fun unrelatedCameraClockIsMarkedApproximate() {
        val out = FrameStamp.encode(byteArrayOf(-1,-40,-1,-39), 90_000_000_000, 1000.0, 2000.0, 0)
        assertEquals(0, out[30].toInt())
        assertEquals(1000.0, ByteBuffer.wrap(out).order(ByteOrder.LITTLE_ENDIAN).getDouble(14), 0.0)
    }
}
