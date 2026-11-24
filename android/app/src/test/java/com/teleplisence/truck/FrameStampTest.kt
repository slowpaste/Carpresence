package com.teleplisence.truck

import org.junit.Assert.*
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder

class FrameStampTest {
    @Test fun ordinaryJpegDecoderAcceptsStampedImage() {
        // Android's unit-test compile classpath has no AWT/ImageIO types. Use a
        // fixed valid JPEG and reflectively invoke the host-only JDK decoder.
        val jpeg = java.util.Base64.getMimeDecoder().decode("""
/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0a
HBwgJC4nICIsIxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/2wBDAQkJCQwLDBgNDRgyIRwhMjIyMjIy
MjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjL/wAARCAAyAFADASIA
AhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQA
AAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWm
p6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEA
AwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSEx
BhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElK
U1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3
uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD5/ooo
oAKKKKACiiigAooooAKKKKACiiigAooooAKKKKACiiigAooooAKKKKACiiigAooooAKKKKACiiig
AooooAKKKKACiiigAooooAKKKKAP/9k=
        """)
        val stamped = FrameStamp.encode(jpeg, 1_000_000_000, 1080.0, 2000.0, 1)
        val decoder = Class.forName("javax.imageio.ImageIO")
        val decoded = requireNotNull(decoder.getMethod("read", java.io.InputStream::class.java)
            .invoke(null, java.io.ByteArrayInputStream(stamped)))
        assertEquals(80, decoded.javaClass.getMethod("getWidth").invoke(decoded) as Int)
        assertEquals(50, decoded.javaClass.getMethod("getHeight").invoke(decoded) as Int)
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
