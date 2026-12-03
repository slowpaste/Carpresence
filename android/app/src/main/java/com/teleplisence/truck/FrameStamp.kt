package com.teleplisence.truck

import java.nio.ByteBuffer
import java.nio.ByteOrder

/** JPEG APP15 exposure stamp: CPV1, sequence, sensor/epoch milliseconds, exposure-valid flag.
 * Remains an ordinary JPEG for old clients. Recording keeps the original JPEG and sensorNs.
 */
object FrameStamp {
    fun encode(jpeg: ByteArray, sensorNs: Long, arrivalSensorMs: Double, arrivalEpochMs: Double, seq: Int): ByteArray {
        if (jpeg.size < 2 || jpeg[0] != 0xff.toByte() || jpeg[1] != 0xd8.toByte()) return jpeg
        val measuredMs = sensorNs / 1e6
        // Some cameras use an unrelated timestamp base. Do not silently call that exposure time.
        val exposure = sensorNs > 0 && arrivalSensorMs - measuredMs in 0.0..2000.0
        val captureMs = if (exposure) measuredMs else arrivalSensorMs
        val out = ByteArray(jpeg.size + 32)
        out[0] = jpeg[0]; out[1] = jpeg[1]
        val b = ByteBuffer.wrap(out).order(ByteOrder.BIG_ENDIAN)
        b.putShort(2, 0xffef.toShort()); b.putShort(4, 30)
        b.putInt(6, 0x43505631)
        b.order(ByteOrder.LITTLE_ENDIAN)
        b.putInt(10, seq); b.putDouble(14, captureMs)
        b.putDouble(22, arrivalEpochMs - (arrivalSensorMs - captureMs))
        out[30] = if (exposure) 1 else 0
        System.arraycopy(jpeg, 2, out, 34, jpeg.size - 2)
        return out
    }
}
