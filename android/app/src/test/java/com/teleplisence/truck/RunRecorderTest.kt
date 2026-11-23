package com.teleplisence.truck

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.nio.file.Files
import java.util.zip.GZIPInputStream
import java.util.zip.ZipInputStream

class RunRecorderTest {
    @Test fun recordsListsZipsAndDeletesARun() {
        val base = Files.createTempDirectory("runs").toFile()
        val rec = RunRecorder(base) { """{"ble":{"state":"READY"}}""" }
        val name = rec.start()!!
        assertTrue(rec.active)
        rec.text("""{"type":"lidar","a":[0,100],"d":[500,600]}""")
        rec.text("""{"type":"imu","data":{"gyro":{"z":0.1}}}""")
        rec.control(byteArrayOf(0xA5.toByte(), 7, 0, 0, 0, 0, 0x83.toByte(), 0), "operator")
        rec.frame(byteArrayOf(-1, -40, -1, -39)) // a (tiny) JPEG
        assertNotNull(rec.recordingJson())
        assertEquals(name, rec.stop())
        assertFalse(rec.active)

        val folder = File(base, "runs/$name")
        val lines = GZIPInputStream(File(folder, "events.jsonl.gz").inputStream()).bufferedReader().readLines()
        assertEquals(4, lines.size)
        assertTrue(lines[0].contains("\"m\":{\"type\":\"lidar\""))
        assertTrue(lines[2].contains("\"k\":\"control\",\"p\":[165,7,0,0,0,0,131,0]"))
        assertTrue(lines[3].contains("\"k\":\"frame\""))
        assertEquals(1, File(folder, "frames").listFiles()!!.size)
        val meta = org.json.JSONObject(File(folder, "meta.json").readText())
        assertTrue(meta.has("start") && meta.has("end"))
        assertEquals(1L, meta.getLong("frames"))

        val list = rec.list()
        assertEquals(1, list.length())
        assertEquals(name, list.getJSONObject(0).getString("name"))

        val entries = mutableListOf<String>()
        ZipInputStream(rec.zip(name)!!).use { z -> while (true) { val e = z.nextEntry ?: break; entries += e.name; z.readBytes() } }
        assertTrue(entries.contains("$name/events.jsonl.gz") && entries.contains("$name/meta.json") && entries.any { it.startsWith("$name/frames/") })

        assertFalse("bad names refused", rec.delete("../etc"))
        assertTrue(rec.delete(name))
        assertEquals(0, rec.list().length())
        base.deleteRecursively()
    }
}
