package com.teleplisence.truck

import android.util.Log
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedWriter
import java.io.File
import java.io.InputStream
import java.io.OutputStream
import java.io.OutputStreamWriter
import java.io.PipedInputStream
import java.io.PipedOutputStream
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.zip.GZIPOutputStream
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

/**
 * Raw sensor log of a run, started and ended by hand from the cockpit (run_start / run_stop), for
 * replaying the drive offline through the mapping code. One folder per run under
 * <app files>/runs/<name>/:
 *
 *   events.jsonl.gz  one JSON object per line, `t` = phone clock (ms):
 *                      {"t":…,"m":<message>}   lidar revolutions, IMU, ESP32 telemetry, brain_state
 *                                              (exactly as they went out on the hub)
 *                      {"t":…,"k":"control","p":[8 bytes],"from":"operator"|"brain"}
 *                      {"t":…,"k":"frame","f":"frames/<t>.jpg","ts":<camera exposure, s>}
 *                    Sensor messages also carry their own `t` (s) on the phone's sensor clock
 *                    (elapsedRealtime: IMU, lidar revolutions, XIAO telemetry, camera `ts`);
 *                    meta.json's `sensorClockS` pairs it with the wall clock.
 *   frames/<t>.jpg   camera frames (at most FRAME_HZ)
 *   meta.json        phone status (calibration, versions, BLE…) at the start and the end
 *
 * Writing happens on its own thread from a bounded queue: if storage can't keep up, frames are
 * dropped first (counted), sensor lines only when the queue is full. A run ends by itself after
 * MAX_S, and the oldest runs are deleted to keep the folder under MAX_TOTAL_BYTES.
 */
class RunRecorder(baseDir: File, private val statusJson: () -> String) {
    private val dir = File(baseDir, "runs").apply { mkdirs() }
    private val queue = ArrayBlockingQueue<Item>(4000)
    @Volatile private var run: Run? = null
    private var lastFrameMs = 0L
    @Volatile private var autoStopping = false

    private sealed class Item {
        class Line(val text: String) : Item()
        class Frame(val t: Long, val sensorNs: Long, val jpeg: ByteArray) : Item()
        object End : Item()
    }

    private class Run(val name: String, val folder: File, val startMs: Long) {
        var bytes = 0L
        var lines = 0L
        var frames = 0L
        var dropped = 0L
        lateinit var out: BufferedWriter
        lateinit var thread: Thread
    }

    val active get() = run != null

    @Synchronized
    fun start(): String? {
        if (run != null) return run?.name
        prune(keepFree = true)
        val name = "run-" + SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date())
        val folder = File(dir, name).apply { mkdirs() }
        File(folder, "frames").mkdirs()
        val r = Run(name, folder, System.currentTimeMillis())
        r.out = BufferedWriter(OutputStreamWriter(GZIPOutputStream(File(folder, "events.jsonl.gz").outputStream(), 1 shl 16), Charsets.UTF_8), 1 shl 16)
        writeMeta(r, "start")
        queue.clear()
        r.thread = Thread({ writer(r) }, "run-recorder").apply { isDaemon = true; start() }
        run = r
        Log.i(TAG, "recording $name")
        return name
    }

    @Synchronized
    fun stop(): String? {
        val r = run ?: return null
        run = null
        queue.offer(Item.End, 2, TimeUnit.SECONDS)
        r.thread.join(5000)
        writeMeta(r, "end")
        Log.i(TAG, "recorded ${r.name}: ${r.lines} lines, ${r.frames} frames, ${r.dropped} dropped, ${r.bytes / 1_000_000} MB")
        prune(keepFree = false)
        return r.name
    }

    /** A text message as it went out on the hub (JSON). */
    fun text(msg: String) {
        val r = run ?: return
        val t = System.currentTimeMillis()
        if (t - r.startMs > MAX_S * 1000) { if (!autoStopping) { autoStopping = true; Thread { stop(); autoStopping = false }.start() }; return }
        if (!queue.offer(Item.Line("{\"t\":$t,\"m\":$msg}"))) r.dropped++
    }

    fun control(packet: ByteArray, from: String) {
        val r = run ?: return
        val p = packet.joinToString(",") { (it.toInt() and 0xFF).toString() }
        if (!queue.offer(Item.Line("{\"t\":${System.currentTimeMillis()},\"k\":\"control\",\"p\":[$p],\"from\":\"$from\"}"))) r.dropped++
    }

    fun frame(jpeg: ByteArray, sensorNs: Long = 0L) {
        val r = run ?: return
        val t = System.currentTimeMillis()
        if (t - lastFrameMs < 1000 / FRAME_HZ) return
        // Frames go first when the writer falls behind: keep room for sensor lines
        if (queue.remainingCapacity() < 1000 || !queue.offer(Item.Frame(t, sensorNs, jpeg))) { r.dropped++; return }
        lastFrameMs = t
    }

    private fun writer(r: Run) {
        try {
            while (true) {
                when (val it = queue.take()) {
                    is Item.End -> break
                    is Item.Line -> { r.out.write(it.text); r.out.write("\n"); r.lines++; r.bytes += it.text.length + 1 }
                    is Item.Frame -> {
                        val f = "frames/${it.t}.jpg"
                        File(r.folder, f).writeBytes(it.jpeg)
                        val ts = if (it.sensorNs > 0) ",\"ts\":${it.sensorNs / 1e9}" else ""
                        val line = "{\"t\":${it.t},\"k\":\"frame\",\"f\":\"$f\"$ts}"
                        r.out.write(line); r.out.write("\n")
                        r.frames++; r.bytes += it.jpeg.size + line.length + 1
                    }
                }
            }
        } catch (e: Exception) {
            Log.w(TAG, "recording stopped: ${e.message}")
        } finally {
            runCatching { r.out.close() }
        }
    }

    private fun writeMeta(r: Run, phase: String) {
        val f = File(r.folder, "meta.json")
        val meta = runCatching { JSONObject(f.readText()) }.getOrDefault(JSONObject().put("name", r.name).put("format", 1))
        meta.put(phase, JSONObject().put("t", System.currentTimeMillis()).put("sensorClockS", android.os.SystemClock.elapsedRealtimeNanos() / 1e9).put("status", runCatching { JSONObject(statusJson()) }.getOrDefault(JSONObject())))
        if (phase == "end") meta.put("lines", r.lines).put("frames", r.frames).put("dropped", r.dropped).put("seconds", (System.currentTimeMillis() - r.startMs) / 1000.0)
        f.writeText(meta.toString(1))
    }

    /** Recording now, for phone_status. */
    fun recordingJson(): JSONObject? {
        val r = run ?: return null
        return JSONObject().put("name", r.name).put("seconds", (System.currentTimeMillis() - r.startMs) / 1000)
            .put("mb", r.bytes / 1_000_000.0).put("frames", r.frames).put("dropped", r.dropped)
    }

    /** Finished runs, newest first: [{name, mb, seconds, frames}]. */
    fun list(): JSONArray {
        val out = JSONArray()
        dir.listFiles()?.filter { it.isDirectory && it.name != run?.name }?.sortedByDescending { it.name }?.forEach { f ->
            val meta = runCatching { JSONObject(File(f, "meta.json").readText()) }.getOrNull()
            out.put(JSONObject().put("name", f.name).put("mb", sizeOf(f) / 1_000_000.0)
                .put("seconds", meta?.optDouble("seconds", 0.0) ?: 0.0).put("frames", meta?.optLong("frames", 0) ?: 0))
        }
        return out
    }

    fun delete(name: String): Boolean {
        if (!validName(name) || name == run?.name) return false
        return File(dir, name).deleteRecursively()
    }

    /** The run as a .zip (stored, the JPEGs and the gzip don't shrink further), streamed. */
    fun zip(name: String): InputStream? {
        if (!validName(name) || name == run?.name) return null
        val folder = File(dir, name)
        if (!folder.isDirectory) return null
        val pin = PipedInputStream(1 shl 16)
        val pout = PipedOutputStream(pin)
        Thread({
            runCatching {
                ZipOutputStream(pout).use { zos ->
                    zos.setLevel(0)
                    folder.walkTopDown().filter { it.isFile }.forEach { file ->
                        zos.putNextEntry(ZipEntry("$name/" + file.relativeTo(folder).invariantSeparatorsPath))
                        file.inputStream().use { it.copyTo(zos as OutputStream, 1 shl 16) }
                        zos.closeEntry()
                    }
                }
            }.onFailure { Log.w(TAG, "zip $name: ${it.message}") }
        }, "run-zip").apply { isDaemon = true; start() }
        return pin
    }

    private fun validName(n: String) = Regex("run-\\d{8}-\\d{6}").matches(n)

    private fun sizeOf(f: File): Long = f.walkTopDown().filter { it.isFile }.sumOf { it.length() }

    /** Oldest runs go until the folder is under the cap (and, before a new run, under it with room for one). */
    private fun prune(keepFree: Boolean) {
        val runs = dir.listFiles()?.filter { it.isDirectory && it.name != run?.name }?.sortedBy { it.name }?.toMutableList() ?: return
        val cap = if (keepFree) MAX_TOTAL_BYTES - RESERVE_BYTES else MAX_TOTAL_BYTES
        var total = runs.sumOf { sizeOf(it) }
        while (runs.isNotEmpty() && total > cap) {
            val f = runs.removeAt(0)
            total -= sizeOf(f)
            f.deleteRecursively()
            Log.i(TAG, "deleted old run ${f.name} (storage cap)")
        }
    }

    companion object {
        const val TAG = "RunRecorder"
        const val FRAME_HZ = 10
        const val MAX_S = 30 * 60L                     // a forgotten recording ends after 30 min
        const val MAX_TOTAL_BYTES = 4_000_000_000L     // all runs together
        const val RESERVE_BYTES = 1_000_000_000L       // room kept for the run being started
    }
}
