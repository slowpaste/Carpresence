package com.teleplisence.truck

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.net.wifi.WifiManager
import android.os.BatteryManager
import android.os.Handler
import android.os.Looper
import android.os.PowerManager
import android.util.Log
import androidx.core.app.NotificationCompat
import androidx.core.app.ServiceCompat
import androidx.lifecycle.LifecycleService
import org.json.JSONObject
import java.net.NetworkInterface

/**
 * Foreground service that owns the truck link: BLE to the ESP32, main camera (via the hood mirror), IMU, and the
 * HTTP/WebSocket server operators (and the on-phone brain page) connect to.
 */
class TruckService : LifecycleService() {

    private lateinit var hub: Hub
    /** Where the AI face on the screen should look (Hub.gazeHint), for MainActivity. */
    val faceHint: String? get() = if (::hub.isInitialized) hub.faceHint else null
    private lateinit var recorder: RunRecorder
    private val xiaoClock = ClockSync(wrapMs = 1L shl 32)
    private lateinit var ble: BleLink
    private lateinit var imu: ImuSource
    private lateinit var camera: CameraSource
    private var server: WebServer? = null
    private var tlsServer: WebServer? = null
    private var brain: BrainHost? = null
    lateinit var uplink: Uplink; private set
    private var wakeLock: PowerManager.WakeLock? = null
    private var wifiLock: WifiManager.WifiLock? = null
    private val main = Handler(Looper.getMainLooper())

    @Volatile private var lastTelemetry: String? = null

    /** 360° clearances, tilt and bumps for the status ring under the lidar (StatusRingView). */
    val surroundings = Surroundings()
    /** Goal, path, operator input and motor output directions for the same ring. */
    val guidance = Guidance()
    /** Latest IMU sample for the sprung picture (MainActivity): accelerometer x, y, z then gyro x, y, z (vehicle frame). */
    @Volatile var motion: DoubleArray? = null; private set
    @Volatile var motionMs = 0L; private set
    private val lidar = LidarAssembler({ a, d, n -> surroundings.onRevolution(a, d, n) }) { hub.broadcastLidar(it) }
    // The D500 is plugged into either the XIAO (scans arrive over Bluetooth) or this phone's USB port
    private lateinit var lidarUsb: LidarUsb
    @Volatile private var bleLidarMs = 0L
    @Volatile private var lastControlFrom: String? = null
    @Volatile private var controlCount = 0
    private val pacer = ControlPacer()
    private val rollover = RolloverGuard()
    @Volatile private var lastRolloverState = "OK"

    /** Rollover state changes go to everyone at once (operators, the brain, the truck screen). */
    private fun announceRollover() {
        val msg = JSONObject().put("type", "rollover").put("state", rollover.state.name)
            .put("acked", rollover.waitingForThrottle).put("t", System.currentTimeMillis()).toString()
        hub.broadcast(msg, faceToo = true)
        uplink.sendStatus(msg)
    }
    private val pacerTicker = java.util.concurrent.Executors.newSingleThreadScheduledExecutor { Thread(it, "control-pacer").apply { priority = Thread.MAX_PRIORITY } }
    // Longest gap between control frames arriving at the phone, this second and the last (ms)
    @Volatile private var lastControlMs = 0L
    @Volatile private var gapNow = 0L
    @Volatile private var controlMaxGapMs = 0L
    @Volatile private var controlHz = 0
    @Volatile private var serverError: String? = null
    @Volatile private var calibration: String? = null

    /** Truck on flat floor: measure how the phone sits on the roof from gravity over 2 s and keep it. */
    fun calibrateLevel() {
        calibration = "measuring… keep the truck still on flat floor"
        imu.beginLevelCalibration()
        main.postDelayed({
            val r = imu.finishLevelCalibration()
            calibration = if (r == null) "failed: is the phone lying flat on the roof?" else {
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().putString(KEY_LEVEL, imu.level.joinToString(",")).apply()
                String.format(java.util.Locale.ROOT, "roof: nose %+.1f°, roll %+.1f° — saved", Math.toDegrees(r.first), Math.toDegrees(r.second))
            }
        }, 2000)
    }

    fun setCameraFlip(f: CameraSource.Flip) { camera.flip = f }

    /**
     * The NX1's camera HAL opens one camera at a time, so the call's top camera (people standing
     * over the truck) borrows it: the main (driving + SLAM) camera stops until it is handed back.
     */
    @Volatile var mainCameraPaused = false; private set
    fun setMainCamera(on: Boolean) {
        if (on == !mainCameraPaused) return
        mainCameraPaused = !on
        if (on) camera.start() else camera.stop()
        Log.i(TAG, if (on) "main camera resumed" else "main camera paused for the top camera")
    }

    override fun onCreate() {
        super.onCreate()
        val prefs = getSharedPreferences(PREFS, MODE_PRIVATE)

        hub = Hub { frame, from, sentAt, plan ->
            if (BleLink.validControl(frame)) {
                // Paced and kept alive by [pacer] (Wi-Fi delivers in clumps); written by the 20 ms ticker
                pacer.offer(frame, sentAt, System.currentTimeMillis(), plan)
                if (ControlPacer.isEstop(frame)) pacer.tick(System.currentTimeMillis())?.let { ble.write(it) }
                controlCount++; lastControlFrom = from; guidance.onControlFrame(frame, from)
                val t = android.os.SystemClock.elapsedRealtime()
                if (lastControlMs != 0L && t - lastControlMs < 5000) gapNow = maxOf(gapNow, t - lastControlMs)
                lastControlMs = t
            }
        }
        hub.onWatch = { type, obj -> if (type == "drive") guidance.onDriveIntent(obj) else guidance.onBrainState(obj) }
        hub.onRearTestCmd = { cmd -> ble.writeRearTest(cmd) }
        hub.onRolloverAck = { rollover.ack().also { if (it) main.post { announceRollover() } } }
        hub.onRolloverOverride = { rollover.override(); main.post { announceRollover() } }
        hub.onWifi = { type, req, direct -> TruckWifi.handle(this, type, req, direct) }
        ble = BleLink(this, { bytes ->
            val arrival = ClockSync.nowMs()
            BleLink.decodeTelemetry(bytes)?.let { raw ->
                var it = raw
                runCatching { org.json.JSONObject(raw) }.getOrNull()?.let { t ->
                    surroundings.onToF(t.optInt("leftCm", 255), t.optInt("rightCm", 255), t.optInt("rearCm", 255), t.optInt("frontCm", 255))
                    // t: when the XIAO built it, on the phone's sensor clock (s): its millis() mapped
                    // through the least-delayed packets; older firmware: the arrival
                    val local = if (t.has("xiaoMs")) xiaoClock.toLocal(t.getLong("xiaoMs"), arrival) else arrival
                    t.put("t", Math.round(local) / 1000.0)
                    if (t.has("xiaoMs")) t.put("linkMs", Math.round((arrival - local) * 10) / 10.0)
                    it = t.toString()
                }
                lastTelemetry = it
                hub.broadcast("""{"type":"ble_telemetry","data":$it}""")
            }
        }, { bytes ->
            bleLidarMs = System.currentTimeMillis()
            if (!lidarUsb.live()) lidar.onNotify(bytes) // one lidar: if USB has it, ignore anything else
        }, { bytes ->
            BleLink.decodeTof8(bytes)?.let { frame ->
                val arrival = ClockSync.nowMs()
                frame.put("t", xiaoClock.toLocal(frame.getLong("xiaoMs"), arrival) / 1000.0)
                hub.broadcast(org.json.JSONObject().put("type", "tof8x8").put("data", frame).toString(), droppable = true)
            }
        }, onRearTest = { bytes ->
            val arr = org.json.JSONArray(); bytes.forEach { arr.put(it.toInt() and 0xFF) }
            hub.broadcast(org.json.JSONObject().put("type", "rear_test").put("bytes", arr).toString())
        }, onConnected = { xiaoClock.reset() })
        lidarUsb = LidarUsb(this) { b, o -> lidar.onBody(b, o) }
        imu = ImuSource(this, { hub.broadcast(it, droppable = true) }, { a, g ->
            surroundings.onAccel(a[0], a[1], a[2])
            motion = doubleArrayOf(a[0], a[1], a[2], g[0], g[1], g[2]); motionMs = android.os.SystemClock.elapsedRealtime()
        }).apply {
            prefs.getString(KEY_LEVEL, null)?.split(',')?.mapNotNull { it.toDoubleOrNull() }
                ?.takeIf { it.size == 9 }?.let { level = it.toDoubleArray() }
        }
        recorder = RunRecorder(getExternalFilesDir(null) ?: filesDir) { statusJson().toString() }
        hub.recorder = recorder
        camera = CameraSource(this, this, { hub.hasSubscribers() || recorder.active }) { jpeg, _, _ -> hub.broadcastVideo(jpeg, camera.frameNs) }.apply {
            flip = runCatching { CameraSource.Flip.valueOf(prefs.getString(KEY_CAM_FLIP, null) ?: DEFAULT_FLIP.name) }.getOrDefault(DEFAULT_FLIP)
        }

        startForegroundNotification()
        acquireLocks()

        server = WebServer(PORT, assets, hub, recorder) { statusJson().toString() }.also {
            try { it.startServer() } catch (t: Throwable) { serverError = t.message; Log.e(TAG, "server", t) }
        }
        tlsServer = WebServer(HTTPS_PORT, assets, hub, recorder) { statusJson().toString() }.takeIf {
            try { it.useTls(this) && run { it.startServer(); true } } catch (t: Throwable) { Log.e(TAG, "https", t); false }
        }
        uplink = Uplink(this, hub).also { it.start() }
        ble.start()
        lidarUsb.start()
        imu.start()
        camera.start()
        brain = BrainHost(this, PORT).also { it.start() }

        pacerTicker.scheduleAtFixedRate({
            try {
                val now = System.currentTimeMillis()
                val f = pacer.tick(now)
                // On its side / upside down: all input stopped (E-STOP frames still go as they are),
                // until it is flat again and a driver has acknowledged. Watched every tick, driving or not.
                val tiltDeg = Math.toDegrees(surroundings.tilt().first)
                val thr = f?.let { ((it[4].toInt() and 0xFF) or (it[5].toInt() shl 8)).toShort().toInt() } ?: 0
                val blocked = rollover.update(tiltDeg, now, thr)
                if (f != null) ble.write(if (blocked && !ControlPacer.isEstop(f)) RolloverGuard.neutral(f) else f)
                val rs = rollover.state.name + if (rollover.waitingForThrottle) "+ACK" else ""
                if (rs != lastRolloverState) { lastRolloverState = rs; main.post { announceRollover() } }
            } catch (e: Exception) { Log.w(TAG, "pacer", e) }
        }, ControlPacer.TICK_MS, ControlPacer.TICK_MS, java.util.concurrent.TimeUnit.MILLISECONDS)

        main.post(object : Runnable {
            override fun run() {
                controlHz = controlCount; controlCount = 0
                controlMaxGapMs = gapNow; gapNow = 0
                hub.prune()
                val st = statusJson()
                instance = this@TruckService
                latestStatus = st
                val msg = JSONObject().put("type", "phone_status").put("data", st).toString()
                hub.broadcast(msg, faceToo = true)
                uplink.sendStatus(msg)
                main.postDelayed(this, 1000)
            }
        })
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        super.onStartCommand(intent, flags, startId)
        return START_STICKY
    }

    override fun onDestroy() {
        main.removeCallbacksAndMessages(null)
        runCatching { recorder.stop() }
        server?.stop()
        tlsServer?.stop()
        brain?.stop()
        uplink.stop()
        ble.stop(); lidarUsb.stop(); imu.stop(); camera.stop()
        pacerTicker.shutdownNow()
        wakeLock?.release(); wifiLock?.release()
        instance = null
        latestStatus = null
        super.onDestroy()
    }

    fun statusJson(): JSONObject = JSONObject().apply {
        put("server", JSONObject().put("port", PORT).put("httpsPort", if (tlsServer != null) HTTPS_PORT else JSONObject.NULL).put("addresses", org.json.JSONArray(localAddresses())).put("error", serverError))
        put("ble", JSONObject().put("state", ble.state.name).put("device", ble.deviceName).put("rssi", ble.rssi)
            .put("writesPerSec", ble.writesPerSec).put("controlHz", controlHz).put("rollover", rollover.tripped).put("rolloverState", rollover.state.name).put("rolloverAcked", rollover.waitingForThrottle).put("controlMaxGapMs", controlMaxGapMs).put("pacingMs", Math.round(pacer.marginMs)).put("controlFrom", lastControlFrom)
            .put("error", ble.lastError).put("telemetry", lastTelemetry?.let { JSONObject(it) }))
        put("recording", if (::recorder.isInitialized) recorder.recordingJson() ?: JSONObject.NULL else JSONObject.NULL)
        put("clients", JSONObject().put("operators", hub.count(Hub.Role.OPERATOR)).put("brains", hub.count(Hub.Role.BRAIN)).put("staleControl", hub.staleControl)
            .put("screens", hub.count(Hub.Role.FACE)))
        put("brain", JSONObject().put("onPhone", brain != null).put("lastLog", brain?.lastLog))
        put("camera", JSONObject().put("paused", mainCameraPaused).put("fps", if (mainCameraPaused) 0 else camera.fps).put("w", camera.size.width).put("h", camera.size.height).put("error", camera.lastError))
        put("imu", JSONObject().put("hz", imu.rateHz).put("mount", "flat roof").put("calibration", calibration))
        put("relay", uplink.statusJson())
        val (src, why) = lidarSource()
        put("lidar", JSONObject().put("source", src).put("detail", why)
            .put("scansPerSec", lidar.scansPerSec).put("pointsPerScan", lidar.lastPoints).put("rpm", lidar.rpm)
            .put("usb", JSONObject().put("state", lidarUsb.state.name).put("packetsPerSec", lidarUsb.packetsPerSec)
                .put("badCrc", lidarUsb.badCrc).put("error", lidarUsb.error))
            .put("ble", JSONObject().put("mtu", ble.mtu).put("notifiesPerSec", ble.lidarNotifiesPerSec)
                .put("bytesPerSec", ble.lidarBytesPerSec).put("lostBatches", lidar.lostBatches)))
        // The visible part of the truck screen (portrait, top half: the lidar covers the rest), so
        // the operator's self-preview crops the same way the call video is shown
        val wm = getSystemService(WINDOW_SERVICE) as android.view.WindowManager
        val b = if (android.os.Build.VERSION.SDK_INT >= 30) wm.maximumWindowMetrics.bounds
            else android.graphics.Rect(0, 0, resources.displayMetrics.widthPixels, resources.displayMetrics.heightPixels)
        put("screen", JSONObject().put("w", minOf(b.width(), b.height()))
            .put("h", (maxOf(b.width(), b.height()) * VISIBLE_FRACTION).toInt()))
        val bm = getSystemService(BATTERY_SERVICE) as BatteryManager
        put("batteryPct", bm.getIntProperty(BatteryManager.BATTERY_PROPERTY_CAPACITY))
        // Drain (mA, positive = discharging; sign conventions differ between phones, so normalise)
        val ua = bm.getIntProperty(BatteryManager.BATTERY_PROPERTY_CURRENT_NOW)
        val charging = bm.isCharging
        put("batteryMa", if (ua == Int.MIN_VALUE) JSONObject.NULL else Math.abs(ua / 1000) * if (charging) -1 else 1)
        put("charging", charging)
    }

    /**
     * Where the D500 is plugged in, judged by where scans actually arrive:
     * "phone" (its USB port), "esp32" (the XIAO's serial pin, forwarded over Bluetooth) or "none".
     */
    private fun lidarSource(): Pair<String, String> {
        val now = System.currentTimeMillis()
        return when {
            lidarUsb.live() -> "phone" to "USB, ${lidarUsb.packetsPerSec} packets/s"
            now - bleLidarMs < 1500 -> "esp32" to "via Bluetooth, ${ble.lidarBytesPerSec / 1000} KB/s"
            lidarUsb.state == LidarUsb.State.NO_PERMISSION -> "none" to "USB board attached: allow it in the prompt (unplug and replug to ask again)"
            lidarUsb.state == LidarUsb.State.OPEN -> "none" to "USB board attached but no data: lidar not spinning?"
            lidarUsb.state == LidarUsb.State.ERROR -> "none" to "USB board: ${lidarUsb.error}"
            ble.state != BleLink.State.READY -> "none" to "not on USB; ESP32 not connected, so its pin can't be checked"
            ble.mtu - 3 < BleLink.LIDAR_NOTIFY_BYTES -> "none" to "not on USB; Bluetooth packets too small for the lidar (MTU ${ble.mtu})"
            else -> "none" to "not on USB, nothing from the ESP32"
        }
    }

    private fun startForegroundNotification() {
        val nm = getSystemService(NOTIFICATION_SERVICE) as NotificationManager
        nm.createNotificationChannel(NotificationChannel(CHANNEL, "Truck link", NotificationManager.IMPORTANCE_LOW))
        val pi = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java), PendingIntent.FLAG_IMMUTABLE)
        val n: Notification = NotificationCompat.Builder(this, CHANNEL)
            .setContentTitle("Teleplisence truck link")
            .setContentText("Serving the cockpit on port $PORT")
            .setSmallIcon(android.R.drawable.ic_menu_compass)
            .setOngoing(true)
            .setContentIntent(pi)
            .build()
        ServiceCompat.startForeground(
            this, 1, n,
            ServiceInfo.FOREGROUND_SERVICE_TYPE_CAMERA or ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE,
        )
    }

    @Suppress("DEPRECATION")
    private fun acquireLocks() {
        wakeLock = (getSystemService(POWER_SERVICE) as PowerManager)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "teleplisence:link").apply { acquire() }
        wifiLock = (applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager)
            .createWifiLock(WifiManager.WIFI_MODE_FULL_LOW_LATENCY, "teleplisence:wifi").apply { acquire() }
    }

    companion object {
        const val TAG = "TruckService"
        const val PORT = 8080
        const val HTTPS_PORT = 8443
        const val CHANNEL = "truck"
        const val PREFS = "truck"
        const val KEY_CAM_FLIP = "cameraFlip"
        const val KEY_SWAY = "pictureSway"
        val DEFAULT_FLIP = CameraSource.Flip.BOTH
        /** Share of the screen (from its top end) that is not under the lidar. */
        const val VISIBLE_FRACTION = 0.5f
        const val KEY_LEVEL = "mountLevel" // 9 numbers, row-major correction rotation
        @Volatile var instance: TruckService? = null
        @Volatile var latestStatus: JSONObject? = null

        fun localAddresses(): List<String> = runCatching {
            NetworkInterface.getNetworkInterfaces().toList().filter { it.isUp && !it.isLoopback }
                .flatMap { it.inetAddresses.toList() }
                .filter { it is java.net.Inet4Address }
                .map { it.hostAddress ?: "" }
        }.getOrDefault(emptyList())
    }
}
