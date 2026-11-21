package com.teleplisence.truck

import android.Manifest
import android.app.Activity
import android.content.Intent
import android.content.pm.ActivityInfo
import android.content.pm.PackageManager
import android.graphics.Color
import android.graphics.Typeface
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.view.Gravity
import android.media.AudioManager
import android.view.View
import android.view.WindowManager
import android.webkit.JavascriptInterface
import android.webkit.PermissionRequest
import android.webkit.WebChromeClient
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.Button
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import org.json.JSONObject

/**
 * The truck screen. The phone lies flat on the roof, screen up, with its top end (main camera)
 * over the hood; the D500 lidar sits on the bottom half of the screen. So the activity is fixed
 * portrait and everything lives in the top half ([TruckService.VISIBLE_FRACTION]): the "scan to
 * drive" QR code and address, one status line, the call video (public/face.html) and the
 * settings behind the ⚙ corner. The bottom half, under the lidar, is a status ring (StatusRingView). System bars are hidden so they
 * don't eat into the top half.
 */
class MainActivity : Activity() {

    private lateinit var status: TextView
    private lateinit var runBtn: Button
    private lateinit var brainBtn: Button
    private lateinit var levelBtn: Button
    private lateinit var flipBtn: Button
    private lateinit var swayBtn: Button
    private val sway = Sway()
    private var swayLastNs = 0L
    private lateinit var face: WebView
    private lateinit var panel: View
    private lateinit var gear: Button
    private var faceLoaded = false
    private lateinit var idle: LinearLayout
    private lateinit var qrImage: android.widget.ImageView
    private lateinit var qrUrl: TextView
    private lateinit var qrSub: TextView
    private lateinit var line: TextView
    private var shownQrUrl: String? = null
    private var inCall = false
    private val main = Handler(Looper.getMainLooper())
    private val prefs by lazy { getSharedPreferences(TruckService.PREFS, MODE_PRIVATE) }

    private fun dp(v: Int) = (v * resources.displayMetrics.density).toInt()
    private fun label(size: Float, color: String, bold: Boolean = false, mono: Boolean = false) = TextView(this).apply {
        textSize = size; setTextColor(Color.parseColor(color))
        typeface = if (mono) Typeface.MONOSPACE else if (bold) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
    }
    private fun smallButton(text: String, onClick: () -> Unit) = Button(this).apply {
        this.text = text; textSize = 12f; isAllCaps = false; minWidth = 0; minimumWidth = 0
        setPadding(dp(8), 0, dp(8), 0); setOnClickListener { onClick() }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        requestedOrientation = ActivityInfo.SCREEN_ORIENTATION_PORTRAIT
        // On the truck nobody unlocks the phone: show over the lock screen and switch the screen on
        setShowWhenLocked(true)
        setTurnScreenOn(true)

        volumeControlStream = AudioManager.STREAM_MUSIC // volume keys set the call loudness
        // Top: everything visible. Bottom: under the lidar, only a rim shows: the status ring.
        val screen = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setBackgroundColor(Color.BLACK) }
        val frame = FrameLayout(this).apply { setBackgroundColor(Color.BLACK) }
        val vis = TruckService.VISIBLE_FRACTION
        screen.addView(frame, LinearLayout.LayoutParams(-1, 0, vis))
        screen.addView(StatusRingView(this), LinearLayout.LayoutParams(-1, 0, 1f - vis))

        face = WebView(this).apply {
            settings.javaScriptEnabled = true
            settings.domStorageEnabled = true
            settings.mediaPlaybackRequiresUserGesture = false // the operator's voice plays without a tap
            webViewClient = object : WebViewClient() {
                // Renderer crashed or was killed: say so and let the next refresh() reload the page
                override fun onRenderProcessGone(view: WebView, detail: android.webkit.RenderProcessGoneDetail): Boolean {
                    android.util.Log.w("MainActivity", "face renderer gone (crash=${detail.didCrash()})")
                    faceLoaded = false
                    inCall = false
                    idle.visibility = View.VISIBLE
                    return true
                }
            }
            webChromeClient = object : WebChromeClient() {
                override fun onPermissionRequest(request: PermissionRequest) {
                    // The microphone, and the top (front) camera when the operator turns it on; the
                    // main camera stays with the truck service for driving and SLAM
                    val ok = request.resources.filter {
                        when (it) {
                            PermissionRequest.RESOURCE_AUDIO_CAPTURE -> checkSelfPermission(Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED
                            PermissionRequest.RESOURCE_VIDEO_CAPTURE -> checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED
                            else -> false
                        }
                    }.toTypedArray()
                    runOnUiThread { if (ok.isNotEmpty()) request.grant(ok) else request.deny() }
                }
            }
            addJavascriptInterface(object {
                /** The call's top camera borrows the phone's only open-able camera from the driving feed. */
                @JavascriptInterface fun setMainCamera(on: Boolean) = runOnUiThread { TruckService.instance?.setMainCamera(on) }
                @JavascriptInterface fun setInCall(on: Boolean) = runOnUiThread {
                    if (!on) TruckService.instance?.setMainCamera(true) // never leave the driving camera off after a call
                    inCall = on
                    idle.visibility = if (on) View.GONE else View.VISIBLE
                    panel.visibility = View.GONE
                    routeToSpeaker(on)
                }
            }, "Android")
        }
        frame.addView(face, FrameLayout.LayoutParams(-1, -1))

        // The QR to drive: drawn natively so it shows even if the WebView is not working; upside
        // down like the rest (read from the hood end) and nothing but the code and its address,
        // the screen is tiny (link state is on the status ring)
        idle = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER_HORIZONTAL
            setBackgroundColor(Color.parseColor("#0b1220"))
            setPadding(dp(6), dp(6), dp(6), dp(4))
            rotation = 180f
        }
        qrImage = android.widget.ImageView(this).apply { setBackgroundColor(Color.WHITE); scaleType = android.widget.ImageView.ScaleType.FIT_CENTER }
        idle.addView(qrImage, LinearLayout.LayoutParams(-1, 0, 1f).apply { bottomMargin = dp(4) })
        qrUrl = label(16f, "#7dd3fc", bold = true).apply { gravity = Gravity.CENTER }
        qrSub = label(11f, "#94a3b8").apply { gravity = Gravity.CENTER }
        line = label(11f, "#cbd5e1").apply { gravity = Gravity.CENTER; setPadding(0, dp(3), 0, 0) }
        idle.addView(qrUrl) // qrSub / line are kept up to date but not shown
        frame.addView(idle, FrameLayout.LayoutParams(-1, -1))

        // Settings: same top-half area
        val box = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(8), dp(8), dp(8), dp(8))
        }
        runBtn = smallButton("") { toggleService() }
        brainBtn = smallButton("") { toggleBrain() }
        levelBtn = smallButton("Level") { TruckService.instance?.calibrateLevel() }
        flipBtn = smallButton("") { cycleFlip() }
        swayBtn = smallButton("") { cycleSway() }
        val serverBtn = smallButton("Server") { showServerDialog() }
        val closeBtn = smallButton("Close") { panel.visibility = View.GONE }
        fun row(vararg b: View) = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; b.forEach { addView(it) } }
        // Status first, buttons last: upside down that puts the buttons along the screen's top edge
        // (the near edge from the hood end), clear of the camera cutout by the box's padding. Only
        // the status lines scroll, so however long they get the buttons stay put.
        status = label(10f, "#cbd5e1", mono = true).apply { setPadding(0, 0, 0, dp(6)) }
        box.addView(android.widget.ScrollView(this).apply { addView(status) }, LinearLayout.LayoutParams(-1, 0, 1f))
        box.addView(row(swayBtn)); box.addView(row(levelBtn, flipBtn, serverBtn)); box.addView(row(runBtn, brainBtn, closeBtn))
        // Upside down, like the face: it's used from the hood end (touch follows the rotation)
        panel = box.apply { setBackgroundColor(Color.parseColor("#f00b1220")); visibility = View.GONE; rotation = 180f }
        frame.addView(panel, FrameLayout.LayoutParams(-1, -1))

        gear = Button(this).apply {
            text = "⚙"; alpha = 0.55f; textSize = 14f; minWidth = 0; minimumWidth = 0; minHeight = 0; minimumHeight = 0
            setPadding(dp(10), dp(4), dp(10), dp(4))
            setOnClickListener { panel.visibility = if (panel.visibility == View.VISIBLE) View.GONE else View.VISIBLE }
        }
        // Bottom-left of the visible half = top-right seen from the hood end
        frame.addView(gear, FrameLayout.LayoutParams(-2, -2, Gravity.START or Gravity.BOTTOM))
        // Keep the scan screen and menu clear of the front camera's cutout at the screen's top
        // edge (their bottom, since they're upside down)
        frame.setOnApplyWindowInsetsListener { v, insets ->
            val cut = insets.displayCutout?.safeInsetTop ?: 0
            // Extra room toward the lidar's screw holes (screen middle = idle's top) and below the
            // cutout, so the address's descenders and the QR's outer rows stay visible
            idle.setPadding(dp(14), dp(20), dp(14), dp(12) + cut)
            box.setPadding(dp(8), dp(20), dp(8), dp(8) + cut)
            insets
        }
        setContentView(screen)
        hideSystemBars() // needs the window's content in place

        requestNeeded()
        main.post(object : Runnable {
            override fun run() { refresh(); main.postDelayed(this, 500) }
        })
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) { super.onWindowFocusChanged(hasFocus); if (hasFocus) hideSystemBars() }

    private fun hideSystemBars() {
        if (Build.VERSION.SDK_INT >= 30) {
            window.setDecorFitsSystemWindows(false)
            window.decorView.windowInsetsController?.let {
                it.hide(android.view.WindowInsets.Type.systemBars())
                it.systemBarsBehavior = android.view.WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            }
        }
    }

    /** Dialogs open in the visible top half, not centred under the lidar, upside down like the menu. */
    private fun topHalf(d: android.app.Dialog) {
        d.window?.let { w ->
            w.decorView.rotation = 180f
            w.setGravity(Gravity.TOP)
            w.setLayout(WindowManager.LayoutParams.MATCH_PARENT, (resources.displayMetrics.heightPixels * TruckService.VISIBLE_FRACTION).toInt())
        }
    }

    override fun onDestroy() { main.removeCallbacksAndMessages(null); face.destroy(); super.onDestroy() }

    /**
     * WebRTC switches Android into call-audio mode, which can route the operator's voice to the
     * earpiece. The truck has to be heard across the room: use the loudspeaker during a call.
     */
    private fun routeToSpeaker(on: Boolean) {
        val am = getSystemService(AUDIO_SERVICE) as AudioManager
        if (Build.VERSION.SDK_INT >= 31) {
            if (on) am.availableCommunicationDevices
                .firstOrNull { it.type == android.media.AudioDeviceInfo.TYPE_BUILTIN_SPEAKER }
                ?.let { am.setCommunicationDevice(it) }
            else am.clearCommunicationDevice()
        } else {
            @Suppress("DEPRECATION")
            am.isSpeakerphoneOn = on
        }
    }

    /** Log the phone into the internet relay (relay/relay.py) so operators can reach it from anywhere. */
    private fun showServerDialog() {
        val up = TruckService.instance?.uplink
        if (up == null) { status.text = "Start the link first"; return }
        val pad = 48
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(pad, 24, pad, 0) }
        val info = TextView(this).apply {
            textSize = 13f
            text = when (up.state) {
                Uplink.State.ONLINE -> "Online at ${up.url} as ${up.user}. Operators log in there to drive."
                Uplink.State.OFF -> "Operators anywhere can reach the truck through your server once the phone is logged in."
                Uplink.State.LOGIN_NEEDED -> up.lastError ?: "Log in once; the truck stays logged in."
                else -> "${up.state.name.lowercase().replace('_', ' ')}${up.lastError?.let { ": $it" } ?: ""}"
            }
        }
        val urlIn = android.widget.EditText(this).apply {
            hint = "Server, e.g. glub.plub.club"; setSingleLine()
            inputType = android.text.InputType.TYPE_TEXT_VARIATION_URI
            setText(up.url ?: "https://glub.plub.club")
        }
        val userIn = android.widget.EditText(this).apply { hint = "User"; setSingleLine(); setText(up.user ?: "") }
        val passIn = android.widget.EditText(this).apply {
            hint = "Password"; setSingleLine()
            inputType = android.text.InputType.TYPE_CLASS_TEXT or android.text.InputType.TYPE_TEXT_VARIATION_PASSWORD
        }
        box.addView(info); box.addView(urlIn); box.addView(userIn); box.addView(passIn)
        if (up.state == Uplink.State.ONLINE) {
            box.addView(Button(this).apply {
                text = "Sign out all guests"
                setOnClickListener {
                    isEnabled = false
                    info.text = if (up.signOutGuests()) "Guests signed out. Anyone who scanned the QR code has to scan it again."
                    else "Not connected to the server"
                }
            })
        }
        val dlg = android.app.AlertDialog.Builder(this)
            .setTitle("Internet server")
            .setView(android.widget.ScrollView(this).apply { addView(box) })
            .setPositiveButton("Log in", null)
            .setNegativeButton("Close", null)
            .apply { if (up.user != null && up.state != Uplink.State.OFF) setNeutralButton("Log out") { _, _ -> up.logout() } }
            .create()
        dlg.setOnShowListener {
            topHalf(dlg)
            val ok = dlg.getButton(android.app.AlertDialog.BUTTON_POSITIVE)
            ok.setOnClickListener {
                ok.isEnabled = false
                info.text = "Logging in…"
                val (u, n, p) = Triple(urlIn.text.toString(), userIn.text.toString().trim(), passIn.text.toString())
                Thread {
                    val err = up.login(u, n, p)
                    runOnUiThread {
                        if (err == null) dlg.dismiss() else { info.text = err; ok.isEnabled = true }
                    }
                }.start()
            }
        }
        dlg.show()
    }

    /** The driving page: the internet address when the phone is logged into the relay, else this phone's own. */
    private fun driveUrl(st: JSONObject?): String? {
        st ?: return null
        // Logged into the relay: a one-time pairing link (no user needed), else the plain address
        TruckService.instance?.uplink?.pairUrl?.let { return it }
        st.optJSONObject("relay")?.let { r -> if (r.optString("state") == "ONLINE" && !r.isNull("url")) return r.getString("url") + "/" }
        val srv = st.optJSONObject("server") ?: return null
        val addrs = srv.optJSONArray("addresses") ?: return null
        if (addrs.length() == 0) return null
        val ip = addrs.getString(0)
        return if (srv.isNull("httpsPort")) "http://$ip:${srv.getInt("port")}/" else "https://$ip:${srv.getInt("httpsPort")}/"
    }

    private fun showQr(url: String?, stopped: Boolean = false) {
        val key = if (stopped) "stopped" else url
        if (key == shownQrUrl) return
        shownQrUrl = key
        if (stopped) {
            // Stop link shut everything down (truck BLE, relay, server, brain, sensors): say so,
            // rather than "Connecting…", which read as if it were still trying
            qrImage.setImageDrawable(null); qrImage.visibility = View.INVISIBLE
            qrUrl.text = "Link stopped"; qrSub.text = "Settings → Start link"
            return
        }
        if (url == null) {
            qrImage.setImageDrawable(null); qrImage.visibility = View.INVISIBLE
            qrUrl.text = "Connecting…"; qrSub.text = "Waiting for Wi-Fi or mobile data"
            return
        }
        val m = com.google.zxing.qrcode.QRCodeWriter().encode(url, com.google.zxing.BarcodeFormat.QR_CODE, 0, 0,
            mapOf(com.google.zxing.EncodeHintType.MARGIN to 2))
        val bmp = android.graphics.Bitmap.createBitmap(m.width, m.height, android.graphics.Bitmap.Config.ARGB_8888)
        for (y in 0 until m.height) for (x in 0 until m.width) bmp.setPixel(x, y, if (m.get(x, y)) Color.BLACK else Color.WHITE)
        qrImage.setImageDrawable(android.graphics.drawable.BitmapDrawable(resources, bmp).apply { setFilterBitmap(false) })
        qrImage.scaleType = android.widget.ImageView.ScaleType.FIT_CENTER
        qrImage.visibility = View.VISIBLE
        val pairing = url.contains("/pair#k=")
        // The address people can also type: host only (the pairing key itself is only in the QR)
        qrUrl.text = (if (pairing) url.substringBefore("/pair#") else url).removePrefix("https://").removeSuffix("/")
        qrSub.text = when {
            pairing -> "Scan: drive now, no login · or open the address and log in"
            url.startsWith("https://192.") || url.startsWith("https://10.") || url.startsWith("https://172.") ->
                "Same Wi-Fi only · accept the certificate warning once"
            else -> "Open the address and log in"
        }
    }


    private fun needed(): Array<String> = buildList {
        add(Manifest.permission.CAMERA)
        add(Manifest.permission.RECORD_AUDIO)
        if (Build.VERSION.SDK_INT >= 31) { add(Manifest.permission.BLUETOOTH_SCAN); add(Manifest.permission.BLUETOOTH_CONNECT) }
        else add(Manifest.permission.ACCESS_FINE_LOCATION)
        if (Build.VERSION.SDK_INT >= 33) add(Manifest.permission.POST_NOTIFICATIONS)
    }.toTypedArray()

    private fun missing() = needed().filter { checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED }

    private fun requestNeeded() {
        // Opening by itself when the phone is switched on needs "Display over other apps" (asked once)
        if (!android.provider.Settings.canDrawOverlays(this) && !prefs.getBoolean("askedOverlay", false)) {
            prefs.edit().putBoolean("askedOverlay", true).apply()
            runCatching {
                startActivity(Intent(android.provider.Settings.ACTION_MANAGE_OVERLAY_PERMISSION, android.net.Uri.parse("package:$packageName")))
            }
        }
        val m = missing()
        if (m.isEmpty()) startLink() else requestPermissions(m.toTypedArray(), 1)
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (missing().none { it == Manifest.permission.CAMERA || it.startsWith("android.permission.BLUETOOTH") }) startLink()
    }

    private fun startLink() = startForegroundService(Intent(this, TruckService::class.java))

    private fun toggleService() {
        if (TruckService.instance != null) stopService(Intent(this, TruckService::class.java)) else requestNeeded()
    }

    /** How the hood mirror's picture is turned upright: cycles through the four possibilities. */
    private fun cycleFlip() {
        val next = (CameraSource.Flip.entries.indexOf(currentFlip()) + 1) % CameraSource.Flip.entries.size
        prefs.edit().putString(TruckService.KEY_CAM_FLIP, CameraSource.Flip.entries[next].name).apply()
        TruckService.instance?.setCameraFlip(CameraSource.Flip.entries[next])
    }

    private fun swayLevel() = runCatching { Sway.StrengthLevel.valueOf(prefs.getString(TruckService.KEY_SWAY, null) ?: "NORMAL") }
        .getOrDefault(Sway.StrengthLevel.NORMAL)

    private fun cycleSway() {
        val next = Sway.StrengthLevel.entries[(swayLevel().ordinal + 1) % Sway.StrengthLevel.entries.size]
        prefs.edit().putString(TruckService.KEY_SWAY, next.name).apply()
        swayBtn.text = "Picture sway: ${next.label}"
        if (next == Sway.StrengthLevel.OFF) sway.reset()
    }

    /**
     * Each screen frame: step the sprung picture with the latest IMU sample and move the face
     * view (translation / rotation / zoom are GPU transforms, the page isn't redrawn).
     */
    private val swayFrame = object : android.view.Choreographer.FrameCallback {
        override fun doFrame(ns: Long) {
            val dt = if (swayLastNs == 0L) 0.0 else (ns - swayLastNs) / 1e9
            swayLastNs = ns
            val svc = TruckService.instance
            val m = svc?.motion?.takeIf { android.os.SystemClock.elapsedRealtime() - svc.motionMs < 200 }
            val level = swayLevel()
            if (level == Sway.StrengthLevel.OFF) {
                if (face.scaleX != 1f) { face.translationX = 0f; face.translationY = 0f; face.rotation = 0f; face.scaleX = 1f; face.scaleY = 1f }
            } else {
                sway.step(dt, m?.copyOfRange(0, 3), m?.copyOfRange(3, 6))
                val pxPerM = resources.displayMetrics.xdpi / 0.0254
                val p = sway.pose(level, pxPerM, Sway.LIMIT_FRACTION * minOf(face.width, face.height))
                face.translationX = p.dxPx; face.translationY = p.dyPx; face.rotation = p.rotDeg
                face.scaleX = Sway.OVERSCAN * p.zoom; face.scaleY = Sway.OVERSCAN * p.zoom
            }
            android.view.Choreographer.getInstance().postFrameCallback(this)
        }
    }

    override fun onResume() { super.onResume(); swayLastNs = 0L; android.view.Choreographer.getInstance().postFrameCallback(swayFrame) }
    override fun onPause() { android.view.Choreographer.getInstance().removeFrameCallback(swayFrame); super.onPause() }

    private fun currentFlip() = runCatching {
        CameraSource.Flip.valueOf(prefs.getString(TruckService.KEY_CAM_FLIP, null) ?: TruckService.DEFAULT_FLIP.name)
    }.getOrDefault(TruckService.DEFAULT_FLIP)

    private fun brainOn() = prefs.getBoolean(TruckService.KEY_BRAIN, true)

    private fun toggleBrain() {
        prefs.edit().putBoolean(TruckService.KEY_BRAIN, !brainOn()).apply()
        if (TruckService.instance != null) {
            stopService(Intent(this, TruckService::class.java))
            main.postDelayed({ startLink() }, 600)
        }
    }

    private fun refresh() {
        // Load the screen page once the service's server is up (and again after a restart)
        if (TruckService.latestStatus != null && !faceLoaded) {
            faceLoaded = true
            face.loadUrl("http://127.0.0.1:${TruckService.PORT}/face.html")
        } else if (TruckService.latestStatus == null) faceLoaded = false
        brainBtn.text = if (brainOn()) "SLAM: phone" else "SLAM: elsewhere"
        flipBtn.text = "Camera: ${currentFlip().label}"
        swayBtn.text = "Picture sway: ${swayLevel().label}"
        levelBtn.isEnabled = TruckService.latestStatus != null
        val st: JSONObject? = TruckService.latestStatus
        if (!inCall) showQr(driveUrl(st), stopped = st == null && TruckService.instance == null && missing().isEmpty())
        runBtn.text = if (st != null) "Stop link" else "Start link"
        line.text = summary(st)
        if (st == null) {
            if (missing().isNotEmpty()) panel.visibility = View.VISIBLE
            status.text = if (missing().isNotEmpty()) "Waiting for permissions: ${missing().joinToString { it.substringAfterLast('.') }}" else "Link stopped"
            return
        }
        val srv = st.getJSONObject("server")
        val addrs = srv.getJSONArray("addresses")
        val ble = st.getJSONObject("ble")
        val tel = ble.optJSONObject("telemetry")
        val cam = st.getJSONObject("camera")
        val cl = st.getJSONObject("clients")
        status.text = buildString {
            st.optJSONObject("relay")?.let { r ->
                append("Internet ${r.getString("state")} ${r.optString("url", "").removePrefix("https://")}${if (r.isNull("user")) "" else " as " + r.getString("user")}\n")
                if (!r.isNull("error")) append("  ${r.getString("error")}\n")
            }
            append("Wi-Fi   ${if (addrs.length() == 0) "none" else (0 until addrs.length()).joinToString { addrs.getString(it) }}\n")
            append("ESP32   ${ble.getString("state")} rssi ${ble.getInt("rssi")}\n")
            if (!ble.isNull("error")) append("  ${ble.getString("error")}\n")
            if (tel != null) append("  ${tel.getString("state")} esc ${tel.getInt("escPwmUs")} steer ${tel.getInt("servoPwmUs")}\n")
            append("Control ${ble.getInt("controlHz")} Hz in, ${ble.getInt("writesPerSec")}/s out\n")
            st.optJSONObject("lidar")?.let { l ->
                val where = when (l.getString("source")) { "phone" -> "on phone USB"; "esp32" -> "on ESP32"; else -> "not found" }
                append("Lidar   $where, ${l.getInt("scansPerSec")} scans/s, ${l.getInt("pointsPerScan")} pts\n  ${l.getString("detail")}\n")
            }
            append("Camera  ${cam.getInt("w")}×${cam.getInt("h")} @ ${cam.getInt("fps")} fps")
            if (!cam.isNull("error")) append(" ${cam.getString("error")}")
            val imu = st.getJSONObject("imu")
            append("\nIMU     ${imu.getInt("hz")} Hz\n")
            if (!imu.isNull("calibration")) append("  ${imu.getString("calibration")}\n")
            append("Clients ${cl.getInt("operators")} operator(s), ${cl.getInt("brains")} brain\n")
            if (!srv.isNull("error")) append("Server  ${srv.getString("error")}\n")
            append("Battery ${st.getInt("batteryPct")} %")
            if (!st.isNull("batteryMa")) append(if (st.getBoolean("charging")) ", charging" else ", using ${st.getInt("batteryMa")} mA")
        }
    }

    /** One line under the QR code: is the truck reachable and ready to drive? */
    private fun summary(st: JSONObject?): String {
        if (st == null) return if (missing().isNotEmpty()) "Needs permissions: tap ⚙" else "Starting…"
        val relay = st.optJSONObject("relay")?.optString("state")
        val net = when (relay) {
            "ONLINE" -> "● Online"
            "CONNECTING", "RETRYING" -> "○ Connecting to server"
            "LOGIN_NEEDED" -> "✕ Server login needed: tap ⚙"
            else -> "○ Wi-Fi only"
        }
        val ble = st.optJSONObject("ble")
        val truck = when (ble?.optString("state")) {
            "READY" -> when (ble.optJSONObject("telemetry")?.optString("state")) {
                "READY" -> "truck ready"; "ARMING" -> "truck arming"; null -> "truck connected"
                else -> "truck ${ble.optJSONObject("telemetry")?.optString("state")?.lowercase()}"
            }
            "SCANNING", "CONNECTING" -> "looking for the truck"
            else -> "Bluetooth off"
        }
        val ops = st.optJSONObject("clients")?.optInt("operators") ?: 0
        val lidar = when (st.optJSONObject("lidar")?.optString("source")) { "phone", "esp32" -> " · lidar ✓"; else -> " · no lidar" }
        return "$net · $truck$lidar" + if (ops > 0) " · $ops driving" else ""
    }
}
