package com.carpresence.truck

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
 * Faces the room. Full screen: the truck screen page (public/face.html), which shows the operator's
 * webcam during a call and the address to open otherwise; the native controls sit on top and
 * hide during a call (tap the ⚙ corner to bring them back). The phone is mounted
 * sideways with the screen forward, so the activity is landscape (reversed when the front camera
 * is at the truck's left end, which puts the phone's top on the viewer's right).
 */
class MainActivity : Activity() {

    private lateinit var status: TextView
    private lateinit var url: TextView
    private lateinit var sideBtn: Button
    private lateinit var runBtn: Button
    private lateinit var brainBtn: Button
    private lateinit var levelBtn: Button
    private lateinit var face: WebView
    private lateinit var panel: LinearLayout
    private lateinit var gear: Button
    private var faceLoaded = false
    private val main = Handler(Looper.getMainLooper())
    private val prefs by lazy { getSharedPreferences(TruckService.PREFS, MODE_PRIVATE) }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        applyOrientation()

        volumeControlStream = AudioManager.STREAM_MUSIC // volume keys set the call loudness
        val frame = FrameLayout(this).apply { setBackgroundColor(Color.BLACK) }
        face = WebView(this).apply {
            settings.javaScriptEnabled = true
            settings.domStorageEnabled = true
            settings.mediaPlaybackRequiresUserGesture = false // the operator's voice plays without a tap
            webViewClient = WebViewClient()
            webChromeClient = object : WebChromeClient() {
                override fun onPermissionRequest(request: PermissionRequest) {
                    // Only the microphone is asked for (the camera belongs to the truck feed)
                    if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED) {
                        runOnUiThread { request.grant(request.resources) }
                    } else runOnUiThread { request.deny() }
                }
            }
            addJavascriptInterface(object {
                @JavascriptInterface fun setInCall(on: Boolean) = runOnUiThread {
                    panel.visibility = if (on) View.GONE else View.VISIBLE
                    routeToSpeaker(on)
                }
            }, "Android")
        }
        frame.addView(face, FrameLayout.LayoutParams(-1, -1))
        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Color.parseColor("#e60b1220"))
            setPadding(48, 96, 48, 24) // clear of the status bar in landscape
        }
        panel = root
        // The screen page shows the address + QR code; the native panel opens from the ⚙ corner
        panel.visibility = View.GONE
        url = TextView(this).apply {
            setTextColor(Color.parseColor("#7dd3fc")); textSize = 22f; typeface = Typeface.DEFAULT_BOLD
        }
        status = TextView(this).apply {
            setTextColor(Color.parseColor("#cbd5e1")); textSize = 13f; typeface = Typeface.MONOSPACE
        }
        val row = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.START }
        runBtn = Button(this).apply { setOnClickListener { toggleService() } }
        sideBtn = Button(this).apply { setOnClickListener { toggleSide() } }
        brainBtn = Button(this).apply { setOnClickListener { toggleBrain() } }
        levelBtn = Button(this).apply { text = "Calibrate level"; setOnClickListener { TruckService.instance?.calibrateLevel() } }
        val row2 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.START }
        row.addView(runBtn); row.addView(sideBtn); row.addView(brainBtn); row2.addView(levelBtn)
        val serverBtn = Button(this).apply { text = "Internet server"; setOnClickListener { showServerDialog() } }
        row2.addView(serverBtn)
        val hide = Button(this).apply { text = "Hide"; setOnClickListener { panel.visibility = View.GONE } }
        row2.addView(hide)
        root.addView(url); root.addView(row); root.addView(row2); root.addView(status)
        frame.addView(root, FrameLayout.LayoutParams(-1, -2))
        gear = Button(this).apply {
            text = "⚙"; alpha = 0.5f
            setOnClickListener { panel.visibility = if (panel.visibility == View.VISIBLE) View.GONE else View.VISIBLE }
        }
        frame.addView(gear, FrameLayout.LayoutParams(-2, -2, Gravity.END or Gravity.BOTTOM))
        setContentView(frame)

        requestNeeded()
        main.post(object : Runnable {
            override fun run() { refresh(); main.postDelayed(this, 500) }
        })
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
        if (up == null) { android.widget.Toast.makeText(this, "Start the link first", android.widget.Toast.LENGTH_SHORT).show(); return }
        val pad = 48
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(pad, 24, pad, 0) }
        val info = TextView(this).apply {
            textSize = 13f
            text = when (up.state) {
                Uplink.State.ONLINE -> "Online at ${up.url} as ${up.user}. Operators log in there to drive."
                Uplink.State.OFF -> "Operators anywhere can reach the truck through your server once the phone is logged in."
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
        val dlg = android.app.AlertDialog.Builder(this)
            .setTitle("Internet server")
            .setView(android.widget.ScrollView(this).apply { addView(box) })
            .setPositiveButton("Log in", null)
            .setNegativeButton("Close", null)
            .apply { if (up.user != null && up.state != Uplink.State.OFF) setNeutralButton("Log out") { _, _ -> up.logout() } }
            .create()
        dlg.setOnShowListener {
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

    private fun cameraLeft() = prefs.getBoolean(TruckService.KEY_CAMERA_LEFT, true)

    private fun applyOrientation() {
        requestedOrientation = if (cameraLeft()) ActivityInfo.SCREEN_ORIENTATION_REVERSE_LANDSCAPE
        else ActivityInfo.SCREEN_ORIENTATION_LANDSCAPE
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

    private fun toggleSide() {
        prefs.edit().putBoolean(TruckService.KEY_CAMERA_LEFT, !cameraLeft()).apply()
        applyOrientation()
        // The camera rotation and IMU axes are set when the service starts
        if (TruckService.instance != null) {
            stopService(Intent(this, TruckService::class.java))
            main.postDelayed({ startLink() }, 600)
        }
    }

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
        brainBtn.text = if (brainOn()) "SLAM: on phone" else "SLAM: elsewhere"
        levelBtn.isEnabled = TruckService.latestStatus != null
        val st: JSONObject? = TruckService.latestStatus
        runBtn.text = if (st != null) "Stop link" else "Start link"
        sideBtn.text = "Front camera: truck's ${if (cameraLeft()) "left" else "right"}"
        if (st == null) {
            url.text = "Link stopped"
            if (missing().isNotEmpty()) panel.visibility = View.VISIBLE
            status.text = if (missing().isNotEmpty()) "Waiting for permissions: ${missing().joinToString { it.substringAfterLast('.') }}" else ""
            return
        }
        val srv = st.getJSONObject("server")
        val addrs = srv.getJSONArray("addresses")
        url.text = if (addrs.length() == 0) "No network — connect Wi-Fi (or adb forward tcp:${srv.getInt("port")})"
        else (0 until addrs.length()).joinToString("\n") { a ->
            val ip = addrs.getString(a)
            if (srv.isNull("httpsPort")) "http://$ip:${srv.getInt("port")}/" else "https://$ip:${srv.getInt("httpsPort")}/  (calls)  ·  http://$ip:${srv.getInt("port")}/"
        }
        val ble = st.getJSONObject("ble")
        val tel = ble.optJSONObject("telemetry")
        val cam = st.getJSONObject("camera")
        val cl = st.getJSONObject("clients")
        status.text = buildString {
            append("ESP32   ${ble.getString("state")}  ${ble.optString("device", "")}  rssi ${ble.getInt("rssi")}\n")
            if (!ble.isNull("error")) append("        ${ble.getString("error")}\n")
            if (tel != null) append("        ${tel.getString("state")}  esc ${tel.getInt("escPwmUs")} µs  steer ${tel.getInt("servoPwmUs")} µs  rx ${tel.getInt("rxHz")} Hz\n")
            append("Control ${ble.getInt("controlHz")} Hz in, ${ble.getInt("writesPerSec")}/s to BLE  (from ${ble.optString("controlFrom", "-")})\n")
            append("Camera  ${cam.getInt("w")}×${cam.getInt("h")} @ ${cam.getInt("fps")} fps")
            if (!cam.isNull("error")) append("  ${cam.getString("error")}")
            val imu = st.getJSONObject("imu")
            append(String.format(java.util.Locale.ROOT, "\nIMU     %d Hz (vehicle frame), mount tilt %.1f°\n", imu.getInt("hz"), imu.getDouble("tiltDeg")))
            if (!imu.isNull("calibration")) append("        ${imu.getString("calibration")}\n")
            st.optJSONObject("relay")?.let { r ->
                append("Internet ${r.getString("state")}  ${r.optString("url", "")}  ${if (r.isNull("user")) "" else "as " + r.getString("user")}")
                if (!r.isNull("error")) append("  (${r.getString("error")})")
                append("\n")
            }
            append("Clients ${cl.getInt("operators")} operator(s), ${cl.getInt("brains")} brain")
            append(if (st.getJSONObject("brain").getBoolean("onPhone")) " (SLAM + navigation on this phone)\n" else "\n")
            if (!srv.isNull("error")) append("Server  ${srv.getString("error")}\n")
            append("Battery ${st.getInt("batteryPct")} %")
        }
    }
}
