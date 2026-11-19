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
import android.view.WindowManager
import android.widget.Button
import android.widget.LinearLayout
import android.widget.TextView
import org.json.JSONObject

/**
 * Faces the room: shows the link status and the address operators open. The phone is mounted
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
    private val main = Handler(Looper.getMainLooper())
    private val prefs by lazy { getSharedPreferences(TruckService.PREFS, MODE_PRIVATE) }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        applyOrientation()

        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Color.parseColor("#0b1220"))
            setPadding(48, 96, 48, 24) // clear of the status bar in landscape
            fitsSystemWindows = true
        }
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
        row.addView(runBtn); row.addView(sideBtn); row.addView(brainBtn); row.addView(levelBtn)
        root.addView(url); root.addView(row); root.addView(status)
        setContentView(root)

        requestNeeded()
        main.post(object : Runnable {
            override fun run() { refresh(); main.postDelayed(this, 500) }
        })
    }

    override fun onDestroy() { main.removeCallbacksAndMessages(null); super.onDestroy() }

    private fun cameraLeft() = prefs.getBoolean(TruckService.KEY_CAMERA_LEFT, true)

    private fun applyOrientation() {
        requestedOrientation = if (cameraLeft()) ActivityInfo.SCREEN_ORIENTATION_REVERSE_LANDSCAPE
        else ActivityInfo.SCREEN_ORIENTATION_LANDSCAPE
    }

    private fun needed(): Array<String> = buildList {
        add(Manifest.permission.CAMERA)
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
        brainBtn.text = if (brainOn()) "SLAM: on phone" else "SLAM: elsewhere"
        levelBtn.isEnabled = TruckService.latestStatus != null
        val st: JSONObject? = TruckService.latestStatus
        runBtn.text = if (st != null) "Stop link" else "Start link"
        sideBtn.text = "Front camera: truck's ${if (cameraLeft()) "left" else "right"}"
        if (st == null) {
            url.text = "Link stopped"
            status.text = if (missing().isNotEmpty()) "Waiting for permissions: ${missing().joinToString { it.substringAfterLast('.') }}" else ""
            return
        }
        val srv = st.getJSONObject("server")
        val addrs = srv.getJSONArray("addresses")
        url.text = if (addrs.length() == 0) "No network — connect Wi-Fi (or adb forward tcp:${srv.getInt("port")})"
        else (0 until addrs.length()).joinToString("\n") { "http://${addrs.getString(it)}:${srv.getInt("port")}/" }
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
            append("Clients ${cl.getInt("operators")} operator(s), ${cl.getInt("brains")} brain")
            append(if (st.getJSONObject("brain").getBoolean("onPhone")) " (SLAM + navigation on this phone)\n" else "\n")
            if (!srv.isNull("error")) append("Server  ${srv.getString("error")}\n")
            append("Battery ${st.getInt("batteryPct")} %")
        }
    }
}
