package com.teleplisence.truck

import android.content.Context
import android.net.wifi.SoftApConfiguration
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import java.net.Inet4Address
import java.net.NetworkInterface

/**
 * The NX1's own Wi-Fi, for driving it directly with no other network, relay or internet: an
 * Android local-only hotspot. Android picks a new name and password every time it starts, so
 * each QR code to join it works for that session only. Phones that join reach the truck's
 * server at the hotspot's address. The NX1's chip runs it alongside its normal Wi-Fi (STA + AP
 * concurrency), so the relay link is unaffected.
 *
 * Main thread only.
 */
object DirectHotspot {
    data class Info(val ssid: String, val pass: String?, val security: String)

    var info: Info? = null; private set
    var error: String? = null; private set
    var starting = false; private set
    private var reservation: WifiManager.LocalOnlyHotspotReservation? = null
    private var before: Set<String> = emptySet()
    private var ip: String? = null
    /** The hotspot's /24 ("10.45.51."), readable from any thread: who is connected through it. */
    @Volatile private var subnet: String? = null
    @Volatile var currentIp: String? = null; private set
    private var failedAtMs = 0L
    private const val TAG = "DirectHotspot"
    private const val RETRY_MS = 10_000L

    /** Starts it unless it is running, starting, or failed less than 10 s ago. */
    fun ensure(ctx: Context) {
        if (reservation != null || starting) return
        if (error != null && SystemClock.elapsedRealtime() - failedAtMs < RETRY_MS) return
        starting = true
        before = TruckService.localAddresses().toSet()
        ip = null
        val wm = ctx.applicationContext.getSystemService(WifiManager::class.java)
        try {
            wm.startLocalOnlyHotspot(object : WifiManager.LocalOnlyHotspotCallback() {
                override fun onStarted(r: WifiManager.LocalOnlyHotspotReservation) {
                    reservation = r; starting = false; error = null
                    info = describe(r)
                    Log.i(TAG, "started: ${info?.ssid}")
                }
                override fun onStopped() { reservation = null; info = null; starting = false; fail("stopped by Android") }
                override fun onFailed(reason: Int) {
                    starting = false
                    fail(when (reason) {
                        ERROR_NO_CHANNEL -> "no free Wi-Fi channel"
                        ERROR_INCOMPATIBLE_MODE -> "can't run alongside the phone's current Wi-Fi or tethering"
                        ERROR_TETHERING_DISALLOWED -> "hotspots are not allowed on this phone"
                        else -> "Android refused (code $reason)"
                    })
                }
            }, Handler(Looper.getMainLooper()))
        } catch (e: SecurityException) {
            starting = false; fail("needs the Nearby Wi-Fi devices permission")
        } catch (e: IllegalStateException) {
            starting = false; fail("already starting a hotspot")
        }
    }

    fun stop() {
        runCatching { reservation?.close() }
        reservation = null; info = null; starting = false; error = null; ip = null; subnet = null; currentIp = null
    }

    private fun fail(why: String) { error = why; failedAtMs = SystemClock.elapsedRealtime(); Log.w(TAG, why) }

    @Suppress("DEPRECATION")
    private fun describe(r: WifiManager.LocalOnlyHotspotReservation): Info? {
        if (Build.VERSION.SDK_INT >= 30) {
            val c = r.softApConfiguration
            val ssid = c.ssid?.trim('"') ?: return null
            val security = when (c.securityType) {
                SoftApConfiguration.SECURITY_TYPE_OPEN -> "nopass"
                SoftApConfiguration.SECURITY_TYPE_WPA3_SAE -> "SAE"
                else -> "WPA" // WPA2, or WPA2/WPA3 transition: joins as WPA
            }
            return Info(ssid, c.passphrase, security)
        }
        val c = r.wifiConfiguration ?: return null
        val pass = c.preSharedKey?.trim('"')
        return Info(c.SSID.trim('"'), pass, if (pass.isNullOrEmpty()) "nopass" else "WPA")
    }

    /**
     * The hotspot's own address (where phones on it reach the truck): its interface (ap0, swlan0,
     * wlan1...) appears once it is up; else any IPv4 address that wasn't there before it started.
     */
    fun address(): String? {
        if (reservation == null) return null
        ip?.let { return it }
        val found = runCatching {
            NetworkInterface.getNetworkInterfaces().toList().filter { it.isUp && !it.isLoopback }
                .flatMap { nif -> nif.inetAddresses.toList().filterIsInstance<Inet4Address>().map { nif.name to it.hostAddress!! } }
        }.getOrDefault(emptyList())
        ip = (found.firstOrNull { (name, _) -> Regex("^(ap|swlan|softap|wlan[1-9])").containsMatchIn(name) }
            ?: found.firstOrNull { (_, a) -> a !in before })?.second
        currentIp = ip
        subnet = ip?.substringBeforeLast('.')?.plus('.')
        return ip
    }

    /** Whether a client at this address joined through the truck's own Wi-Fi. */
    fun isDirectClient(remote: String?): Boolean {
        val s = subnet ?: return false
        return remote?.removePrefix("::ffff:")?.startsWith(s) == true
    }

    /** The standard Wi-Fi QR payload phone cameras offer to join. */
    fun wifiQr(i: Info): String {
        fun esc(s: String) = s.replace(Regex("""([\\;,:"])"""), """\\$1""")
        return if (i.security == "nopass" || i.pass.isNullOrEmpty()) "WIFI:T:nopass;S:${esc(i.ssid)};;"
        else "WIFI:T:${i.security};S:${esc(i.ssid)};P:${esc(i.pass)};;"
    }
}
