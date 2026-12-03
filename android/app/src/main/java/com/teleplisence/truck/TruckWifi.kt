package com.teleplisence.truck

import android.content.Context
import android.net.wifi.WifiManager
import android.net.wifi.WifiNetworkSuggestion
import android.os.Build
import android.util.Log
import org.json.JSONArray
import org.json.JSONObject

/**
 * Wi-Fi networks for the NX1, set from a cockpit (its Driving menu) instead of the phone's
 * keyboard, which sits under the lidar. Only accepted from a phone connected through the
 * truck's own Wi-Fi (DirectHotspot): relay and other-network operators can list but not change.
 *
 * Uses Android's network suggestions: the phone joins a suggested network by itself when it is
 * in range and no network saved in Settings is better. Android asks once, the first time a
 * suggestion is in range, with a notification on the NX1 ("Allow suggested Wi-Fi networks?").
 * Passwords are handed to Android only: never stored by the app, logged or sent back.
 */
object TruckWifi {
    private const val TAG = "TruckWifi"
    @Volatile private var approval = "unknown"
    @Volatile private var listening = false

    private fun wm(ctx: Context) = ctx.applicationContext.getSystemService(WifiManager::class.java)

    /** One wifi_* request from an operator; the reply goes back to that operator only. */
    fun handle(ctx: Context, type: String, req: JSONObject, direct: Boolean): JSONObject {
        if (Build.VERSION.SDK_INT < 30) return state(ctx, direct).put("error", "needs Android 11 or newer on the truck phone")
        watchApproval(ctx)
        val result = when (type) {
            "wifi_add" -> if (!direct) "connect through the truck's own Wi-Fi to change networks" else add(ctx, req.optString("ssid"), req.optString("password"))
            "wifi_remove" -> if (!direct) "connect through the truck's own Wi-Fi to change networks" else remove(ctx, req.optString("ssid"))
            else -> null
        }
        return state(ctx, direct).apply { if (result != null) put(if (result.startsWith("ok")) "result" else "error", result) }
    }

    private fun state(ctx: Context, direct: Boolean): JSONObject {
        val nets = if (Build.VERSION.SDK_INT >= 30) runCatching { wm(ctx).networkSuggestions.mapNotNull { it.ssid?.trim('"') }.distinct() }.getOrDefault(emptyList()) else emptyList()
        val hotspot = DirectHotspot.currentIp
        val lan = TruckService.localAddresses().filter { it != hotspot }
        return JSONObject().put("type", "wifi_state").put("direct", direct).put("networks", JSONArray(nets))
            .put("approval", approval).put("addresses", JSONArray(lan))
    }

    private fun add(ctx: Context, ssid: String, pass: String): String {
        val ssidBytes = ssid.toByteArray(Charsets.UTF_8).size
        if (ssidBytes !in 1..32) return "the network name must be 1 to 32 bytes"
        if (pass.isNotEmpty() && pass.length !in 8..63) return "a Wi-Fi password is 8 to 63 characters (leave it empty for an open network)"
        val wm = wm(ctx)
        // Replace any earlier suggestion for this name (a changed password)
        val old = wm.networkSuggestions.filter { it.ssid?.trim('"') == ssid }
        if (old.isNotEmpty()) wm.removeNetworkSuggestions(old)
        fun base() = WifiNetworkSuggestion.Builder().setSsid(ssid)
        val tries = if (pass.isEmpty()) listOf(listOf(base().build()))
        else listOf(
            // WPA2 and WPA3 are separate suggestions: one of each covers either kind of router
            listOf(base().setWpa2Passphrase(pass).build(), base().setWpa3Passphrase(pass).build()),
            listOf(base().setWpa2Passphrase(pass).build()), // phones without WPA3 support
        )
        var status = -1
        for (s in tries) {
            status = wm.addNetworkSuggestions(s)
            if (status == WifiManager.STATUS_NETWORK_SUGGESTIONS_SUCCESS) {
                Log.i(TAG, "added ${s.size} suggestion(s)")
                return "ok: saved \"$ssid\"; the truck joins it when it is in range"
            }
        }
        return when (status) {
            WifiManager.STATUS_NETWORK_SUGGESTIONS_ERROR_APP_DISALLOWED -> "Android has blocked this app's networks: allow them in the NX1's Settings → Apps → Special app access → Wi-Fi control"
            WifiManager.STATUS_NETWORK_SUGGESTIONS_ERROR_ADD_EXCEEDS_MAX_PER_APP -> "too many saved networks: remove one first"
            WifiManager.STATUS_NETWORK_SUGGESTIONS_ERROR_ADD_INVALID -> "Android rejected the network name or password"
            WifiManager.STATUS_NETWORK_SUGGESTIONS_ERROR_RESTRICTED_BY_ADMIN -> "Wi-Fi changes are restricted on this phone"
            else -> "Android refused to save it (code $status)"
        }
    }

    private fun remove(ctx: Context, ssid: String): String {
        val wm = wm(ctx)
        val old = wm.networkSuggestions.filter { it.ssid?.trim('"') == ssid }
        if (old.isEmpty()) return "\"$ssid\" isn't saved"
        val status = wm.removeNetworkSuggestions(old)
        return if (status == WifiManager.STATUS_NETWORK_SUGGESTIONS_SUCCESS) "ok: removed \"$ssid\"" else "Android refused to remove it (code $status)"
    }

    /** Whether Android lets this app's networks be used (Android 12+ reports it; asked once). */
    private fun watchApproval(ctx: Context) {
        if (listening || Build.VERSION.SDK_INT < 31) return
        listening = true
        runCatching {
            wm(ctx).addSuggestionUserApprovalStatusListener(ctx.mainExecutor) { status ->
                approval = when (status) {
                    WifiManager.STATUS_SUGGESTION_APPROVAL_APPROVED_BY_USER,
                    WifiManager.STATUS_SUGGESTION_APPROVAL_APPROVED_BY_CARRIER_PRIVILEGE -> "approved"
                    WifiManager.STATUS_SUGGESTION_APPROVAL_PENDING -> "pending"
                    WifiManager.STATUS_SUGGESTION_APPROVAL_REJECTED_BY_USER -> "rejected"
                    else -> "unknown"
                }
            }
        }.onFailure { listening = false }
    }
}
