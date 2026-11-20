package com.teleplisence.truck

import android.content.Context
import android.os.Handler
import android.os.Looper
import android.util.Log
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import okio.ByteString
import okio.ByteString.Companion.toByteString
import org.json.JSONObject
import java.nio.ByteBuffer
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.TimeUnit

/**
 * Outbound link to the internet relay (relay/relay.py, e.g. https://glub.plub.club). The phone is
 * behind NAT or 4G, so it dials out and keeps one WebSocket open; every operator who logs in on the
 * relay appears here as an ordinary Hub operator (driving, video, brain, calls all work unchanged).
 *
 * Login: POST /api/login with user + password gives a long-lived device token, stored in prefs
 * (the password is never stored). Logging out or a 401 forgets the token.
 *
 * Built-in key: a build with android/truck-key.properties carries a server + device token, so a
 * fresh install goes online on launch with nothing typed. Once online, the token is renewed
 * weekly (POST /api/renew) and the renewed one is kept in prefs, so the key does not run out.
 */
class Uplink(private val ctx: Context, private val hub: Hub) {

    enum class State { OFF, CONNECTING, ONLINE, RETRYING, LOGIN_NEEDED }

    @Volatile var state = State.OFF; private set
    @Volatile var lastError: String? = null; private set
    val operators get() = remote.size

    private val prefs = ctx.getSharedPreferences(TruckService.PREFS, Context.MODE_PRIVATE)
    private val main = Handler(Looper.getMainLooper())
    private val http = OkHttpClient.Builder()
        .pingInterval(20, TimeUnit.SECONDS)        // keeps Cloudflare's idle timeout away, detects dead links
        .connectTimeout(10, TimeUnit.SECONDS)
        .build()
    private var ws: WebSocket? = null
    private var running = false
    private var backoffMs = 1000L
    private val remote = ConcurrentHashMap<Int, Hub.Client>()

    // Logged in by hand → those values; else the built-in key (unless it was logged out or rejected)
    private val baked get() = BuildConfig.RELAY_TOKEN.isNotEmpty() && BuildConfig.RELAY_URL.isNotEmpty() &&
        !prefs.getBoolean(KEY_BAKED_OFF, false)
    val hasBuiltInKey get() = BuildConfig.RELAY_TOKEN.isNotEmpty()
    val url: String? get() = prefs.getString(KEY_URL, null) ?: BuildConfig.RELAY_URL.takeIf { baked }
    val user: String? get() = prefs.getString(KEY_USER, null) ?: BuildConfig.RELAY_USER.takeIf { baked && it.isNotEmpty() }

    /** Current scan-to-drive link (one-time pairing code), or null if the relay has not given one. */
    @Volatile var pairUrl: String? = null; private set
    @Volatile var guestsSignedOutAt = 0L; private set

    private val pairTick = object : Runnable {
        override fun run() {
            requestPairCode()
            main.postDelayed(this, PAIR_REFRESH_MS)
        }
    }

    private fun requestPairCode() {
        if (state == State.ONLINE) ws?.send("""{"t":"pair_new"}""")
    }

    /** Ends every guest session that came from the QR code (users who logged in are unaffected). */
    fun signOutGuests(): Boolean {
        if (state != State.ONLINE) return false
        ws?.send("""{"t":"guests_signout"}""")
        guestsSignedOutAt = System.currentTimeMillis()
        pairUrl = null
        main.postDelayed({ requestPairCode() }, 300)
        return true
    }
    private val token: String? get() = prefs.getString(KEY_TOKEN, null) ?: BuildConfig.RELAY_TOKEN.takeIf { baked }

    /** Swap the token for a fresh one (another year) about once a week while online. */
    private fun renewIfDue() {
        if (System.currentTimeMillis() - prefs.getLong(KEY_RENEWED_AT, 0L) < RENEW_EVERY_MS) return
        val base = url ?: return
        val tok = token ?: return
        Thread {
            runCatching {
                http.newCall(Request.Builder().url("$base/api/renew").header("Authorization", "Bearer $tok")
                    .post(ByteArray(0).toRequestBody(null)).build()).execute().use { r ->
                    val fresh = runCatching { JSONObject(r.body?.string() ?: "").optString("token") }.getOrNull()
                    if (r.isSuccessful && !fresh.isNullOrEmpty()) {
                        prefs.edit().putString(KEY_URL, base).putString(KEY_TOKEN, fresh)
                            .apply { user?.let { putString(KEY_USER, it) } }
                            .putLong(KEY_RENEWED_AT, System.currentTimeMillis()).apply()
                        Log.i(TAG, "device token renewed")
                    } else Log.w(TAG, "renew: HTTP ${r.code}") // older relay without /api/renew: keep the current token
                }
            }.onFailure { Log.w(TAG, "renew failed: ${it.message}") }
        }.start()
    }

    fun start() {
        running = true
        if (token != null && url != null) connect() else state = if (url != null) State.LOGIN_NEEDED else State.OFF
    }

    fun stop() {
        running = false
        main.removeCallbacksAndMessages(null)
        ws?.close(1000, "stopping"); ws = null
        dropAll()
        state = State.OFF
    }

    /** Once a second from TruckService: keeps the relay's /api/status current even with no operators. */
    fun sendStatus(phoneStatus: String) {
        if (state == State.ONLINE) ws?.send(JSONObject().put("to", -1).put("m", phoneStatus).toString())
    }

    fun statusJson(): JSONObject = JSONObject().put("state", state.name).put("url", url).put("user", user)
        .put("operators", operators).put("error", lastError)

    /** Blocking (call off the main thread). Returns null on success or an error message. */
    fun login(rawUrl: String, user: String, password: String): String? {
        val base = normalize(rawUrl) ?: return "Enter the server address, e.g. https://glub.plub.club"
        val body = JSONObject().put("user", user).put("password", password).toString()
            .toRequestBody("application/json".toMediaType())
        return try {
            http.newCall(Request.Builder().url("$base/api/login").post(body).build()).execute().use { r ->
                val js = runCatching { JSONObject(r.body?.string() ?: "") }.getOrNull()
                if (!r.isSuccessful) return js?.optString("error")?.takeIf { it.isNotEmpty() } ?: "HTTP ${r.code}"
                val tok = js?.optString("token")?.takeIf { it.isNotEmpty() } ?: return "the server gave no token"
                prefs.edit().putString(KEY_URL, base).putString(KEY_USER, user).putString(KEY_TOKEN, tok)
                    .putLong(KEY_RENEWED_AT, System.currentTimeMillis()).remove(KEY_BAKED_OFF).apply()
                main.post { ws?.cancel(); ws = null; dropAll(); backoffMs = 1000; lastError = null; if (running) connect() }
                null
            }
        } catch (t: Throwable) {
            "could not reach $base (${t.message})"
        }
    }

    fun logout() {
        // Also stops the built-in key until someone logs in again
        prefs.edit().remove(KEY_TOKEN).putBoolean(KEY_BAKED_OFF, true).apply()
        main.post {
            ws?.close(1000, "logout"); ws = null
            dropAll()
            lastError = null
            state = if (url != null) State.LOGIN_NEEDED else State.OFF
        }
    }

    private fun connect() {
        val base = url ?: return
        val tok = token ?: run { state = State.LOGIN_NEEDED; return }
        state = State.CONNECTING
        val wsUrl = base.replaceFirst("https://", "wss://").replaceFirst("http://", "ws://") + "/uplink"
        val req = Request.Builder().url(wsUrl).header("Authorization", "Bearer $tok").build()
        ws = http.newWebSocket(req, listener)
    }

    private fun retry() {
        if (!running || token == null) return
        state = State.RETRYING
        main.postDelayed({ if (running && ws == null) connect() }, backoffMs)
        backoffMs = (backoffMs * 2).coerceAtMost(30_000)
    }

    private fun dropAll() {
        pairUrl = null
        main.removeCallbacks(pairTick)
        remote.values.forEach { hub.remove(it) }
        remote.clear()
    }

    private fun clientFor(socket: WebSocket, id: Int) = Hub.Client(
        Hub.Role.OPERATOR,
        sendText = { m ->
            // Envelope for the relay: which operator it is for
            if (!socket.send(JSONObject().put("to", id).put("m", m).toString())) throw IllegalStateException("uplink closed")
        },
        sendBinary = { bytes ->
            // Video/map: skip when the uplink is backed up (slow 4G); the next frame replaces it
            if (socket.queueSize() < MAX_QUEUE) {
                val b = ByteBuffer.allocate(4 + bytes.size).putInt(id).put(bytes)
                b.flip()
                socket.send(b.toByteString())
            }
        },
    )

    private val listener = object : WebSocketListener() {
        override fun onOpen(webSocket: WebSocket, response: Response) {
            main.post {
                if (ws !== webSocket) return@post
                state = State.ONLINE; lastError = null; backoffMs = 1000
                main.removeCallbacks(pairTick); main.post(pairTick)
                renewIfDue()
                Log.i(TAG, "online: $url")
            }
        }

        override fun onMessage(webSocket: WebSocket, text: String) {
            if (ws !== webSocket) return
            val env = runCatching { JSONObject(text) }.getOrNull() ?: return
            val id = env.optInt("id", -1)
            when (env.optString("t")) {
                // Scan-to-drive: a fresh one-time code to show as the QR; replace it as soon as one is used
                "pair" -> env.optString("code").takeIf { it.isNotEmpty() }?.let { pairUrl = "$url/pair#k=$it" }
                "pair_used" -> { pairUrl = null; main.post { requestPairCode() } }
                "join" -> if (!remote.containsKey(id)) {
                    val c = clientFor(webSocket, id)
                    remote[id] = c
                    hub.add(c)
                }
                "leave" -> remote.remove(id)?.let { hub.remove(it) }
                "msg" -> remote[id]?.let { hub.onClientText(it, env.optString("m")) }
            }
        }

        override fun onMessage(webSocket: WebSocket, bytes: ByteString) {}

        override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
            webSocket.close(1000, null)
        }

        override fun onClosed(webSocket: WebSocket, code: Int, reason: String) { lost(webSocket, "closed ($code)") }

        override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
            if (response?.code == 401) {
                main.post {
                    if (ws !== webSocket) return@post
                    ws = null; dropAll()
                    // A rejected built-in key is not retried forever: the app then asks for a login
                    val wasBaked = prefs.getString(KEY_TOKEN, null) == null
                    prefs.edit().remove(KEY_TOKEN).apply { if (wasBaked) putBoolean(KEY_BAKED_OFF, true) }.apply()
                    lastError = if (wasBaked) "the built-in key was refused (password changed?) — log in once"
                        else "login expired or password changed — log in again"
                    state = State.LOGIN_NEEDED
                }
                return
            }
            lost(webSocket, response?.let { "HTTP ${it.code}" } ?: t.message ?: t.javaClass.simpleName)
        }
    }

    private fun lost(webSocket: WebSocket, why: String) { main.post {
        if (ws !== webSocket) return@post
        Log.w(TAG, "lost: $why")
        ws = null
        dropAll()
        lastError = why
        retry()
    } }

    companion object {
        const val TAG = "Uplink"
        const val KEY_URL = "relayUrl"
        const val KEY_USER = "relayUser"
        const val KEY_TOKEN = "relayToken"
        const val KEY_BAKED_OFF = "builtInKeyOff"
        const val KEY_RENEWED_AT = "relayRenewedAt"
        const val RENEW_EVERY_MS = 7 * 24 * 3600 * 1000L
        const val MAX_QUEUE = 256 * 1024L
        const val PAIR_REFRESH_MS = 60_000L   // relay keeps each code valid 90 s

        fun normalize(raw: String): String? {
            var s = raw.trim().trimEnd('/')
            if (s.isEmpty()) return null
            if (!s.startsWith("http://") && !s.startsWith("https://")) s = "https://$s"
            return runCatching { java.net.URI(s) }.getOrNull()?.takeIf { it.host != null }?.let { "${it.scheme}://${it.authority}" }
        }
    }
}
