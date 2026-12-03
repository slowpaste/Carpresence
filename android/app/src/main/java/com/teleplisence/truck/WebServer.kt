package com.teleplisence.truck

import android.content.res.AssetManager
import android.util.Log
import fi.iki.elonen.NanoHTTPD
import fi.iki.elonen.NanoWSD
import java.io.IOException
import java.io.InputStream

/**
 * HTTP + WebSocket server on the phone: serves the cockpit (the repo's public/ folder, bundled
 * as APK assets) and the /ws relay, mirroring server.py so the same pages work against either.
 */
class WebServer(
    port: Int,
    private val assets: AssetManager,
    private val hub: Hub,
    private val recorder: RunRecorder?,
    private val statusJson: () -> String,
) : NanoWSD(port) {

    override fun openWebSocket(handshake: IHTTPSession): WebSocket {
        val role = when (handshake.parameters["role"]?.firstOrNull()) {
            "brain" -> Hub.Role.BRAIN
            "face" -> Hub.Role.FACE
            else -> Hub.Role.OPERATOR
        }
        return Socket(handshake, role)
    }

    private inner class Socket(handshake: IHTTPSession, role: Hub.Role) : WebSocket(handshake) {
        val client = Hub.Client(role, { send(it) }, { send(it) }, remoteIp = handshake.remoteIpAddress)

        override fun onOpen() = hub.add(client)
        override fun onClose(code: WebSocketFrame.CloseCode?, reason: String?, initiatedByRemote: Boolean) = hub.remove(client)
        override fun onMessage(frame: WebSocketFrame) {
            when (frame.opCode) {
                WebSocketFrame.OpCode.Text -> hub.onClientText(client, frame.textPayload)
                WebSocketFrame.OpCode.Binary -> hub.onClientBinary(client, frame.binaryPayload)
                else -> {}
            }
        }
        override fun onPong(pong: WebSocketFrame?) {}
        override fun onException(e: IOException?) { Log.w(TAG, "ws: ${e?.message}"); hub.remove(client) }
    }

    override fun serveHttp(session: IHTTPSession): Response {
        val uri = session.uri.substringBefore('?')
        if (uri == "/api/status") return cors(newFixedLengthResponse(Response.Status.OK, "application/json", statusJson()))
        if (uri == "/api/honks") return newFixedLengthResponse(Response.Status.OK, "application/json", honkList())
        // Run logs (RunRecorder): the list, and each run as a .zip
        if (uri == "/api/runs" && recorder != null) return newFixedLengthResponse(Response.Status.OK, "application/json", recorder.list().toString())
        if (uri.startsWith("/api/runs/") && uri.endsWith(".zip") && recorder != null) {
            val name = uri.removePrefix("/api/runs/").removeSuffix(".zip")
            val stream = recorder.zip(name) ?: return newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "no run $name")
            return newChunkedResponse(Response.Status.OK, "application/zip", stream).apply {
                addHeader("Content-Disposition", "attachment; filename=\"$name.zip\"")
            }
        }
        var path = uri.trimStart('/').ifEmpty { "index.html" }
        if (path.endsWith("/")) path += "index.html"
        if (path.contains("..")) return newFixedLengthResponse(Response.Status.FORBIDDEN, MIME_PLAINTEXT, "forbidden")
        val stream: InputStream = try { assets.open(path) } catch (_: IOException) {
            return newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "not found: $path")
        }
        val len = runCatching { assets.openFd(path).use { it.length } }.getOrDefault(-1L)
        val resp = if (len >= 0) newFixedLengthResponse(Response.Status.OK, mime(path), stream, len)
        else newChunkedResponse(Response.Status.OK, mime(path), stream)
        resp.addHeader("Cache-Control", "no-cache")
        return resp
    }

    private fun cors(r: Response) = r.apply { addHeader("Access-Control-Allow-Origin", "*") }

    /** Honk sound files bundled from public/sounds/honks (the user's own), as a JSON list of paths. */
    private fun honkList(): String {
        val names = runCatching { assets.list(HONK_DIR)?.toList() }.getOrNull().orEmpty()
            .filter { it.substringAfterLast('.').lowercase() in HONK_EXTS }.sorted()
        return org.json.JSONArray(names.map { "/$HONK_DIR/$it" }).toString()
    }

    private fun mime(p: String) = when (p.substringAfterLast('.').lowercase()) {
        "html" -> "text/html; charset=utf-8"
        "js", "mjs" -> "text/javascript; charset=utf-8"
        "css" -> "text/css; charset=utf-8"
        "json" -> "application/json"
        "wasm" -> "application/wasm"
        "png" -> "image/png"
        "jpg", "jpeg" -> "image/jpeg"
        "svg" -> "image/svg+xml"
        "glb" -> "model/gltf-binary"
        "ico" -> "image/x-icon"
        "wav" -> "audio/wav"
        "mp3" -> "audio/mpeg"
        "ogg" -> "audio/ogg"
        "m4a" -> "audio/mp4"
        "webm" -> "audio/webm"
        else -> "application/octet-stream"
    }

    /** No read timeout: idle WebSockets (a cockpit just watching) must not be dropped after 5 s. */
    fun startServer() = start(0, true)

    /**
     * HTTPS with the self-signed certificate android/build.sh puts in res/raw/tls.p12. Browsers
     * only give a page the webcam on a secure origin, so operators open https://<phone>:8443/ for calls.
     * Returns false (stays plain HTTP) if the build has no certificate.
     */
    fun useTls(ctx: android.content.Context): Boolean {
        val res = ctx.resources.getIdentifier("tls", "raw", ctx.packageName)
        if (res == 0) return false
        val pass = "teleplisence".toCharArray()
        val ks = java.security.KeyStore.getInstance("PKCS12")
        ctx.resources.openRawResource(res).use { ks.load(it, pass) }
        val kmf = javax.net.ssl.KeyManagerFactory.getInstance(javax.net.ssl.KeyManagerFactory.getDefaultAlgorithm())
        kmf.init(ks, pass)
        makeSecure(makeSSLSocketFactory(ks, kmf), null)
        return true
    }

    companion object {
        const val TAG = "WebServer"
        const val HONK_DIR = "sounds/honks"
        val HONK_EXTS = setOf("wav", "mp3", "ogg", "m4a", "webm")
    }
}
