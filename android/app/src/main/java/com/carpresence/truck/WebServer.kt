package com.carpresence.truck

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
    private val statusJson: () -> String,
) : NanoWSD(port) {

    override fun openWebSocket(handshake: IHTTPSession): WebSocket {
        val role = when (handshake.parameters["role"]?.firstOrNull()) {
            "brain" -> Hub.Role.BRAIN
            else -> Hub.Role.OPERATOR
        }
        return Socket(handshake, role)
    }

    private inner class Socket(handshake: IHTTPSession, role: Hub.Role) : WebSocket(handshake) {
        val client = Hub.Client(role, { send(it) }, { send(it) })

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
        else -> "application/octet-stream"
    }

    /** No read timeout: idle WebSockets (a cockpit just watching) must not be dropped after 5 s. */
    fun startServer() = start(0, true)

    companion object { const val TAG = "WebServer" }
}
