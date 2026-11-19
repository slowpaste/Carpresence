package com.teleplisence.truck

import android.annotation.SuppressLint
import android.content.Context
import android.util.Log
import android.webkit.ConsoleMessage
import android.webkit.WebChromeClient
import android.webkit.WebView
import android.webkit.WebViewClient

/**
 * Runs the SLAM + navigation brain (public/brain.html, the same JS the cockpit uses) in an
 * off-screen WebView on the phone. It talks to the truck link over the local WebSocket like any
 * other client, so it can equally be run on a laptop or server by opening /brain.html there.
 */
class BrainHost(private val ctx: Context, private val port: Int) {
    private var web: WebView? = null
    @Volatile var lastLog: String? = null; private set

    @SuppressLint("SetJavaScriptEnabled")
    fun start() {
        if (web != null) return
        web = WebView(ctx).apply {
            settings.javaScriptEnabled = true
            settings.domStorageEnabled = true
            webViewClient = WebViewClient()
            webChromeClient = object : WebChromeClient() {
                override fun onConsoleMessage(m: ConsoleMessage): Boolean {
                    lastLog = "${m.messageLevel()}: ${m.message()} (${m.sourceId().substringAfterLast('/')}:${m.lineNumber()})"
                    Log.i(TAG, lastLog!!)
                    return true
                }
            }
            onResume()
            resumeTimers()
            loadUrl("http://127.0.0.1:$port/brain.html")
        }
    }

    fun stop() {
        web?.apply { stopLoading(); loadUrl("about:blank"); destroy() }
        web = null
    }

    companion object { const val TAG = "Brain" }
}
