package com.teleplisence.truck

import android.content.Context
import android.content.Intent
import android.media.AudioAttributes
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.speech.RecognitionListener
import android.speech.RecognizerIntent
import android.speech.SpeechRecognizer
import android.speech.tts.TextToSpeech
import android.speech.tts.UtteranceProgressListener
import android.util.Log
import org.json.JSONObject

/**
 * The AI's voice and ears on the truck screen (public/js/agent-face.js asks, through MainActivity's
 * JavaScript bridge): Android text-to-speech on the loudspeaker, and Android speech recognition,
 * on-device when the phone has it. Only text leaves this class: recognised words go back to the
 * page, never audio. Events go to the page as `agentNative({ev, id, ...})`.
 *
 * Main thread only (SpeechRecognizer requires it).
 */
class AgentVoice(private val ctx: Context, private val emit: (JSONObject) -> Unit) {
    private val main = Handler(Looper.getMainLooper())
    private var tts: TextToSpeech? = null
    private var ttsReady = false
    private var rec: SpeechRecognizer? = null
    private var recId: String? = null
    private var recFallbackTried = false
    private var lastLevelMs = 0L
    private var heard = ""

    init {
        tts = TextToSpeech(ctx.applicationContext) { status ->
            main.post {
                ttsReady = status == TextToSpeech.SUCCESS
                if (!ttsReady) { Log.w(TAG, "text-to-speech unavailable ($status)"); return@post }
                tts?.setAudioAttributes(AudioAttributes.Builder().setUsage(AudioAttributes.USAGE_MEDIA)
                    .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH).build())
                tts?.setOnUtteranceProgressListener(object : UtteranceProgressListener() {
                    override fun onStart(id: String) = post("say_start", id)
                    override fun onDone(id: String) = post("say_done", id)
                    @Deprecated("old API") override fun onError(id: String) = post("say_done", id, JSONObject().put("error", "speech failed"))
                    override fun onError(id: String, code: Int) = post("say_done", id, JSONObject().put("error", "speech failed ($code)"))
                    override fun onStop(id: String, interrupted: Boolean) = post("say_done", id, JSONObject().put("stopped", true))
                    override fun onRangeStart(id: String, start: Int, end: Int, frame: Int) =
                        post("say_range", id, JSONObject().put("start", start).put("end", end))
                })
            }
        }
    }

    private fun post(ev: String, id: String, extra: JSONObject = JSONObject()) { main.post { emit(extra.put("ev", ev).put("id", id)) } }

    /** Speaks [text]; false when speech is unavailable (the page then shows the bubble for a set time). */
    fun speak(id: String, text: String): Boolean {
        val t = tts ?: return false
        if (!ttsReady) return false
        val params = Bundle().apply { putFloat(TextToSpeech.Engine.KEY_PARAM_VOLUME, 1f) }
        return t.speak(text.take(MAX_TEXT), TextToSpeech.QUEUE_FLUSH, params, id) == TextToSpeech.SUCCESS
    }

    fun stopSpeaking() { tts?.stop() }

    /**
     * Listens for up to [maxS] seconds (or until the speaker pauses). Events: listen_ready, listen_level
     * (0..1, ~15 Hz), listen_partial, listen_done {text} or {error}.
     */
    fun listen(id: String, maxS: Double) {
        cancelListening()
        recId = id; heard = ""; recFallbackTried = false
        tts?.stop()
        start(id, preferOnDevice = true)
        main.postDelayed(stopTimer, (maxS.coerceIn(1.0, MAX_LISTEN_S) * 1000).toLong())
    }

    private val stopTimer = Runnable { rec?.stopListening() }

    private fun start(id: String, preferOnDevice: Boolean) {
        val r = when {
            preferOnDevice && Build.VERSION.SDK_INT >= 31 && SpeechRecognizer.isOnDeviceRecognitionAvailable(ctx) ->
                SpeechRecognizer.createOnDeviceSpeechRecognizer(ctx)
            SpeechRecognizer.isRecognitionAvailable(ctx) -> SpeechRecognizer.createSpeechRecognizer(ctx)
            else -> { finish(id, error = "no speech recognition on the truck phone"); return }
        }
        rec = r
        r.setRecognitionListener(object : RecognitionListener {
            override fun onReadyForSpeech(p: Bundle?) { if (recId == id) emit(JSONObject().put("ev", "listen_ready").put("id", id)) }
            override fun onBeginningOfSpeech() {}
            override fun onRmsChanged(db: Float) {
                val now = android.os.SystemClock.uptimeMillis()
                if (recId != id || now - lastLevelMs < 66) return
                lastLevelMs = now
                // Roughly −2 dB (quiet room) to 10 dB (talking close by)
                emit(JSONObject().put("ev", "listen_level").put("id", id).put("level", ((db + 2f) / 12f).coerceIn(0f, 1f).toDouble()))
            }
            override fun onBufferReceived(b: ByteArray?) {}
            override fun onEndOfSpeech() {}
            override fun onError(code: Int) {
                if (recId != id) return
                // The on-device recogniser may lack this language: try the phone's usual one once
                if (!recFallbackTried && (code == SpeechRecognizer.ERROR_LANGUAGE_NOT_SUPPORTED || code == SpeechRecognizer.ERROR_LANGUAGE_UNAVAILABLE ||
                        code == SpeechRecognizer.ERROR_CLIENT || code == SpeechRecognizer.ERROR_SERVER_DISCONNECTED)) {
                    recFallbackTried = true
                    destroyRec()
                    start(id, preferOnDevice = false)
                    return
                }
                if (code == SpeechRecognizer.ERROR_NO_MATCH || code == SpeechRecognizer.ERROR_SPEECH_TIMEOUT) finish(id, text = heard)
                else finish(id, error = errorName(code))
            }
            override fun onResults(b: Bundle?) {
                val best = b?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)?.firstOrNull()
                finish(id, text = best ?: heard)
            }
            override fun onPartialResults(b: Bundle?) {
                val p = b?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)?.firstOrNull() ?: return
                if (p.isNotBlank() && recId == id) { heard = p; emit(JSONObject().put("ev", "listen_partial").put("id", id).put("text", p)) }
            }
            override fun onEvent(t: Int, b: Bundle?) {}
        })
        val intent = Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH).apply {
            putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM)
            putExtra(RecognizerIntent.EXTRA_PARTIAL_RESULTS, true)
            putExtra(RecognizerIntent.EXTRA_PREFER_OFFLINE, true)
            putExtra(RecognizerIntent.EXTRA_MAX_RESULTS, 1)
        }
        runCatching { r.startListening(intent) }.onFailure { finish(id, error = "couldn't start listening: ${it.message}") }
    }

    private fun finish(id: String, text: String? = null, error: String? = null) {
        if (recId != id) return
        recId = null
        main.removeCallbacks(stopTimer)
        destroyRec()
        emit(JSONObject().put("ev", "listen_done").put("id", id).apply {
            if (error != null) put("error", error) else put("text", (text ?: "").trim())
        })
    }

    /** Ends listening now; the page gets listen_done with what was heard so far. */
    fun stopListening() { recId?.let { finish(it, text = heard) } }

    private fun cancelListening() { main.removeCallbacks(stopTimer); recId = null; destroyRec() }

    private fun destroyRec() { runCatching { rec?.destroy() }; rec = null }

    fun close() {
        cancelListening()
        runCatching { tts?.shutdown() }
        tts = null
    }

    private fun errorName(code: Int) = when (code) {
        SpeechRecognizer.ERROR_AUDIO -> "microphone error"
        SpeechRecognizer.ERROR_INSUFFICIENT_PERMISSIONS -> "no microphone permission"
        SpeechRecognizer.ERROR_NETWORK, SpeechRecognizer.ERROR_NETWORK_TIMEOUT -> "speech recognition needs the network"
        SpeechRecognizer.ERROR_RECOGNIZER_BUSY -> "the microphone is busy"
        SpeechRecognizer.ERROR_TOO_MANY_REQUESTS -> "too many requests"
        else -> "speech recognition failed ($code)"
    }

    companion object {
        private const val TAG = "AgentVoice"
        const val MAX_TEXT = 200
        const val MAX_LISTEN_S = 15.0
        const val KEY_VOICE = "aiVoice"      // prefs: the AI may speak aloud (default on)
        const val KEY_LISTEN = "aiListen"    // prefs: the AI may listen (default on)
    }
}
