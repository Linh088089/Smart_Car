package com.smartcar.controller

import android.util.Log
import android.webkit.JavascriptInterface

/** Narrow bridge: readiness, start/stop, TTS speak. No control/CAN API. */
class OfflineVoiceBridge(
    private val engine: OfflineVoiceEngine,
    private val onError: (String) -> Unit,
    private val micGranted: () -> Boolean,
    private val requestMic: () -> Unit,
    private val startCapture: (String) -> Boolean,
    private val stopCapture: () -> Unit,
    /** Speak text via Android TTS; returns false if TTS unavailable or mic is live. */
    private val speak: (String) -> Boolean
) {
    @JavascriptInterface fun isReady(): Boolean = engine.isReady()
    @JavascriptInterface fun modelStatus(): String = engine.status()
    @JavascriptInterface fun backend(): String = if (engine is OnlineVoiceEngine) "ANDROID_ONLINE" else "ANDROID_OFFLINE"

    @JavascriptInterface fun syncStatus(): String {
        val status = engine.status()
        Log.i("SMART_CAR_ASR", "VOICE_STATUS_SYNC status=$status ready=${engine.isReady()}")
        return status
    }

    @JavascriptInterface fun startListening(sessionToken: String): Boolean {
        if (!sessionToken.matches(Regex("[a-f0-9]{32}"))) return false
        if (!micGranted()) {
            requestMic()
            onError("microphone-permission-required")
            return false
        }
        Log.i("SMART_CAR_ASR", "offline_start status=${engine.status()}")
        val started = startCapture(sessionToken)
        if (!started) onError("offline-model-unavailable")
        return started
    }

    @JavascriptInterface fun stopListening() {
        stopCapture()
        Log.i("SMART_CAR_ASR", "offline_stop")
    }

    /**
     * Called from JS to speak a TTS response (e.g. query results, command confirmations).
     * Text is validated server-side by the voice controller; this bridge only sanitises length.
     * Returns true if TTS was queued, false if unavailable.
     */
    @JavascriptInterface fun speak(text: String): Boolean {
        if (text.isBlank() || text.length > 300) return false
        return speak.invoke(text)
    }
}
