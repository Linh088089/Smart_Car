package com.smartcar.controller

/** Serializes bridge/lifecycle operations with callbacks from the TTS binder. */
internal class VoiceAudioPolicy(private val now: () -> Long) {
    private var foreground = false
    private var listening = false
    private var utterance: String? = null
    private var quietAfter = 0L
    private var serial = 0L

    @Synchronized fun resume() { foreground = true }

    @Synchronized fun start(cancelSpeech: () -> Boolean, startCapture: (Long) -> Boolean): Boolean {
        if (!foreground) return false
        if (utterance != null) {
            if (!cancelSpeech()) return false // Do not start control capture on top of an uncancelled speaker.
            utterance = null
            quietAfter = now() + SPEAKER_TAIL_MS
        }
        if (!startCapture(quietAfter)) return false
        listening = true
        return true
    }

    @Synchronized fun stop(stopCapture: () -> Unit) {
        stopCapture()
        listening = false
    }

    @Synchronized fun pause(stopCapture: () -> Unit, cancelSpeech: () -> Boolean) {
        foreground = false
        stop(stopCapture)
        if (utterance != null && cancelSpeech()) {
            utterance = null
            quietAfter = now() + SPEAKER_TAIL_MS
        }
    }

    @Synchronized fun speak(queue: (String) -> Boolean): Boolean {
        if (!foreground || listening) return false
        val id = "smartcar_${++serial}"
        // Retain any previous outstanding utterance if the replacement cannot be queued.
        val previous = utterance
        utterance = id
        if (queue(id)) return true
        if (utterance == id) utterance = previous
        return false
    }

    @Synchronized fun completed(id: String?) {
        if (id == null || utterance != id) return
        utterance = null
        quietAfter = now() + SPEAKER_TAIL_MS
    }

    companion object {
        // Entry-only acoustic tail after actual outside-mode playback. Never applied to suppressed acknowledgments.
        const val SPEAKER_TAIL_MS = 400L
    }
}
