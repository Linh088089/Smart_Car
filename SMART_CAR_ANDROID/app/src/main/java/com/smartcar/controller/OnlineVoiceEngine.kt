package com.smartcar.controller

import android.app.Activity
import android.content.BroadcastReceiver
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.provider.Settings
import android.speech.RecognitionListener
import android.speech.RecognizerIntent
import android.speech.SpeechRecognizer
import android.util.Log
import java.util.Locale
import java.util.concurrent.atomic.AtomicReference

/** Candidate language and intent configuration for online Vietnamese ASR */
data class AsrCandidate(
    val language: String,
    val preferOffline: Boolean?,
    val setLanguagePreference: Boolean,
    val description: String
)

internal enum class AsrEndpointMode {
    ACTIVE,
    BASELINE
}

internal data class ActiveEndpointConfig(
    val silenceMs: Long = 800L,
    val minimumSpeechMs: Long = 250L,
    val partialStabilityMs: Long = 350L,
    val noiseDeltaDb: Float = 3f,
    val minimumActivityDb: Float = 2f
)

/** Application-side endpoint detector. It never produces a transcript or a vehicle command. */
internal class ActiveEndpointDetector(
    private val config: ActiveEndpointConfig = ActiveEndpointConfig()
) {
    var noiseFloorDb: Float? = null
        private set
    var speechActive: Boolean = false
        private set
    var silenceStartedAtMs: Long? = null
        private set
    var speechStartedAtMs: Long? = null
        private set
    var lastSpeechAtMs: Long? = null
        private set
    var partialText: String = ""
        private set
    private var partialStableAtMs: Long? = null
    private var endpointConsumed = false

    fun onBeginning(nowMs: Long) {
        speechStartedAtMs = nowMs
        lastSpeechAtMs = nowMs
        speechActive = true
        silenceStartedAtMs = null
    }

    fun onRms(rmsDb: Float, nowMs: Long) {
        val currentFloor = noiseFloorDb
        if (speechStartedAtMs == null) {
            noiseFloorDb = if (currentFloor == null) rmsDb else currentFloor * 0.85f + rmsDb * 0.15f
            return
        }

        val threshold = maxOf(config.minimumActivityDb, (currentFloor ?: Float.NEGATIVE_INFINITY) + config.noiseDeltaDb)
        val active = rmsDb >= threshold
        if (active) {
            speechActive = true
            lastSpeechAtMs = nowMs
            silenceStartedAtMs = null
        } else if (silenceStartedAtMs == null) {
            speechActive = false
            silenceStartedAtMs = nowMs
        }
    }

    fun onPartial(text: String, nowMs: Long) {
        val normalized = text.trim()
        if (normalized.isEmpty()) return
        if (normalized != partialText) {
            partialText = normalized
            partialStableAtMs = nowMs
        } else if (partialStableAtMs == null) {
            partialStableAtMs = nowMs
        }
    }

    fun silenceDurationMs(nowMs: Long): Long = silenceStartedAtMs?.let { (nowMs - it).coerceAtLeast(0L) } ?: 0L

    fun partialStabilityDurationMs(nowMs: Long): Long = partialStableAtMs?.let { (nowMs - it).coerceAtLeast(0L) } ?: 0L

    fun shouldStop(nowMs: Long): Boolean {
        if (endpointConsumed || partialText.isEmpty()) return false
        val speechAt = speechStartedAtMs ?: return false
        val silenceAt = silenceStartedAtMs ?: return false
        if (nowMs - speechAt < config.minimumSpeechMs) return false
        if (nowMs - silenceAt < config.silenceMs) return false
        if (partialStabilityDurationMs(nowMs) < config.partialStabilityMs) return false
        endpointConsumed = true
        return true
    }

    fun reset() {
        noiseFloorDb = null
        speechActive = false
        silenceStartedAtMs = null
        speechStartedAtMs = null
        lastSpeechAtMs = null
        partialText = ""
        partialStableAtMs = null
        endpointConsumed = false
    }
}

/** Uses the system recognition service. No cloud key or automatic fallback to other engines. */
class OnlineVoiceEngine internal constructor(
    private val context: Context,
    private val onTranscript: (String, String) -> Unit,
    private val onStatus: (String) -> Unit,
    private val endpointMode: AsrEndpointMode = AsrEndpointMode.ACTIVE,
    private val endpointConfig: ActiveEndpointConfig = ActiveEndpointConfig()
) : OfflineVoiceEngine {
    private val main = Handler(Looper.getMainLooper())
    private val connectivity = context.getSystemService(ConnectivityManager::class.java)
    private val token = AtomicReference<String?>(null)
    @Volatile private var foreground = false
    @Volatile private var readiness = "LOADING"
    private var hasProvider = false
    private var providerComponent: String = "UNKNOWN"
    private var providerPackage: String = "com.google.android.googlequicksearchbox"
    private var closed = false
    private var registered = false
    private var recognizer: SpeechRecognizer? = null
    private var recognizerSession: String? = null
    private var activeCandidateIndex: Int = 0
    private var partialSeenSession: String? = null
    private var lastPartialText = ""
    private var cycleCounter: Long = 0L
    private var activeCycleId: Long = 0L
    private var cycleStartedAtMs: Long = 0L
    private var endpointDetector = ActiveEndpointDetector(endpointConfig)
    private var endpointLogAtMs: Long = 0L
    private var finalTimeoutRunnable: Runnable? = null
    private var endpointEvaluationRunnable: Runnable? = null
    private var cycleTimeoutRunnable: Runnable? = null

    private val finalResultTimeoutMs = 1500L
    private val recognitionCycleTimeoutMs = 15000L
    private val endpointEvaluationIntervalMs = 100L

    // Candidates: 1) vi-VN standard, 2) vi-VN clean without offline flag, 3) vi clean base language, 4) system default if Vietnamese
    internal val candidates: List<AsrCandidate> by lazy {
        val list = mutableListOf(
            AsrCandidate("vi-VN", preferOffline = false, setLanguagePreference = false, description = "vi-VN standard free-form"),
            AsrCandidate("vi-VN", preferOffline = null, setLanguagePreference = true, description = "vi-VN clean without offline flag"),
            AsrCandidate("vi", preferOffline = null, setLanguagePreference = true, description = "vi clean base language")
        )
        val defaultTag = Locale.getDefault().toLanguageTag()
        if (defaultTag.startsWith("vi", ignoreCase = true) && list.none { it.language.equals(defaultTag, ignoreCase = true) }) {
            list.add(AsrCandidate(defaultTag, preferOffline = null, setLanguagePreference = true, description = "system default ($defaultTag)"))
        }
        list
    }

    private val networkCallback = object : ConnectivityManager.NetworkCallback() {
        override fun onCapabilitiesChanged(network: Network, capabilities: NetworkCapabilities) {
            main.post { updateReadiness() }
        }
        override fun onLost(network: Network) {
            main.post {
                if (!closed && token.get() != null) {
                    val activeSession = token.get()
                    stop()
                    Log.i("SMART_CAR_ASR", "ASR_NETWORK_STATUS status=LOST session=$activeSession")
                    onStatus("NETWORK_UNAVAILABLE")
                }
                updateReadiness()
            }
        }
    }

    fun prepare() {
        hasProvider = SpeechRecognizer.isRecognitionAvailable(context)
        val resolvedService = Settings.Secure.getString(context.contentResolver, "voice_recognition_service")
        providerComponent = resolvedService ?: "com.google.android.googlequicksearchbox/com.google.android.voicesearch.serviceapi.GoogleRecognitionService"
        val split = providerComponent.split("/")
        if (split.isNotEmpty() && split[0].isNotBlank()) {
            providerPackage = split[0]
        }

        Log.i("SMART_CAR_ASR", "ASR_PROVIDER provider=$providerComponent package=$providerPackage")
        Log.i("SMART_CAR_ASR", "ASR_ANDROID_API api=${Build.VERSION.SDK_INT}")
        Log.i("SMART_CAR_ASR", "ASR_SERVICE_AVAILABLE available=$hasProvider")
        Log.i("SMART_CAR_ASR", "ASR_ONLINE_MODE mode=true")

        discoverLanguageCapabilities()

        try {
            connectivity.registerDefaultNetworkCallback(networkCallback)
            registered = true
        } catch (_: RuntimeException) {
            publish("NETWORK_UNAVAILABLE")
            return
        }
        updateReadiness()
    }

    private fun discoverLanguageCapabilities() {
        try {
            val detailsIntent = Intent(RecognizerIntent.ACTION_GET_LANGUAGE_DETAILS).apply {
                setPackage(providerPackage)
            }
            context.sendOrderedBroadcast(
                detailsIntent,
                null,
                object : BroadcastReceiver() {
                    override fun onReceive(c: Context?, i: Intent?) {
                        val extras = getResultExtras(true)
                        val pref = extras?.getString(RecognizerIntent.EXTRA_LANGUAGE_PREFERENCE)
                        val supported = extras?.getStringArrayList(RecognizerIntent.EXTRA_SUPPORTED_LANGUAGES)
                        val isViSupported = supported?.any { it.startsWith("vi", ignoreCase = true) } ?: false
                        Log.i("SMART_CAR_ASR", "ASR_LANGUAGE_DISCOVERY_RESULT pref=$pref supported_count=${supported?.size ?: 0} supported=${supported?.joinToString(",")}")
                        Log.i("SMART_CAR_ASR", "ASR_LANGUAGE_SUPPORTED lang=vi supported=$isViSupported")
                    }
                },
                main,
                Activity.RESULT_OK,
                null,
                null
            )
        } catch (e: Exception) {
            Log.w("SMART_CAR_ASR", "ASR_LANGUAGE_DISCOVERY_RESULT error=${e.message}")
        }
    }

    fun setForeground(active: Boolean) {
        foreground = active
        if (!active) stop()
        else updateReadiness()
    }

    private fun publish(status: String) {
        if (readiness == status) return
        readiness = status
        onStatus(status)
    }

    private fun getNetworkStatusString(): String {
        val caps = connectivity.getNetworkCapabilities(connectivity.activeNetwork) ?: return "DISCONNECTED"
        val wifi = caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)
        val validated = caps.hasCapability(NetworkCapabilities.NET_CAPABILITY_VALIDATED)
        return "wifi=$wifi,validated=$validated"
    }

    private fun updateReadiness() {
        if (closed) return
        val caps = connectivity.getNetworkCapabilities(connectivity.activeNetwork)
        val available = registered && caps?.hasTransport(NetworkCapabilities.TRANSPORT_WIFI) == true &&
            caps.hasCapability(NetworkCapabilities.NET_CAPABILITY_VALIDATED)
        val netStatus = getNetworkStatusString()
        Log.i("SMART_CAR_ASR", "ASR_NETWORK_STATUS $netStatus readiness=${if (!hasProvider) "NO_PROVIDER" else if (!available) "NETWORK_UNAVAILABLE" else "READY"}")
        if (!available) stop()
        publish(if (!hasProvider) "NO_PROVIDER" else if (!available) "NETWORK_UNAVAILABLE" else "READY")
    }

    override fun status() = readiness
    override fun isReady() = readiness == "READY"
    fun isCurrentCapture(value: String) = foreground && token.get() == value

    override fun start(sessionToken: String): Boolean {
        if (!foreground || !isReady() || !token.compareAndSet(null, sessionToken)) return false
        activeCandidateIndex = 0
        Log.i("SMART_CAR_ASR", "ASR_SESSION_START session=$sessionToken")
        main.post { startUtterance(sessionToken, activeCandidateIndex) }
        return true
    }

    private fun startUtterance(session: String, candidateIdx: Int) {
        if (closed || !isCurrentCapture(session) || !isReady()) return
        val candidate = candidates.getOrElse(candidateIdx) { candidates[0] }
        activeCandidateIndex = candidateIdx
        val cycleId = ++cycleCounter
        activeCycleId = cycleId
        cycleStartedAtMs = SystemClock.elapsedRealtime()
        partialSeenSession = null
        lastPartialText = ""
        endpointDetector = ActiveEndpointDetector(endpointConfig)
        endpointLogAtMs = 0L
        Log.i("SMART_CAR_ASR", "ASR_CYCLE_START cycle=$cycleId session=$session candidate=$candidateIdx t=$cycleStartedAtMs")

        try {
            releaseRecognizer()
            val component = ComponentName.unflattenFromString(providerComponent)
            val capture = if (component != null) {
                SpeechRecognizer.createSpeechRecognizer(context, component)
            } else {
                SpeechRecognizer.createSpeechRecognizer(context)
            }
            recognizer = capture
            recognizerSession = session

            Log.i("SMART_CAR_ASR", "ASR_LANGUAGE_REQUESTED lang=${candidate.language} candidate_desc=\"${candidate.description}\" attempt=$candidateIdx session=$session")

            val intent = Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH).apply {
                putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM)
                putExtra(RecognizerIntent.EXTRA_LANGUAGE, candidate.language)
                if (candidate.setLanguagePreference) {
                    putExtra(RecognizerIntent.EXTRA_LANGUAGE_PREFERENCE, candidate.language)
                }
                if (candidate.preferOffline != null) {
                    putExtra(RecognizerIntent.EXTRA_PREFER_OFFLINE, candidate.preferOffline)
                }
                putExtra(RecognizerIntent.EXTRA_PARTIAL_RESULTS, true)
                putExtra(RecognizerIntent.EXTRA_SPEECH_INPUT_COMPLETE_SILENCE_LENGTH_MILLIS, 800L)
                putExtra(RecognizerIntent.EXTRA_SPEECH_INPUT_POSSIBLY_COMPLETE_SILENCE_LENGTH_MILLIS, 600L)
                putExtra(RecognizerIntent.EXTRA_SPEECH_INPUT_MINIMUM_LENGTH_MILLIS, 250L)
                putExtra(RecognizerIntent.EXTRA_MAX_RESULTS, 3)
                putExtra(RecognizerIntent.EXTRA_CALLING_PACKAGE, context.packageName)
            }

            Log.i("SMART_CAR_ASR", "ASR_INTENT_CONFIG model=FREE_FORM lang=${candidate.language} preferOffline=${candidate.preferOffline} callingPackage=${context.packageName} session=$session")

            val listener = object : RecognitionListener {
                private fun current() = recognizer === capture && activeCycleId == cycleId && isCurrentCapture(session)

                override fun onReadyForSpeech(params: Bundle?) {
                    if (current()) Log.i("SMART_CAR_ASR", "ASR_READY_FOR_SPEECH session=$session")
                }
                override fun onBeginningOfSpeech() {
                    if (current()) {
                        val now = SystemClock.elapsedRealtime()
                        endpointDetector.onBeginning(now)
                        Log.i("SMART_CAR_ASR", "ASR_BEGINNING_OF_SPEECH cycle=$cycleId session=$session t=$now")
                        Log.i("SMART_CAR_ASR", "ASR_SPEECH_ACTIVITY active=true cycle=$cycleId session=$session")
                    }
                }
                override fun onRmsChanged(rmsdB: Float) {
                    if (!current() || endpointMode != AsrEndpointMode.ACTIVE) return
                    val now = SystemClock.elapsedRealtime()
                    endpointDetector.onRms(rmsdB, now)
                    if (now - endpointLogAtMs >= 500L) {
                        endpointLogAtMs = now
                        val floor = endpointDetector.noiseFloorDb
                        Log.i("SMART_CAR_ASR", "ASR_RMS_SAMPLE db=$rmsdB cycle=$cycleId session=$session")
                        if (floor != null) {
                            Log.i("SMART_CAR_ASR", "ASR_NOISE_FLOOR db=$floor cycle=$cycleId session=$session")
                        }
                        Log.i("SMART_CAR_ASR", "ASR_SPEECH_ACTIVITY active=${endpointDetector.speechActive} cycle=$cycleId session=$session")
                    }
                }
                override fun onBufferReceived(buffer: ByteArray?) = Unit
                override fun onEndOfSpeech() {
                    if (current()) {
                        Log.i("SMART_CAR_ASR", "ASR_END_OF_SPEECH cycle=$cycleId session=$session")
                        Log.i("SMART_CAR_ASR", "ASR_ENDPOINT_DETECTED source=provider cycle=$cycleId session=$session")
                    }
                }
                override fun onPartialResults(partialResults: Bundle?) {
                    if (!current()) return
                    val partial = partialResults?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)?.firstOrNull()?.trim().orEmpty()
                    if (partial.isEmpty()) return
                    val now = SystemClock.elapsedRealtime()
                    if (endpointMode == AsrEndpointMode.ACTIVE) endpointDetector.onPartial(partial, now)
                    val event = if (partialSeenSession != session) "ASR_FIRST_PARTIAL" else "ASR_PARTIAL_CHANGED"
                    partialSeenSession = session
                    if (partial != lastPartialText) {
                        lastPartialText = partial
                        Log.i("SMART_CAR_ASR", "$event text=\"$partial\" session=$session")
                    }
                }
                override fun onEvent(eventType: Int, params: Bundle?) = Unit

                override fun onError(error: Int) {
                    if (!current()) return
                    val errorSymbol = getErrorSymbol(error)
                    val desc = getErrorDescription(error)
                    val net = getNetworkStatusString()
                    Log.w("SMART_CAR_ASR", "ASR_ERROR code=$error name=$errorSymbol desc=\"$desc\" lang=${candidate.language} provider=$providerComponent mode=online network=$net cycle=$cycleId session=$session")

                    // Controlled diagnostic retry for ERROR_LANGUAGE_NOT_SUPPORTED (12) or ERROR_LANGUAGE_UNAVAILABLE (13)
                    if ((error == 12 || error == 13) && candidateIdx + 1 < candidates.size) {
                        val nextIdx = candidateIdx + 1
                        val nextCandidate = candidates[nextIdx]
                        Log.i("SMART_CAR_ASR", "ASR_RETRY_LANGUAGE next_lang=${nextCandidate.language} desc=\"${nextCandidate.description}\" session=$session")
                        clearRecognitionTimeouts()
                        releaseRecognizer()
                        main.post { startUtterance(session, nextIdx) }
                        return
                    }

                    clearRecognitionTimeouts()
                    Log.i("SMART_CAR_ASR", "ASR_CYCLE_END cycle=$cycleId reason=error elapsed_ms=${SystemClock.elapsedRealtime() - cycleStartedAtMs} session=$session")
                    fail(session, "ANDROID_ASR_ERROR_$error")
                }

                override fun onResults(results: Bundle?) {
                    if (!current()) return
                    clearRecognitionTimeouts()
                    releaseRecognizer()
                    val alternatives = results?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)
                    val text = alternatives?.firstOrNull()?.trim()
                    val scores = results?.getFloatArray(SpeechRecognizer.CONFIDENCE_SCORES)
                    val topScore = scores?.firstOrNull() ?: -1f

                    val finalizedAt = SystemClock.elapsedRealtime()
                    Log.i("SMART_CAR_ASR", "ASR_FINAL text=\"${text ?: ""}\" alts_count=${alternatives?.size ?: 0} cycle=$cycleId t=$finalizedAt session=$session")
                    Log.i("SMART_CAR_ASR", "ASR_CONFIDENCE score=$topScore cycle=$cycleId session=$session")

                    if (text != null && text.length in 1..512 && acceptable(scores, alternatives?.getOrNull(1)?.trim() != text)) {
                        onTranscript(session, text)
                    }

                    // Reset to initial candidate for subsequent utterances
                    activeCandidateIndex = 0
                    Log.i("SMART_CAR_ASR", "ASR_CYCLE_END cycle=$cycleId reason=final elapsed_ms=${finalizedAt - cycleStartedAtMs} session=$session")
                    // Start next utterance within the explicit session
                    main.postDelayed({ startUtterance(session, activeCandidateIndex) }, 350L)
                }
            }
            capture.setRecognitionListener(listener)
            capture.startListening(intent)
            val cycleTimeout = Runnable {
                if (recognizer === capture && activeCycleId == cycleId && isCurrentCapture(session)) {
                    Log.w("SMART_CAR_ASR", "ASR_CYCLE_TIMEOUT timeout_ms=$recognitionCycleTimeoutMs cycle=$cycleId session=$session")
                    clearRecognitionTimeouts()
                    fail(session, "ANDROID_ASR_CYCLE_TIMEOUT")
                }
            }
            cycleTimeoutRunnable = cycleTimeout
            main.postDelayed(cycleTimeout, recognitionCycleTimeoutMs)
            if (endpointMode == AsrEndpointMode.ACTIVE) {
                scheduleEndpointEvaluation(session, cycleId, capture)
            }
        } catch (error: RuntimeException) {
            Log.w("SMART_CAR_ASR", "ASR_ERROR code=-1 name=START_EXCEPTION desc=\"${error.message}\" lang=${candidate.language} provider=$providerComponent mode=online network=${getNetworkStatusString()} session=$session", error)
            fail(session, "ANDROID_ASR_START_ERROR")
        }
    }

    private fun scheduleEndpointEvaluation(session: String, cycleId: Long, capture: SpeechRecognizer) {
        val evaluation = Runnable { evaluateEndpoint(session, cycleId, capture) }
        endpointEvaluationRunnable = evaluation
        main.postDelayed(evaluation, endpointEvaluationIntervalMs)
    }

    private fun evaluateEndpoint(session: String, cycleId: Long, capture: SpeechRecognizer) {
        if (closed || recognizer !== capture || activeCycleId != cycleId || !isCurrentCapture(session)) return
        val now = SystemClock.elapsedRealtime()
        val silenceMs = endpointDetector.silenceDurationMs(now)
        if (silenceMs > 0L && silenceMs % 500L < endpointEvaluationIntervalMs) {
            Log.i("SMART_CAR_ASR", "ASR_SILENCE_DURATION ms=$silenceMs cycle=$cycleId session=$session")
        }
        if (endpointDetector.shouldStop(now)) {
            Log.i("SMART_CAR_ASR", "ASR_ACTIVE_ENDPOINT_DETECTED silence_ms=$silenceMs threshold_ms=${endpointConfig.silenceMs} cycle=$cycleId session=$session")
            requestStopListening(session, cycleId, capture)
            return
        }
        scheduleEndpointEvaluation(session, cycleId, capture)
    }

    private fun requestStopListening(session: String, cycleId: Long, capture: SpeechRecognizer) {
        if (closed || recognizer !== capture || activeCycleId != cycleId || !isCurrentCapture(session)) return
        Log.i("SMART_CAR_ASR", "ASR_STOP_LISTENING_REQUESTED cycle=$cycleId session=$session")
        capture.stopListening()
        val timeout = Runnable {
            if (recognizer === capture && activeCycleId == cycleId && isCurrentCapture(session)) {
                Log.w("SMART_CAR_ASR", "ASR_FINAL_TIMEOUT timeout_ms=$finalResultTimeoutMs cycle=$cycleId session=$session")
                clearRecognitionTimeouts()
                fail(session, "ANDROID_ASR_FINAL_TIMEOUT")
            }
        }
        finalTimeoutRunnable = timeout
        main.postDelayed(timeout, finalResultTimeoutMs)
    }

    private fun clearRecognitionTimeouts() {
        endpointEvaluationRunnable?.let { main.removeCallbacks(it) }
        endpointEvaluationRunnable = null
        finalTimeoutRunnable?.let { main.removeCallbacks(it) }
        finalTimeoutRunnable = null
        cycleTimeoutRunnable?.let { main.removeCallbacks(it) }
        cycleTimeoutRunnable = null
    }

    private fun fail(session: String, status: String) {
        if (!token.compareAndSet(session, null)) return
        clearRecognitionTimeouts()
        Log.i("SMART_CAR_ASR", "ASR_SESSION_CANCELLED reason=\"failed: $status\" session=$session")
        releaseRecognizer()
        onStatus(status)
    }

    private fun releaseRecognizer() {
        val capture = recognizer
        recognizer = null
        recognizerSession = null
        capture?.destroy()
    }

    override fun stop() {
        val old = token.getAndSet(null) ?: return
        clearRecognitionTimeouts()
        Log.i("SMART_CAR_ASR", "ASR_SESSION_CANCELLED reason=\"stop called\" session=$old")
        main.post {
            if (recognizerSession == old) releaseRecognizer()
        }
    }

    fun close() {
        closed = true
        stop()
        main.removeCallbacksAndMessages(null)
        releaseRecognizer()
        if (registered) connectivity.unregisterNetworkCallback(networkCallback)
    }

    internal companion object {
        fun getErrorSymbol(code: Int): String = when (code) {
            SpeechRecognizer.ERROR_NETWORK_TIMEOUT -> "ERROR_NETWORK_TIMEOUT"
            SpeechRecognizer.ERROR_NETWORK -> "ERROR_NETWORK"
            SpeechRecognizer.ERROR_AUDIO -> "ERROR_AUDIO"
            SpeechRecognizer.ERROR_SERVER -> "ERROR_SERVER"
            SpeechRecognizer.ERROR_CLIENT -> "ERROR_CLIENT"
            SpeechRecognizer.ERROR_SPEECH_TIMEOUT -> "ERROR_SPEECH_TIMEOUT"
            SpeechRecognizer.ERROR_NO_MATCH -> "ERROR_NO_MATCH"
            SpeechRecognizer.ERROR_RECOGNIZER_BUSY -> "ERROR_RECOGNIZER_BUSY"
            SpeechRecognizer.ERROR_INSUFFICIENT_PERMISSIONS -> "ERROR_INSUFFICIENT_PERMISSIONS"
            10 -> "ERROR_TOO_MANY_REQUESTS"
            11 -> "ERROR_SERVER_DISCONNECTED"
            12 -> "ERROR_LANGUAGE_NOT_SUPPORTED"
            13 -> "ERROR_LANGUAGE_UNAVAILABLE"
            14 -> "ERROR_CANNOT_CHECK_SUPPORT"
            else -> "ERROR_UNKNOWN_$code"
        }

        fun getErrorDescription(code: Int): String = when (code) {
            SpeechRecognizer.ERROR_NETWORK_TIMEOUT -> "Network timeout"
            SpeechRecognizer.ERROR_NETWORK -> "Network error"
            SpeechRecognizer.ERROR_AUDIO -> "Audio recording error"
            SpeechRecognizer.ERROR_SERVER -> "Server error"
            SpeechRecognizer.ERROR_CLIENT -> "Client error"
            SpeechRecognizer.ERROR_SPEECH_TIMEOUT -> "Speech timeout (no speech detected)"
            SpeechRecognizer.ERROR_NO_MATCH -> "No recognition match"
            SpeechRecognizer.ERROR_RECOGNIZER_BUSY -> "Recognition service busy"
            SpeechRecognizer.ERROR_INSUFFICIENT_PERMISSIONS -> "Insufficient permissions"
            10 -> "Too many requests"
            11 -> "Server disconnected"
            12 -> "Language not supported by provider"
            13 -> "Language unavailable offline"
            14 -> "Cannot check support"
            else -> "Unknown error ($code)"
        }

        fun acceptable(scores: FloatArray?, differentAlternate: Boolean): Boolean {
            val top = scores?.firstOrNull() ?: return true
            if (top == -1f) return true // Android permits providers to omit confidence.
            if (!top.isFinite() || top !in 0.65f..1f) return false
            val second = scores?.getOrNull(1) ?: return true
            return !differentAlternate || second == -1f || (second.isFinite() && top - second >= 0.10f)
        }
    }
}
