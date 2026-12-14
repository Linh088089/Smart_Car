package com.smartcar.controller

import android.content.Context
import android.content.pm.PackageManager
import android.media.AudioFormat
import android.media.AudioRecord
import android.media.MediaRecorder
import android.media.audiofx.AcousticEchoCanceler
import android.media.audiofx.NoiseSuppressor
import android.os.SystemClock
import android.util.Log
import com.k2fsa.sherpa.onnx.*
import java.io.File
import java.io.FileOutputStream
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicReference

/**
 * Sherpa-ONNX Zipformer-30M INT8 (2026-02-09) offline voice engine for Group A v6.
 *
 * Replaces Vosk+grammar which had two critical issues:
 *  1. Grammar words silently dropped ("Ignoring word missing in vocabulary") because
 *     Java JSONArray encodes Vietnamese Unicode differently from Vosk's symbol table.
 *  2. Without a valid grammar the recognizer fell back to free-decode with WER ~32%.
 *
 * This engine:
 *  - Uses full Vietnamese BPE vocabulary (no closed grammar, no missing-word risk).
 *  - Produces lowercase transcript forwarded to voice-command-parser.js intent extractor.
 *  - Enables NoiseSuppressor + AcousticEchoCanceler when hardware-supported.
 *  - Uses energy-based VAD with a separate, bounded decoder worker.
 *  - VoskOfflineVoiceEngine is preserved in OfflineVoiceEngine.kt for rollback.
 */
class SherpaVoiceEngine(
    private val context: Context,
    private val onTranscript: (String, String, Long) -> Unit,
    private val onStatus: (String) -> Unit,
    private val onCaptureError: (String, String) -> Unit,
    private val onPartial: (String, String, Long) -> Unit = { _, _, _ -> }
) : OfflineVoiceEngine {

    private val MODEL_DIR  = "sherpa-vi-30m"
    private val executor: ExecutorService = Executors.newSingleThreadExecutor()
    private val decoder: ExecutorService = Executors.newSingleThreadExecutor()
    private class Capture(val token: String, val quietAfter: Long) {
        @Volatile var failed = false
        @Volatile var previewSegment = 0L
        @Volatile var allowPartial = true
    }
    private data class Job(val session: Capture, val segment: Long, val pcm: FloatArray,
                           val endedAt: Long, val stats: VadGate.Stats? = null)
    private val queue = RecognitionQueue<Job>(2)
    private val capture = AtomicReference<Capture?>(null)
    @Volatile private var recognizer: OfflineRecognizer? = null
    @Volatile private var closed = false
    @Volatile private var statusValue = "LOADING"

    init { decoder.execute(::decodeLoop) }

    fun prepare() {
        executor.execute {
            try {
                Log.i(TAG, "SHERPA_MODEL_EXTRACT_START")
                val dir = unpackModel()
                Log.i(TAG, "SHERPA_MODEL_EXTRACT_OK dir=$dir")

                val transducer = OfflineTransducerModelConfig(
                    encoder = "$dir/encoder.int8.onnx",
                    decoder = "$dir/decoder.onnx",
                    joiner  = "$dir/joiner.int8.onnx"
                )
                val modelCfg = OfflineModelConfig(
                    transducer  = transducer,
                    tokens      = "$dir/tokens.txt",
                    numThreads  = 2,
                    debug       = false,
                    modelingUnit = "bpe",
                    bpeVocab    = "$dir/bpe.vocab"
                )
                val featCfg = FeatureConfig(sampleRate = 16000, featureDim = 80)
                val recCfg  = OfflineRecognizerConfig(
                    featConfig    = featCfg,
                    modelConfig   = modelCfg,
                    decodingMethod = "modified_beam_search",   // hotword biasing requires beam search; v2: 4 paths (3% faster, same accuracy in bench)
                    maxActivePaths = 4,   // v2 candidate (v1 = 8): chosen for speed; its effect on accuracy is NOT yet measured on tablet speech
                    hotwordsFile  = "$dir/hotwords.txt",       // vehicle-control vocabulary, biases tiếng/tiến tonal confusions
                    hotwordsScore = 1.5f,
                    blankPenalty  = 0.0f                        // V6.3 P1: avoid forcing silence/noise blips into short tokens like "đi"
                )
                // assetManager MUST be null when paths are absolute (filesystem, not APK assets).
                val modelInitStart = SystemClock.elapsedRealtime()
                val loaded = OfflineRecognizer(null, recCfg)
                synchronized(this) {
                    if (closed) { loaded.release(); return@execute }
                    recognizer = loaded
                    statusValue = "READY"
                }
                onStatus(statusValue)
                Log.i(TAG, "SHERPA_MODEL_READY native_init_ms=${SystemClock.elapsedRealtime() - modelInitStart}")
            } catch (e: Exception) {
                statusValue = "MODEL_ERROR"
                onStatus(statusValue)
                Log.e(TAG, "SHERPA_MODEL_ERROR", e)
            }
        }
    }

    override fun isReady() = statusValue == "READY" && recognizer != null
    override fun status() = statusValue

    override fun start(sessionToken: String): Boolean = start(sessionToken, 0L)

    @Synchronized fun start(sessionToken: String, quietAfter: Long): Boolean {
        if (closed || !isReady()) return false
        val session = Capture(sessionToken, quietAfter)
        capture.set(session)
        queue.clear()
        executor.execute {
            try { runCapture(session) }
            catch (e: Exception) {
                Log.e(TAG, "SHERPA_CAPTURE_ERROR", e)
                fail(session, "RECOGNITION_ERROR")
            }
        }
        return true
    }

    @Synchronized override fun stop() { capture.set(null); queue.clear() }
    private fun current(session: Capture) = capture.get() === session && !session.failed
    fun isCurrentCapture(token: String) = capture.get()?.let { it.token == token && !it.failed } == true
    fun isLatestCapture(token: String) = capture.get()?.token == token

    @Synchronized private fun fail(session: Capture, reason: String) {
        if (!current(session)) return
        session.failed = true
        queue.clear()
        Log.w(TAG, "SHERPA_CAPTURE_ABORT reason=$reason")
        onCaptureError(session.token, reason)
    }

    @Synchronized private fun submit(job: Job) {
        if (!current(job.session)) return
        if (job.stats == null) {
            queue.offerPartial(job)
        } else if (!queue.offerFinal(job)) {
            // V6.3 P1: never kill the capture session on transient decode backlog;
            // flush stale queued items and keep the newest utterance alive.
            queue.clear()
            Log.w(TAG, "SHERPA_QUEUE_FLUSHED_FOR_FINAL seg=${job.segment}")
            if (!queue.offerFinal(job)) {
                Log.w(TAG, "SHERPA_FINAL_DROPPED_BACKLOG seg=${job.segment}")
            }
        }
    }

    @Synchronized fun expireFinal(token: String) {
        // V6.3 P1: drop a single late bridge delivery without killing the active mic session.
        Log.w(TAG, "SHERPA_STALE_BRIDGE_DROP current=${capture.get()?.token == token}")
    }

    private fun runCapture(session: Capture) {
        if (!current(session)) return
        if (context.checkSelfPermission(android.Manifest.permission.RECORD_AUDIO)
                != PackageManager.PERMISSION_GRANTED) { fail(session, "MIC_PERMISSION_DENIED"); return }

        val captureSetupAt = SystemClock.elapsedRealtime()
        val minBuf = AudioRecord.getMinBufferSize(16000,
            AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT)
        val audio = AudioRecord(
            MediaRecorder.AudioSource.VOICE_RECOGNITION, 16000,
            AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT,
            maxOf(minBuf * 4, 32000)
        )
        // Only effects the tablet really provides are enabled (measured: NoiseSuppressor is NOT available on this Huawei).
        // AGC is deliberately left off: it pumps the gain on 1-word commands and raises motor noise between words.
        val ns  = if (NoiseSuppressor.isAvailable())
                      runCatching { NoiseSuppressor.create(audio.audioSessionId) }.getOrNull() else null
        val aec = if (AcousticEchoCanceler.isAvailable())
                      runCatching { AcousticEchoCanceler.create(audio.audioSessionId) }.getOrNull() else null
        val buffer = ByteArray(FRAME_BYTES)
        val samples = FloatArray(FRAME_BYTES / 2)
        val preRoll = ArrayDeque<FloatArray>()
        val vad = VadGate()
        val pcm = PcmBuf(16000 * 9)
        var frameIdx = 0L
        var segment = 0L
        var partialOffered = false
        var offset = 0
        var lastDropLog = -2000L
        var observedSoftLimits = 0
        var firstPcm = true
        var firstVadFrame = true

        try {
            if (!current(session)) return
            runCatching { ns?.enabled = true }
            runCatching { aec?.enabled = true }
            audio.startRecording()
            Log.i(TAG, "SHERPA_AUDIO_START ns=${ns?.enabled == true} aec=${aec?.enabled == true} " +
                "bufBytes=${maxOf(minBuf * 4, 32000)} entry_tail_ms=${(session.quietAfter - SystemClock.elapsedRealtime()).coerceAtLeast(0L)}")
            while (current(session)) {
                val n = audio.read(buffer, offset, buffer.size - offset)
                if (!current(session)) break
                if (n < 0) { fail(session, "ASR_AUDIO_ERROR"); break }
                offset += n
                if (offset != buffer.size) continue
                offset = 0
                val wallNow = SystemClock.elapsedRealtime()
                if (firstPcm) {
                    firstPcm = false
                    Log.i(TAG, "SHERPA_FIRST_PCM setup_ms=${wallNow - captureSetupAt} bytes=${buffer.size}")
                }
                // Only the initial tail of actual outside-mode TTS can be excluded. Acknowledgments
                // in this mode never reach TTS and cannot mutate capture state.
                if (wallNow < session.quietAfter + (if (session.quietAfter > 0) FRAME_MS else 0)) continue
                var dc = 0.0
                for (i in samples.indices) {
                    val v = ((buffer[i * 2 + 1].toInt() shl 8) or (buffer[i * 2].toInt() and 0xFF)).toShort()
                    samples[i] = v / 32768.0f; dc += samples[i]
                }
                val mean = (dc / samples.size).toFloat()
                for (i in samples.indices) samples[i] -= mean
                val streamMs = frameIdx++ * FRAME_MS
                val rms = rmsOf(buffer, buffer.size)
                val decision = vad.onFrame(streamMs, rms)
                if (firstVadFrame) {
                    firstVadFrame = false
                    Log.i(TAG, "SHERPA_VAD_INPUT rms=${rms.toInt()} nf=${vad.noiseFloor.toInt()} " +
                        "gate=${vad.openGate().toInt()} action=${decision.action}")
                }
                decision.stats?.takeIf { it.reason == "ADAPTIVE_TAIL" || it.reason == "ADAPTIVE_TAIL/too_weak" }?.let {
                    Log.i(TAG, "SHERPA_VAD_ADAPT frames=${it.frames} nf_onset=${it.nfOnset.toInt()} " +
                        "nf_end=${it.nfEnd.toInt()} gate=${it.openGate.toInt()} action=${decision.action}")
                }
                if (observedSoftLimits != vad.softCapCount) {
                    observedSoftLimits = vad.softCapCount
                    Log.i(TAG, "SHERPA_SOFT_LIMIT count=$observedSoftLimits")
                }
                when (decision.action) {
                    VadGate.Action.OPEN -> {
                        session.previewSegment = ++segment
                        partialOffered = false
                        pcm.clear(); for (f in preRoll) pcm.add(f); preRoll.clear(); pcm.add(samples)
                    }
                    VadGate.Action.CONTINUE -> {
                        pcm.add(samples)
                        if (!partialOffered && vad.previewAllowed && session.allowPartial && pcm.size in PARTIAL_MIN_SAMPLES..PARTIAL_MAX_SAMPLES &&
                            vad.liveCredibleFrames() >= 6) {
                            partialOffered = true
                            submit(Job(session, segment, pcm.copy(), wallNow))
                        }
                    }
                    VadGate.Action.EMIT -> {
                        session.previewSegment = 0
                        pcm.add(samples)
                        val stats = checkNotNull(decision.stats)
                        pcm.dropTail(stats.trimFrames * samples.size)
                        submit(Job(session, segment, pcm.copy(), wallNow, stats))
                        pcm.clear()
                    }
                    VadGate.Action.DISCARD -> {
                        session.previewSegment = 0
                        pcm.clear(); preRoll.clear()
                        if (decision.stats != null && wallNow - lastDropLog >= 2000L) {
                            lastDropLog = wallNow
                            Log.i(TAG, "SHERPA_DROP reason=${decision.stats?.reason}")
                        }
                    }
                    VadGate.Action.IDLE -> {
                        preRoll.addLast(samples.copyOf())
                        if (preRoll.size > PRE_ROLL_FRAMES) preRoll.removeFirst()
                    }
                }
            }
        } finally {
            runCatching { audio.stop() }
            runCatching { ns?.release() }
            runCatching { aec?.release() }
            audio.release()
        }
    }

    private fun decodeLoop() {
        Log.i(TAG, "SHERPA_DECODE_WORKER_READY")
        try {
            while (true) {
                val job = queue.take() ?: break
                val session = job.session
                val partial = job.stats == null
                val deadline = job.endedAt + if (partial) PARTIAL_MAX_AGE_MS else FINAL_MAX_AGE_MS
                if (!current(session)) continue
                if (partial && (!session.allowPartial || session.previewSegment != job.segment)) continue
                val t0 = SystemClock.elapsedRealtime()
                if (t0 > deadline) {
                    if (!partial) Log.w(TAG, "SHERPA_STALE_FINAL_DROP stage=queue age_ms=${t0 - job.endedAt} seg=${job.segment}")
                    continue
                }
                try {
                    val rec = checkNotNull(recognizer)
                    val stream = rec.createStream()
                    val raw = try {
                        stream.acceptWaveform(job.pcm, 16000)
                        rec.decode(stream)
                        rec.getResult(stream).text.trim().lowercase()
                    } finally { stream.release() }
                    val doneAt = SystemClock.elapsedRealtime()
                    val decodeMs = doneAt - t0
                    if (!current(session)) continue
                    if (partial) {
                        Log.d(TAG, "SHERPA_PARTIAL decode_ms=$decodeMs queue_ms=${t0 - job.endedAt}")
                        if (decodeMs > PARTIAL_BUDGET_MS) {
                            session.allowPartial = false
                            Log.i(TAG, "SHERPA_PARTIAL_DISABLED decode_ms=$decodeMs")
                        } else if (session.previewSegment == job.segment && doneAt <= deadline && raw.isNotEmpty()) {
                            onPartial(session.token, raw, deadline)
                        }
                    } else if (doneAt > deadline) {
                        // V6.3 P1: discard late final without freezing/stopping capture or revoking voice auth.
                        Log.w(TAG, "SHERPA_STALE_FINAL_DROP stage=decode decode_ms=$decodeMs age_ms=${doneAt - job.endedAt} seg=${job.segment}")
                    } else {
                        val guarded = TranscriptGuard.apply(raw, job.stats)
                        Log.i(TAG, "SHERPA_FINAL text=$raw decode_ms=$decodeMs queue_ms=${t0 - job.endedAt} " +
                            "segment_ms=${job.stats!!.frames * FRAME_MS} voiced=${job.stats.voiced} peak=${job.stats.peak.toInt()} " +
                            "nf=${job.stats.nfOnset.toInt()} reason=${job.stats.reason} guarded=${guarded.note ?: "no"}")
                        guarded.text?.takeIf { it.isNotBlank() }?.let { onTranscript(session.token, it, deadline) }
                    }
                } catch (e: Exception) {
                    if (partial) session.allowPartial = false
                    Log.e(TAG, "SHERPA_DECODE_ERROR partial=$partial", e)
                }
            }
        } finally {
            recognizer?.release(); recognizer = null
        }
    }

    private fun rmsOf(buf: ByteArray, n: Int): Double {
        var sum = 0.0; var count = 0; var i = 0
        while (i + 1 < n) {
            val v = ((buf[i + 1].toInt() shl 8) or (buf[i].toInt() and 0xFF)).toShort().toDouble()
            sum += v * v; count++; i += 2
        }
        return if (count == 0) 0.0 else Math.sqrt(sum / count)
    }

    @Synchronized fun close() {
        if (closed) return
        closed = true
        stop()
        queue.close()
        executor.shutdown()
        decoder.shutdown()
    }

    private fun unpackModel(): String {
        val target = File(context.filesDir, "sherpa-vi-30m-v63")
        val files  = listOf("encoder.int8.onnx","decoder.onnx","joiner.int8.onnx","tokens.txt","bpe.model","bpe.vocab","hotwords.txt")
        if (target.isDirectory && files.all { File(target,it).run { isFile && length() > 0L } })
            return target.absolutePath
        target.deleteRecursively()
        val staging = File(context.filesDir, ".sherpa-vi-30m-v63.tmp")
        staging.deleteRecursively(); staging.mkdirs()
        for (name in files) context.assets.open("$MODEL_DIR/$name").use { inp ->
            FileOutputStream(File(staging, name)).use { out -> inp.copyTo(out) } }
        if (!staging.renameTo(target)) throw Exception("Cannot commit model")
        return target.absolutePath
    }

    /** Growable primitive PCM buffer (no boxing; the previous ArrayList<Float> allocated ~130k objects per 8 s utterance). */
    private class PcmBuf(initial: Int) {
        private var a = FloatArray(initial); var size = 0; private set
        fun clear() { size = 0 }
        fun add(f: FloatArray) { if (size + f.size > a.size) a = a.copyOf(maxOf(a.size * 2, size + f.size)); System.arraycopy(f, 0, a, size, f.size); size += f.size }
        fun dropTail(samples: Int) { size = maxOf(0, size - samples) }
        fun copy(): FloatArray = a.copyOf(size)
    }

    companion object {
        private const val TAG = "SMART_CAR_ASR"
        private const val FRAME_MS = 32L
        private const val FRAME_BYTES = 1024
        private const val PRE_ROLL_FRAMES = 8
        private const val PARTIAL_MIN_SAMPLES = 16000 * 6 / 10
        private const val PARTIAL_MAX_SAMPLES = 16000 * 8 / 10
        private const val PARTIAL_BUDGET_MS = 250L
        private const val PARTIAL_MAX_AGE_MS = 400L
        private const val FINAL_MAX_AGE_MS = 2500L
    }
}
