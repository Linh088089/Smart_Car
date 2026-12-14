package com.smartcar.controller

import android.content.Context
import android.media.AudioFormat
import android.media.AudioRecord
import android.media.MediaRecorder
import android.content.pm.PackageManager
import android.os.SystemClock
import android.util.Log
import android.content.res.AssetManager
import org.json.JSONObject
import org.json.JSONArray
import org.vosk.Model
import org.vosk.Recognizer
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicReference

/**
 * Offline recognizer boundary. This build deliberately reports unavailable
 * until a licensed Vietnamese on-device model is bundled and validated.
 * It never falls back to Android SpeechRecognizer or a network service.
 */
interface OfflineVoiceEngine {
    fun isReady(): Boolean
    fun start(sessionToken: String): Boolean
    fun stop()
    fun status(): String
}

class UnavailableOfflineVoiceEngine : OfflineVoiceEngine {
    override fun isReady() = false
    override fun start(sessionToken: String) = false
    override fun stop() = Unit
    override fun status() = "MODEL_NOT_BUNDLED"
}

class VoskOfflineVoiceEngine(
    private val context: Context,
    private val onTranscript: (String, String) -> Unit,
    private val onStatus: (String) -> Unit,
    /** Live partial text for display only (token, text). Never a command. */
    private val onPartial: (String, String) -> Unit = { _, _ -> }
) : OfflineVoiceEngine {
    private val grammarWords = listOf(
        "tiến", "tiến lên", "lùi", "lùi lại", "chạy", "đi", "rẽ", "quẹo", "trái", "phải",
        "thẳng lái", "tốc độ", "tăng tốc", "giảm tốc", "đặt tốc độ", "mặc định",
        "dừng", "dừng xe", "khẩn cấp", "trạng thái", "xe", "tốc độ hiện tại", "quãng đường", "đã đi",
        "tắt", "điều khiển", "giọng nói", "quay đầu", "độ", "mét", "m", "cm", "centimet", "m/s",
        "mét trên giây", "giây", "với", "chạy thẳng", "chạy lùi", "[unk]",
        "không", "một", "mốt", "hai", "ba", "bốn", "tư", "năm", "lăm", "sáu", "bảy", "tám", "chín",
        "mười", "mươi", "trăm", "lẻ", "linh", "phẩy", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9",
        // Minimal additions: natural command forms + negation/past/hypothetical words, which MUST be recognised so the
        // parser can reject them (a closed grammar would otherwise drop "đừng" and turn "đừng tiến lên" into "tiến lên").
        "lên", "lại", "tới", "cho", "hãy", "đừng", "chớ", "chẳng", "chưa", "muốn", "nếu", "hôm qua", "hôm nay", "ngày mai", "vừa rồi",
        // Group A (A01-A05): full phrases + their single words (all verified present in the model's symbol table).
        "dừng lại", "dừng khẩn cấp", "dừng xe khẩn cấp", "chạy tiếp", "tiếp tục chạy", "tiếp tục", "tiếp", "tục",
        "đứng lại", "thôi", "phanh", "lùi xe"
    )
    internal companion object {
        fun assetEntryIsDirectory(children: Array<String>?): Boolean = !children.isNullOrEmpty()
    }
    private val executor: ExecutorService = Executors.newSingleThreadExecutor()
    private class Capture(val token: String)
    private val capture = AtomicReference<Capture?>(null)
    /** While true (TTS speaking) captured audio is read and discarded: no recognition, no partial, no final. */
    @Volatile var muted: Boolean = false
    @Volatile private var model: Model? = null
    @Volatile private var statusValue = "LOADING"

    fun prepare() {
        executor.execute {
            try {
                Log.i("SMART_CAR_ASR", "MODEL_EXTRACT_START")
                val path = unpackModel()
                Log.i("SMART_CAR_ASR", "MODEL_EXTRACT_SUCCESS path=$path")
                Log.i("SMART_CAR_ASR", "MODEL_INIT_START")
                model = Model(path)
                statusValue = "READY"
                onStatus(statusValue)
                Log.i("SMART_CAR_ASR", "MODEL_READY path=$path")
            } catch (error: Exception) {
                statusValue = "MODEL_ERROR"
                onStatus(statusValue)
                Log.e("SMART_CAR_ASR", "MODEL_INIT_ERROR", error)
            }
        }
    }

    override fun isReady() = statusValue == "READY" && model != null
    override fun status() = statusValue

    @Synchronized
    override fun start(sessionToken: String): Boolean {
        if (executor.isShutdown) return false
        val activeModel = model ?: return false
        val session = Capture(sessionToken)
        // A new start always supersedes a stale capture (page reload, self-test): the old loop exits because its token no longer matches.
        val previous = capture.getAndSet(session)
        if (previous != null) Log.i("SMART_CAR_ASR", "ASR_SESSION_SUPERSEDED old=${previous.token.take(6)}")
        executor.execute {
            if (capture.get() !== session) return@execute
            var audio: AudioRecord? = null
            var recognizer: Recognizer? = null
            try {
                if (context.checkSelfPermission(android.Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) {
                    onStatus("MIC_PERMISSION_DENIED")
                    return@execute
                }
                val minBuffer = AudioRecord.getMinBufferSize(16000, AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT)
                audio = AudioRecord(MediaRecorder.AudioSource.MIC, 16000, AudioFormat.CHANNEL_IN_MONO,
                    AudioFormat.ENCODING_PCM_16BIT, maxOf(minBuffer * 4, 32000))
                val grammar = JSONArray(grammarWords).toString()
                Log.i("SMART_CAR_ASR", "ASR_GRAMMAR_INIT words=${grammarWords.size}")
                recognizer = try {
                    Recognizer(activeModel, 16000.0f, grammar).also {
                        it.setWords(true)
                        Log.i("SMART_CAR_ASR", "ASR_GRAMMAR_READY")
                    }
                } catch (error: Throwable) {
                    Log.e("SMART_CAR_ASR", "ASR_GRAMMAR_UNSUPPORTED", error)
                    onStatus("ASR_GRAMMAR_UNSUPPORTED")
                    return@execute
                }
                val buffer = ByteArray(2048)
                if (capture.get() !== session) return@execute
                var noiseFloor = 150.0
                var speechStartAt = 0L
                var lastVoiceAt = 0L
                var firstPartialLogged = false
                var lastPartial = ""
                var lastPartialPollAt = 0L
                audio.startRecording()
                Log.i("SMART_CAR_ASR", "ASR_AUDIO_START state=${audio.recordingState} rate=16000 buffer=${buffer.size}")
                while (capture.get() === session) {
                    val count = audio.read(buffer, 0, buffer.size)
                    if (capture.get() !== session) break
                    if (count < 0) {
                        Log.e("SMART_CAR_ASR", "ASR_AUDIO_ERROR read=$count")
                        onStatus("ASR_AUDIO_ERROR")
                        break
                    }
                    if (count <= 0) continue
                    if (muted) { speechStartAt = 0L; lastVoiceAt = 0L; firstPartialLogged = false; lastPartial = ""; continue }
                    val nowMs = SystemClock.elapsedRealtime()
                    val level = rmsOf(buffer, count)
                    if (level > maxOf(500.0, noiseFloor * 3.0)) {
                        if (speechStartAt == 0L) speechStartAt = nowMs
                        lastVoiceAt = nowMs
                    } else if (speechStartAt == 0L) {
                        noiseFloor += 0.05 * (level - noiseFloor)
                    }
                    if (recognizer.acceptWaveForm(buffer, count)) {
                        val json = recognizer.result
                        // Energy-based ESTIMATE of the physical end of speech (not a validated measurement).
                        Log.i("SMART_CAR_ASR", "ASR_LATENCY end_of_energy_to_final_ms=${if (lastVoiceAt > 0) nowMs - lastVoiceAt else -1} " +
                            "speech_start_to_final_ms=${if (speechStartAt > 0) nowMs - speechStartAt else -1} noise_floor=${noiseFloor.toInt()}")
                        emitFinalResult(json) { text ->
                            if (capture.get() === session) onTranscript(session.token, text)
                        }
                        speechStartAt = 0L; lastVoiceAt = 0L; firstPartialLogged = false; lastPartial = ""
                        if (capture.get() === session) onPartial(session.token, "")
                    } else if (nowMs - lastPartialPollAt >= 150L) {
                        lastPartialPollAt = nowMs
                        val partial = JSONObject(recognizer.partialResult).optString("partial", "").trim()
                        if (partial.isNotEmpty() && partial != lastPartial) {
                            lastPartial = partial
                            if (!firstPartialLogged) {
                                firstPartialLogged = true
                                Log.i("SMART_CAR_ASR", "ASR_FIRST_PARTIAL speech_start_to_partial_ms=${if (speechStartAt > 0) nowMs - speechStartAt else -1}")
                            }
                            if (capture.get() === session) onPartial(session.token, partial)
                        }
                    }
                }
            } catch (error: Exception) {
                onStatus("RECOGNITION_ERROR")
                Log.e("SMART_CAR_ASR", "ASR_AUDIO_ERROR", error)
            } finally {
                try { audio?.stop() } catch (_: Exception) { }
                audio?.release()
                recognizer?.close()
                capture.compareAndSet(session, null)
            }
        }
        return true
    }

    override fun stop() { capture.set(null) }

    /** Backgrounding the app stops capture; nothing resumes automatically. */
    fun setForeground(active: Boolean) { if (!active) stop() }

    private fun rmsOf(buffer: ByteArray, count: Int): Double {
        var sum = 0.0
        var n = 0
        var i = 0
        while (i + 1 < count) {
            val v = ((buffer[i + 1].toInt() shl 8) or (buffer[i].toInt() and 0xFF)).toShort().toInt()
            sum += v.toDouble() * v
            n += 1
            i += 2
        }
        return if (n == 0) 0.0 else Math.sqrt(sum / n)
    }

    fun isCurrentCapture(token: String): Boolean = capture.get()?.token == token

    /** Token of the live capture, or null. Used to resume the same session after TTS. */
    fun activeToken(): String? = capture.get()?.token

    private fun emitFinalResult(json: String, deliver: (String) -> Unit) {
        val result = JSONObject(json)
        val text = result.optString("text", "").trim()
        if (text.isEmpty()) return
        val words = result.optJSONArray("result")
        var confidence = 1.0
        if (words != null && words.length() > 0) {
            var total = 0.0
            for (index in 0 until words.length()) {
                val word = words.optJSONObject(index)
                if (word?.optString("word") == "[unk]") {
                    Log.i("SMART_CAR_ASR", "ASR_REJECTED reason=unknown text=$text")
                    return
                }
                total += word?.optDouble("conf", 0.0) ?: 0.0
            }
            confidence = total / words.length()
        }
        Log.i("SMART_CAR_ASR", "ASR_FINAL_RESULT text=$text")
        Log.i("SMART_CAR_ASR", "ASR_CONFIDENCE value=$confidence")
        if (confidence < 0.45) {
            Log.i("SMART_CAR_ASR", "ASR_REJECTED reason=low_confidence value=$confidence")
            return
        }
        deliver(text)
    }

    @Synchronized
    fun close() {
        if (executor.isShutdown) return
        stop()
        // Close the model after the capture worker releases its recognizer.
        executor.execute { model?.close(); model = null }
        executor.shutdown()
    }

    private fun unpackModel(): String {
        val target = File(context.filesDir, "vosk-model-small-vn-0.4")
        if (hasRequiredModelFiles(target)) return target.absolutePath

        // The previous implementation could create a directory at a file path
        // such as NOTICE.txt. Remove only this application-owned model tree.
        deleteOwnedTree(target)
        val staging = File(context.filesDir, ".vosk-model-small-vn-0.4.extracting")
        deleteOwnedTree(staging)
        copyAssetTree(context.assets, "model", staging)
        if (!hasRequiredModelFiles(staging)) {
            deleteOwnedTree(staging)
            throw IOException("Vosk model extraction is incomplete")
        }
        if (!staging.renameTo(target)) {
            deleteOwnedTree(staging)
            throw IOException("Cannot commit Vosk model extraction")
        }
        return target.absolutePath
    }

    private fun copyAssetTree(assets: AssetManager, assetPath: String, target: File) {
        val children = assets.list(assetPath) ?: emptyArray()
        if (assetEntryIsDirectory(children)) {
            if (target.exists() && !target.isDirectory) {
                if (!target.delete()) throw IOException("Cannot replace file with asset directory: $target")
            }
            if (!target.exists() && !target.mkdirs()) throw IOException("Cannot create asset directory: $target")
            children.forEach { child -> copyAssetTree(assets, "$assetPath/$child", File(target, child)) }
            return
        }

        // AssetManager reports an empty list for regular files. Opening the
        // path distinguishes a file from a directory with no children.
        if (target.exists() && target.isDirectory) {
            deleteOwnedTree(target)
        }
        target.parentFile?.let { parent ->
            if (!parent.exists() && !parent.mkdirs()) throw IOException("Cannot create asset parent: $parent")
        }
        assets.open(assetPath, AssetManager.ACCESS_STREAMING).use { input ->
            FileOutputStream(target, false).use { output -> input.copyTo(output) }
        }
    }

    private fun hasRequiredModelFiles(root: File): Boolean {
        val required = listOf("conf/model.conf", "am/final.mdl", "graph/HCLr.fst", "graph/Gr.fst")
        return root.isDirectory && required.all { File(root, it).isFile && File(root, it).length() > 0L }
    }

    private fun deleteOwnedTree(file: File) {
        if (!file.exists()) return
        if (file.isDirectory) file.listFiles()?.forEach { child -> deleteOwnedTree(child) }
        if (!file.delete()) throw IOException("Cannot remove Vosk extraction path: $file")
    }
}
