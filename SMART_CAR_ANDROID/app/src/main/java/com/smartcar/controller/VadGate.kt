package com.smartcar.controller

import kotlin.math.max
import kotlin.math.min

/** Energy endpointing on PCM sample time. Recovery only learns from weak/stationary
 * background; a credible peak is not classified as noise simply because the tail is steady.
 * The soft limit is not an executable endpoint. A hard-limited segment is discarded, and
 * capture must observe a new quiet endpoint before it can start another segment.
 */
class VadGate(private val cfg: Config = Config()) {

    data class Config(
        val minGateRms: Double = 400.0,
        val gateFactor: Double = 2.5,
        val closeRatio: Double = 0.85,
        val endSilenceMs: Long = 250L,
        val softCapMs: Long = 4000L,               // suppress optional preview beyond this point; never emit a prefix
        val maxUtteranceMs: Long = 8000L,
        val steadyWindowFrames: Int = 25,          // ~800 ms at 32 ms frames
        val longWindowFrames: Int = 62,            // ~2 s
        val steadyRatio: Double = 1.8,
        val minVoicedFrames: Int = 2,
        val minPeakOverNoise: Double = 2.5,
        val hangoverFrames: Int = 8,               // 256 ms kept after the last credible frame when trimming noise
        val nfMax: Double = 2000.0,
        val idleFloorMax: Double = 700.0,          // idle EMA never lifts the floor above this: speech-like energy must not deafen the gate
        val capFloorMax: Double = 700.0,           // a CAP may raise the floor at most to this level (never deafen the gate to loud real speech)
        val initialNoiseFloor: Double = 150.0,
        val idleAlpha: Double = 0.05
    )

    enum class Action { IDLE, OPEN, CONTINUE, EMIT, DISCARD }

    data class Stats(
        val reason: String, val frames: Int, val voiced: Int, val credible: Int, val peak: Double,
        val rmsMean: Double, val rmsP50: Double, val rmsMax: Double,
        val nfOnset: Double, val nfEnd: Double, val openGate: Double, val trimFrames: Int
    )

    data class Decision(val action: Action, val stats: Stats? = null)

    var noiseFloor: Double = cfg.initialNoiseFloor
        private set
    val inUtterance: Boolean get() = open
    var capCount = 0; private set
    var discardCount = 0; private set
    var recoveryCount = 0; private set
    var softCapCount = 0; private set

    val previewAllowed: Boolean get() = open && !pastSoftLimit
    private var pastSoftLimit = false
    private var quarantine = false
    private var quarantineSince = -1L
    private var quietSince = -1L
    private var open = false
    private var nfOnset = 0.0
    private var voiced = 0
    private var peak = 0.0
    private var lastVoiceAtMs = 0L
    private var startMs = 0L
    private val seg = ArrayList<Double>(300)       // per-frame rms of the open utterance (bounded by the cap)
    private val ring = ArrayDeque<Double>()          // last longWindowFrames rms values (idle and in-utterance)

    /** Frames of the open utterance that are above the open gate (cheap, for the live-partial trigger). */
    fun liveCredibleFrames(): Int { val gt = openGate(); var c = 0; for (v in seg) if (v > gt) c++; return c }

    fun openGate(): Double = max(cfg.minGateRms, noiseFloor * cfg.gateFactor)
    private fun closeGate(): Double = openGate() * cfg.closeRatio

    /** Drop utterance state (TTS mute, mic restart). The learned noise floor is kept; the rms history is flushed. */
    fun reset() {
        open = false; pastSoftLimit = false; quarantine = false; quarantineSince = -1L; quietSince = -1L; voiced = 0; peak = 0.0; seg.clear(); ring.clear(); lastVoiceAtMs = 0L
    }

    fun onFrame(nowMs: Long, rms: Double): Decision {
        pushRing(rms)
        if (quarantine) {
            if (quarantineSince < 0) quarantineSince = nowMs
            if (rms <= closeGate()) {
                if (rms < noiseFloor) noiseFloor += cfg.idleAlpha * (rms - noiseFloor)
                if (quietSince < 0) quietSince = nowMs
                if (nowMs - quietSince >= cfg.endSilenceMs) {
                    quarantine = false; quarantineSince = -1L; quietSince = -1L; ring.clear()
                }
            } else {
                quietSince = -1L
                // V6.3 P1: bounded quarantine — if steady motor/ambient noise stays above closeGate()
                // for >1500 ms after a hard cap, adapt noiseFloor up (capped at capFloorMax) and exit
                // quarantine so ASR never freezes while the motor is running.
                if (nowMs - quarantineSince >= MAX_QUARANTINE_MS) {
                    noiseFloor = min(cfg.capFloorMax, max(noiseFloor, rms * 0.75))
                    quarantine = false; quarantineSince = -1L; quietSince = -1L; ring.clear()
                }
            }
            return Decision(Action.DISCARD)
        }
        if (!open) {
            if (rms > openGate()) {
                open = true; pastSoftLimit = false; startMs = nowMs; lastVoiceAtMs = nowMs; nfOnset = noiseFloor
                voiced = 1; peak = rms; seg.clear(); seg.add(rms)
                return Decision(Action.OPEN)
            }
            noiseFloor = if (rms >= noiseFloor) min(max(noiseFloor, cfg.idleFloorMax.coerceAtMost(cfg.nfMax)), noiseFloor + cfg.idleAlpha * (rms - noiseFloor))
                         else noiseFloor + cfg.idleAlpha * (rms - noiseFloor)
            return Decision(Action.IDLE)
        }
        seg.add(rms)
        if (rms > closeGate()) { voiced++; lastVoiceAtMs = nowMs; if (rms > peak) peak = rms }

        // Noise recovery: the background has not let go of the gate.
        val age = nowMs - startMs
        if (seg.size >= cfg.steadyWindowFrames && ring.size >= cfg.steadyWindowFrames) {
            val tail = ring.toList().takeLast(cfg.steadyWindowFrames)
            val tMin = tail.min(); val tMax = tail.max()
            val steady = tMin > closeGate() && tMax <= cfg.steadyRatio * tMin
            val longTroughs = ring.size >= cfg.longWindowFrames && seg.size >= cfg.longWindowFrames &&
                ring.toList().takeLast(cfg.longWindowFrames).min() > closeGate()
            val onsetGate = max(cfg.minGateRms, nfOnset * cfg.gateFactor)
            if (steady || longTroughs) {
                val level = if (steady) tMin else ring.toList().takeLast(cfg.longWindowFrames).min()
                // Preserve loud sustained segments. Recover a speech + elevated-noise tail only
                // when the preceding peak clearly dominates that tail and 250 ms has passed.
                val oldPeak = peak < onsetGate * 2 || (peak > level * 3 &&
                    tail.all { it <= level * cfg.steadyRatio } &&
                    (seg.size - 1 - seg.indexOfLast { it > level * cfg.gateFactor }) * FRAME_MS >= cfg.endSilenceMs)
                if (oldPeak) {
                    noiseFloor = min(cfg.nfMax, max(noiseFloor, level))
                    recoveryCount++
                    return finish("NOISE_RECOVERY", trimNoise = true)
                }
            }
            // A fresh session has no learned floor. An elevated background with occasional
            // louder frames can defeat both the old global-peak check and the legacy silence
            // gate. Re-evaluate only a sustained tail; never end solely because time elapsed.
            val ordered = tail.sorted()
            val level = ordered[ordered.size / 5]
            val upper = ordered[ordered.size * 4 / 5]
            if (level > noiseFloor && level <= cfg.capFloorMax && upper <= cfg.steadyRatio * level) {
                val recoveredGate = max(cfg.minGateRms, level * cfg.gateFactor)
                val recoveredClose = recoveredGate * cfg.closeRatio
                if (recoveredClose > closeGate()) {
                    val quietFrames = (cfg.endSilenceMs / FRAME_MS + 1).toInt()
                    if (tail.size >= quietFrames && tail.takeLast(quietFrames).all { it <= recoveredClose }) {
                        noiseFloor = level
                        recoveryCount++
                        // Only a contrast-qualified speech burst earlier in this segment may be
                        // emitted. A transient that fooled the cold-start gate is not a command.
                        return finish("ADAPTIVE_TAIL", trimNoise = true, minCredible = max(4, cfg.minVoicedFrames))
                    }
                }
            }
        }
        if (rms <= closeGate() && nowMs - lastVoiceAtMs >= cfg.endSilenceMs) return finish("END", trimNoise = false)
        if (!pastSoftLimit && age >= cfg.softCapMs) {
            pastSoftLimit = true
            softCapCount++
        }
        if (age >= cfg.maxUtteranceMs) {
            val sorted = seg.sorted()
            noiseFloor = max(noiseFloor, min(cfg.capFloorMax, sorted[(sorted.size * 0.2).toInt()]))
            capCount++
            quarantine = true
            quarantineSince = nowMs
            quietSince = -1L
            return finish("HARD_CAP_DISCARD", trimNoise = false)
        }
        return Decision(Action.CONTINUE)
    }

    private fun finish(reason: String, trimNoise: Boolean, minCredible: Int = cfg.minVoicedFrames): Decision {
        val gate = openGate()
        val credible = seg.count { it > gate }
        var trim = 0
        var action = Action.EMIT
        var rsn = reason
        if (reason == "HARD_CAP_DISCARD") {
            action = Action.DISCARD; discardCount++
        } else if (trimNoise) {
            // Keep only up to the last frame that is clearly above the recovered floor (+ natural hangover).
            val lastCred = seg.indexOfLast { it > gate }
            if (credible >= minCredible && peak >= noiseFloor * cfg.minPeakOverNoise && lastCred >= 0) {
                trim = max(0, seg.size - 1 - (lastCred + cfg.hangoverFrames))
            } else { action = Action.DISCARD; rsn = if (reason == "ADAPTIVE_TAIL") "$reason/too_weak" else "NOISE_DISCARD"; discardCount++ }
        } else if (voiced < cfg.minVoicedFrames || peak < nfOnset * cfg.minPeakOverNoise) {
            // Ordinary END/CAP with no credible speech: not decoded (matches the previous too_weak rule).
            action = Action.DISCARD; rsn = "$reason/too_weak"; discardCount++
        }
        val sorted = seg.sorted()
        val stats = Stats(
            reason = rsn, frames = seg.size, voiced = voiced, credible = credible, peak = peak,
            rmsMean = if (seg.isEmpty()) 0.0 else seg.sum() / seg.size,
            rmsP50 = if (sorted.isEmpty()) 0.0 else sorted[sorted.size / 2],
            rmsMax = sorted.lastOrNull() ?: 0.0,
            nfOnset = nfOnset, nfEnd = noiseFloor, openGate = gate, trimFrames = trim
        )
        open = false; voiced = 0; peak = 0.0; seg.clear(); lastVoiceAtMs = 0L
        return Decision(action, stats)
    }

    private companion object {
        const val FRAME_MS = 32L
        const val MAX_QUARANTINE_MS = 3000L
    }

    private fun pushRing(rms: Double) {
        ring.addLast(rms)
        while (ring.size > cfg.longWindowFrames) ring.removeFirst()
    }
}
