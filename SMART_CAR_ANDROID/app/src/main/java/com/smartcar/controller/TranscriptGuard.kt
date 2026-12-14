package com.smartcar.controller

import java.text.Normalizer

/** Reject ambiguous finals before the deployed Dashboard's substring-based Group A fallback.
 * Never rewrite words, infer a STOP, or split a segment into commands. The Dashboard still
 * owns parsing, authorization, operational limits, and all vehicle semantics.
 */
object TranscriptGuard {
    data class Result(val text: String?, val note: String? = null)

    private val marks = Regex("\\p{M}+")
    private val punctuation = Regex("[^a-z0-9]+")
    private val negation = Regex("\\b(dung co|cho dung|cho co|cho nen|khong|chang|chua|hong|khoi|muon|neu|hom qua|hom nay|ngay mai|luc nay|vua roi)\\b")
    private val numericZero = Regex("\\b(?:ve khong do|khong phay [a-z0-9]+)\\b")
    private val quotation = Regex("\\b(nghia la gi|tai sao|vi sao|la gi|noi rang|cau lenh|lam the nao)\\b")
    private val accentedNegationOrQuote = Regex("(?:^|\\s)(?:đừng|chớ|từ|chữ)(?=\\s|$)|(?:^|\\s)đã\\s+(?:chạy|tiến|lùi)(?=\\s|$)")
    private const val FWD = "(?:tien(?: len(?: nua)?| toi| them| ve phia truoc)?|(?:chay|di) (?:tien|len|toi|thang|(?:ve )?phia truoc|ve truoc))"
    private const val REV = "(?:lui(?: lai| xe(?: lai| ve sau)?| (?:ve )?(?:phia )?sau| xuong)?|(?:chay|di) (?:lui|(?:ve )?phia sau))"
    private const val RESUME = "(?:chay tiep|tiep tuc(?: chay| di chuyen)?|di tiep)"
    private const val STOP = "(?:dung(?: xe)? khan cap|dung(?: lai| xe| yen)?|dung han|ngung(?: chay)?|thoi(?: chay| dung(?: lai| yen)?)?|phanh|stop)"
    private const val AMOUNT = "(?:[0-9]+|khong|mot|hai|ba|bon|tu|nam|lam|sau|bay|tam|chin|muoi|chuc|tram|le|linh|phay|ruoi)"
    private const val NUM = "$AMOUNT(?: $AMOUNT){0,9}"
    private const val UNIT = "(?:met(?: tren (?:mot )?giay| giay| s)?|m(?: s)?|cm|centimet)"
    private const val SPEED = "(?:voi )?toc do $NUM(?: $UNIT)?"
    private const val DRIVE = "(?:$FWD|$REV|chay|di)(?: $NUM $UNIT)?(?: $SPEED)?"
    private const val STEER = "(?:(?:(?:danh|be) lai(?: (?:sang|qua))?|(?:re|queo|cua)(?: (?:sang|qua))?|sang|qua) (?:trai|phai)(?: $NUM do)?|thang lai|lai thang|tra lai(?: ve (?:tam|giua|thang))?|ve (?:tam|trung tam)|di thang)"
    private const val PREFIX = "(?:(?:lam on|vui long|hay|nho|xin|nao|roi|da|oi|a|uh|cho|xe|xe oi|ban|em|robot) )*"
    private const val SUFFIX = "(?: (?:di|nao|nhe|voi|giup (?:toi|minh)|a))*"
    private val exactProtected = Regex("^$PREFIX(?:$DRIVE|$DRIVE (?:va |roi )?$STEER|$STEER (?:va |roi )?$DRIVE|$RESUME|$STOP)$SUFFIX$")
    // These are the phrases that may execute from an otherwise unparseable string, or may
    // activate the Dashboard's unanchored combined move+steer path.
    private val protectedPhrase = Regex("\\b(?:$FWD|$REV|$RESUME|dung lai|dung xe|dung khan cap|dung yen)\\b")
    private val combinedDirection = Regex("\\b(?:tien|lui|chay toi|di toi)\\b")
    private val combinedSteering = Regex("\\b(?:re|queo|cua|sang|qua) (?:trai|phai)\\b")

    // Observed Sherpa Vietnamese variants in real hardware logs. Only normalize complete utterances;
    // negation and ambiguity checks still run on the normalized result.
    private val leadingReverseStutter = Regex("^lùi\\s+lùi(?=\\s+(?:lại|xe|với\\s+tốc\\s+độ|tốc\\s+độ|[0-9]|không|một|hai|ba)\\b|$)")
    private val decimalSpeed = Regex("^((?:đặt |(?:tiến(?: lên)?|lùi(?: lại)?|chạy(?: lùi| tới)?|đi(?: lùi| tới)?) (?:với )?)?tốc độ (?:không|một|hai|ba|[0-9]+)(?: (?:chấm|phẩy)(?: (?:không|một|hai|ba|bốn|tư|năm|lăm|sáu|bảy|tám|chín|mười|mươi|[0-9]+)){1,3})*) (?:(?:m|mét|mấy|máy) trên (?:giây|dây|giấy|mây)|mấy chị giày)$")
    private val steerToneFix = Regex("(^|\\s)(?:rẻ|dẽ)\\s+(trái|phải)(?=\\s|$)")
    private val singleSyllableMotion = setOf("di", "chay", "tien", "lui")

    fun apply(raw: String, stats: VadGate.Stats? = null): Result {
        var text = raw
        val nfc = Normalizer.normalize(raw.trim().lowercase(), Normalizer.Form.NFC).replace(Regex("\\s+"), " ")
        val destuttered = leadingReverseStutter.replace(nfc, "lùi")
        val steerFixed = steerToneFix.replace(destuttered) { "${it.groupValues[1]}rẽ ${it.groupValues[2]}" }
        val speedMatch = decimalSpeed.matchEntire(steerFixed)
        if (speedMatch != null) {
            text = speedMatch.groupValues[1]
                .replace(" không chấm ", " không phẩy ")
                .replace(" một chấm ", " một phẩy ")
                .replace(" hai chấm ", " hai phẩy ")
                .replace(" ba chấm ", " ba phẩy ") + " mét trên giây"
        } else if (steerFixed != nfc) {
            text = steerFixed
        }
        val guarded = guard(text, stats)
        return if (text != raw && guarded.text != null) {
            Result(guarded.text, if (speedMatch != null) "VELOCITY_SPOKEN_DECIMAL" else "ASR_NORMALIZED")
        } else {
            guarded
        }
    }

    private fun guard(raw: String, stats: VadGate.Stats?): Result {
        val folded = punctuation.replace(marks.replace(Normalizer.normalize(raw.lowercase(), Normalizer.Form.NFD), "")
            .replace('đ', 'd'), " ").trim()
        if (folded.isEmpty()) return Result(null, "EMPTY")
        val rawWords = Normalizer.normalize(raw.lowercase(), Normalizer.Form.NFC).replace(Regex("[^\\p{L}\\p{N}]+"), " ")
        if (accentedNegationOrQuote.containsMatchIn(rawWords) || raw.contains('?') || raw.contains('…') || raw.contains("..") ||
            negation.containsMatchIn(numericZero.replace(folded, " ")) || quotation.containsMatchIn(folded)) {
            return Result(null, "NEGATED_OR_UNCERTAIN")
        }
        // V6.3 P1: Acoustic speech-evidence gate for short single-syllable motion words ("đi", "chạy", "tiến", "lùi").
        // Prevents ambient noise blips during silence from triggering false motion while preserving genuine speech.
        if (stats != null && folded in singleSyllableMotion) {
            val minPeak = kotlin.math.max(stats.nfOnset * 3.5, 650.0)
            if (stats.voiced < 4 || stats.credible < 3 || stats.peak < minPeak) {
                return Result(null, "LOW_CONFIDENCE_SINGLE_WORD")
            }
        }
        if ((protectedPhrase.containsMatchIn(folded) ||
                combinedDirection.containsMatchIn(folded) && combinedSteering.containsMatchIn(folded)) &&
            !exactProtected.matches(folded)) return Result(null, "AMBIGUOUS_OR_INCOMPLETE")
        return Result(raw)
    }
}
