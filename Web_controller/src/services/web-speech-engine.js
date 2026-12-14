/**
 * Web Speech engine: continuous vi-VN recognition + Utterance Buffer / Endpoint Detection / Finalizer.
 * Pure adapter (no store, no vehicle access). Emits events through a callback.
 *
 * Evidence (Huawei AGS6-W09, Coc Coc 147.2.233, RAW run3): with interimResults=true that browser reports
 * EVERY result with isFinal=true; each onresult appends one new element holding a growing prefix of the
 * same utterance. So `isFinal` alone cannot be trusted as an utterance boundary.
 *
 * Strategy (capability-based, never User-Agent based):
 *  - If this session has ever delivered a genuine interim result (isFinal=false), the browser follows the
 *    spec: each isFinal=true result is committed once ("trusted" mode, per result index).
 *  - Otherwise ("progressive" mode) results only update a live candidate (display only). The candidate is
 *    committed exactly once, and only on reliable endpoint evidence: onspeechend (after a short grace for
 *    late results) or onend that follows an endpoint. onend/error/abort WITHOUT an endpoint discard the
 *    candidate (fail-safe: no command is produced from an unfinished utterance).
 * Interim/live transcripts are never commands; only `final` events (committed:true) may be parsed upstream.
 */

export const WEB_SPEECH_IMPLEMENTATION = 'utterance-finalizer-1';
export const WEB_SPEECH_LANG = 'vi-VN';
export const WEB_SPEECH_MAX_ALTERNATIVES = 3;
export const WEB_SPEECH_MAX_NETWORK_RETRIES = 3;
export const WEB_SPEECH_RESTART_DELAY_MS = 150;
export const WEB_SPEECH_ENDPOINT_GRACE_MS = 60;
export const WEB_SPEECH_MAX_RESTARTS = 1000;

export const RECOGNITION_STATES = Object.freeze({
  IDLE: 'IDLE', LISTENING: 'LISTENING', SPEAKING: 'SPEAKING', ENDPOINT_DETECTED: 'ENDPOINT_DETECTED',
  COMMITTING: 'COMMITTING', READY_FOR_NEXT_UTTERANCE: 'READY_FOR_NEXT_UTTERANCE',
  RESTARTING: 'RESTARTING', ERROR_RECOVERY: 'ERROR_RECOVERY'
});

export function normalizeTranscriptKey(text) {
  return String(text || '').normalize('NFC').toLocaleLowerCase('vi-VN').replace(/\s+/g, ' ').trim();
}

export function detectWebSpeechSupport(windowRef = globalThis.window) {
  if (!windowRef) return { available: false, code: 'NO_WINDOW', reason: 'Không có môi trường trình duyệt.' };
  if (windowRef.isSecureContext !== true) {
    return { available: false, code: 'INSECURE_CONTEXT',
      reason: 'Web Speech cần secure context (HTTPS hoặc localhost). http://192.168.4.1 không đủ điều kiện.' };
  }
  const Ctor = windowRef.SpeechRecognition || windowRef.webkitSpeechRecognition;
  if (!Ctor) return { available: false, code: 'UNSUPPORTED', reason: 'Trình duyệt không cung cấp SpeechRecognition.' };
  return { available: true, code: 'AVAILABLE', reason: 'Web Speech khả dụng (cần Internet).' };
}

function readResult(result) {
  if (!result || !result[0]) return null;
  const alternatives = [];
  const count = Math.min(result.length || 1, WEB_SPEECH_MAX_ALTERNATIVES);
  for (let a = 0; a < count; a += 1) {
    const alt = result[a];
    if (alt && typeof alt.transcript === 'string') {
      alternatives.push({ transcript: alt.transcript.trim(), confidence: Number.isFinite(alt.confidence) ? alt.confidence : null });
    }
  }
  return { text: alternatives[0]?.transcript || '', alternatives, isFinal: result.isFinal === true, isInterim: result.isFinal === false };
}

export class WebSpeechEngine {
  /** @param {{windowRef?:object,onEvent?:(e:object)=>void,now?:()=>number,endpointGraceMs?:number}} opts */
  constructor({ windowRef = globalThis.window, onEvent = () => {}, now, endpointGraceMs = WEB_SPEECH_ENDPOINT_GRACE_MS } = {}) {
    this.window = windowRef;
    this.onEvent = onEvent;
    this.now = now || (() => (windowRef?.performance?.now?.() ?? Date.now()));
    this.endpointGraceMs = endpointGraceMs;
    this.recognition = null;
    this.enabled = false;
    this.active = false;
    this.startPending = false;
    this.restartTimer = null;
    this.networkFailures = 0;
    this.sessionId = 0;
    this.utteranceId = 0;
    this.restartCount = 0;
    this.lastInterimKey = '';
    this.generation = 0;
    this.interimSeen = false; // session evidence: browser delivers genuine isFinal=false results
    this.utt = null;          // current utterance buffer
    this.inst = null;         // per recognition-instance result bookkeeping
    this.state = RECOGNITION_STATES.IDLE;
    this.support = detectWebSpeechSupport(windowRef);
  }

  isSupported() { return this.support.available === true; }
  isEnabled() { return this.enabled; }
  getState() { return this.state; }
  /** 'trusted' = isFinal is meaningful; 'progressive' = isFinal untrusted, endpoint required. */
  getResultMode() { return this.interimSeen ? 'trusted' : 'progressive'; }

  emit(type, extra = {}) {
    try {
      this.onEvent({ type, t: this.now(), sessionId: this.sessionId, utteranceId: this.utteranceId, ...extra });
    } catch (error) { /* listener failure must not break recognition */ }
  }

  _setState(next) {
    if (this.state === next) return;
    const from = this.state;
    this.state = next;
    this.emit('state', { state: next, from });
  }

  start() {
    if (!this.isSupported()) {
      this.emit('unsupported', { code: this.support.code, reason: this.support.reason });
      return false;
    }
    if (this.enabled) return true;
    this.enabled = true;
    this.sessionId += 1;
    this.utteranceId = 0;
    this.restartCount = 0;
    this.networkFailures = 0;
    this.interimSeen = false;
    this.utt = null;
    this.lastInterimKey = '';
    this.emit('session-start', { provider: 'chrome-web-speech', implementation: WEB_SPEECH_IMPLEMENTATION });
    return this._startRecognition();
  }

  stop(reason = 'user') {
    const was = this.enabled;
    this.enabled = false;
    this.generation += 1; // invalidates every pending callback
    this._clearRestart();
    this._discardUtterance(`STOP:${reason}`);
    if (this.recognition && (this.active || this.startPending)) {
      try { if (this.recognition.abort) this.recognition.abort(); else this.recognition.stop(); } catch (error) { /* ended */ }
    }
    this.startPending = false;
    this.active = false;
    this._setState(RECOGNITION_STATES.IDLE);
    if (was) this.emit('session-stop', { reason });
  }

  _createRecognition() {
    const Ctor = this.window.SpeechRecognition || this.window.webkitSpeechRecognition;
    const r = new Ctor();
    r.lang = WEB_SPEECH_LANG;
    r.continuous = true;
    r.interimResults = true;
    r.maxAlternatives = WEB_SPEECH_MAX_ALTERNATIVES;
    if ('processLocally' in r) r.processLocally = false;
    const gen = this.generation;
    const inst = { startIndex: 0, lastLen: 0, awaitingSpeechStart: false, committedKeys: new Map() };
    this.inst = inst;
    const live = () => this.enabled && gen === this.generation && r === this.recognition;
    r.onstart = () => {
      this.startPending = false;
      this.active = true;
      if (!live()) { try { r.abort(); } catch (e) { /* noop */ } return; }
      this._setState(RECOGNITION_STATES.LISTENING);
      this.emit('start');
    };
    r.onaudiostart = () => { if (live()) this.emit('audio-start'); };
    r.onspeechstart = () => { if (live()) this._onSpeechStart(inst); };
    r.onspeechend = () => { if (live()) { this.emit('speech-end'); this._onEndpoint(); } };
    r.onresult = event => { if (live()) this._handleResult(event, inst); };
    r.onerror = event => { if (gen === this.generation) this._handleError(event?.error || 'unknown'); };
    r.onend = () => {
      this.active = false;
      this.startPending = false;
      if (gen !== this.generation) return;
      this._onRecognitionEnd();
      this.emit('end');
      if (this.enabled) { this._setState(RECOGNITION_STATES.RESTARTING); this._scheduleRestart(WEB_SPEECH_RESTART_DELAY_MS); }
    };
    return r;
  }

  // ---- Utterance buffer -------------------------------------------------------------------------------
  _beginUtterance() {
    this.utteranceId += 1;
    this.lastInterimKey = '';
    this.utt = { id: this.utteranceId, text: '', alternatives: [], ended: false, committed: false, timer: null,
      speechStartAt: null, endpointAt: null, resultCount: 0 };
    return this.utt;
  }

  _onSpeechStart(inst) {
    if (this.utt && this.utt.ended) this._commitUtterance('superseded-after-endpoint');
    if (!this.utt) {
      this._beginUtterance();
      inst.startIndex = inst.lastLen; // results seen so far belong to earlier utterances
      inst.awaitingSpeechStart = false;
    } // else: speech resumed before an endpoint was confirmed -> continuation of the same utterance
    this.utt.speechStartAt = this.now();
    this._setState(RECOGNITION_STATES.SPEAKING);
    this.emit('speech-start', { utteranceId: this.utt.id });
  }

  _onEndpoint() {
    const utt = this.utt;
    if (!utt || utt.committed || utt.ended) return;
    utt.ended = true;
    utt.endpointAt = this.now();
    this._setState(RECOGNITION_STATES.ENDPOINT_DETECTED);
    this.emit('endpoint', { utteranceId: utt.id });
    const gen = this.generation;
    // Grace only for results that race the endpoint; the endpoint (onspeechend) itself is the evidence.
    utt.timer = setTimeout(() => {
      utt.timer = null;
      if (gen === this.generation && this.utt === utt) this._commitUtterance('speechend');
    }, this.endpointGraceMs);
  }

  _onRecognitionEnd() {
    const utt = this.utt;
    if (!utt) return;
    if (utt.ended) this._commitUtterance('end-after-endpoint');
    else this._discardUtterance('END_WITHOUT_ENDPOINT');
  }

  _commitUtterance(reason) {
    const utt = this.utt;
    if (!utt || utt.committed) return; // commit-once per utterance
    if (utt.timer) { clearTimeout(utt.timer); utt.timer = null; }
    const text = utt.text;
    this.utt = null;
    utt.committed = true;
    if (!text) { this.emit('utterance-discarded', { utteranceId: utt.id, reason: 'EMPTY' }); this._backToListening(); return; }
    if (this.inst) this.inst.awaitingSpeechStart = true; // later results without a new speechstart are not a new utterance
    this._setState(RECOGNITION_STATES.COMMITTING);
    this.networkFailures = 0;
    this.lastInterimKey = '';
    this.emit('final', { transcript: text, alternatives: utt.alternatives, utteranceId: utt.id, committed: true,
      commitReason: reason, endpointAt: utt.endpointAt, speechStartAt: utt.speechStartAt, resultCount: utt.resultCount,
      resultMode: 'progressive' });
    this._setState(RECOGNITION_STATES.READY_FOR_NEXT_UTTERANCE);
    this._backToListening();
  }

  _discardUtterance(reason) {
    const utt = this.utt;
    if (!utt) return;
    if (utt.timer) { clearTimeout(utt.timer); utt.timer = null; }
    this.utt = null;
    this.lastInterimKey = '';
    if (utt.text) this.emit('utterance-discarded', { utteranceId: utt.id, reason, transcript: utt.text });
    this._backToListening();
  }

  _backToListening() {
    if (this.enabled && this.active) this._setState(RECOGNITION_STATES.LISTENING);
  }

  // ---- Result handling --------------------------------------------------------------------------------
  _handleResult(event, inst) {
    const results = event.results;
    if (!results) return;
    const len = results.length;
    const first = Number.isInteger(event.resultIndex) ? event.resultIndex : 0;
    inst.lastLen = Math.max(inst.lastLen, len);
    if (!this.interimSeen) {
      for (let i = first; i < len; i += 1) {
        if (results[i] && results[i].isFinal === false) { this.interimSeen = true; this.emit('capability', { genuineInterim: true }); break; }
      }
    }
    if (this.interimSeen) this._handleTrusted(results, first, len, inst);
    else this._handleProgressive(results, len, inst);
  }

  /** Spec-compliant browser: each isFinal=true result is one committed segment, handled once per index. */
  _handleTrusted(results, first, len, inst) {
    let interim = '';
    for (let i = first; i < len; i += 1) {
      const r = readResult(results[i]);
      if (!r) continue;
      if (r.isFinal) {
        // Spec: a delivered final is immutable. Same index + same text = re-delivery (duplicate); same index with
        // different text means the results list was reset by the browser, so it is a new segment.
        const key = normalizeTranscriptKey(r.text);
        if (i < inst.startIndex && inst.committedKeys.get(i) === key) { if (r.text) this.emit('final-duplicate', { transcript: r.text }); continue; }
        inst.startIndex = Math.max(inst.startIndex, i + 1);
        if (!r.text) continue;
        inst.committedKeys.set(i, key);
        const id = this.utt?.id ?? ++this.utteranceId;
        if (this.utt) { if (this.utt.timer) clearTimeout(this.utt.timer); this.utt = null; }
        this.networkFailures = 0;
        this.lastInterimKey = '';
        this._setState(RECOGNITION_STATES.COMMITTING);
        this.emit('final', { transcript: r.text, alternatives: r.alternatives, utteranceId: id, committed: true,
          commitReason: 'trusted-final', resultIndex: i, resultMode: 'trusted' });
        this._setState(RECOGNITION_STATES.READY_FOR_NEXT_UTTERANCE);
        this._backToListening();
      } else if (r.text) {
        interim += (interim ? ' ' : '') + r.text;
      }
    }
    if (interim) this._emitLive(interim);
  }

  /** isFinal untrusted: the LATEST non-empty result is the whole-utterance candidate (replace, never append). */
  _handleProgressive(results, len, inst) {
    if (inst.awaitingSpeechStart) {
      const late = this._latestText(results, inst.startIndex, len);
      if (late.text) this.emit('late-result', { transcript: late.text });
      return;
    }
    const latest = this._latestText(results, inst.startIndex, len);
    if (!latest.text) return;
    const utt = this.utt || this._beginUtterance();
    const prevKey = normalizeTranscriptKey(utt.text);
    const key = normalizeTranscriptKey(latest.text);
    if (prevKey && key !== prevKey && !key.startsWith(prevKey) && !prevKey.startsWith(key)) {
      this.emit('revision', { from: utt.text, to: latest.text }); // service rewrote earlier words: replaced
    }
    utt.text = latest.text;
    utt.alternatives = latest.alternatives;
    utt.resultCount += 1;
    if (!utt.ended) this._setState(RECOGNITION_STATES.SPEAKING);
    this._emitLive(latest.text);
  }

  _latestText(results, from, len) {
    for (let i = len - 1; i >= Math.max(0, from); i -= 1) {
      const r = readResult(results[i]);
      if (r && r.text) return r;
    }
    return { text: '', alternatives: [] };
  }

  _emitLive(text) {
    const key = normalizeTranscriptKey(text);
    if (key === this.lastInterimKey) return;
    this.lastInterimKey = key;
    this.emit('interim', { transcript: text });
  }

  _handleError(error) {
    if (error === 'aborted' && !this.enabled) return;
    if (error === 'no-speech') { this.emit('error', { error, fatal: false }); return; }
    this._discardUtterance(`ERROR:${error}`); // an unfinished utterance is never turned into a command
    if (error === 'network') {
      this.networkFailures += 1;
      const exhausted = this.networkFailures > WEB_SPEECH_MAX_NETWORK_RETRIES;
      this.emit('error', { error, fatal: exhausted, retry: this.networkFailures });
      if (exhausted) this.stop('network-exhausted');
      return;
    }
    // Every other error (not-allowed, service-not-allowed, audio-capture, aborted, unknown...) is fatal.
    this._setState(RECOGNITION_STATES.ERROR_RECOVERY);
    this.emit('error', { error, fatal: true });
    this.stop(`error:${error}`);
  }

  _startRecognition() {
    if (!this.enabled || this.active || this.startPending) return false;
    this._clearRestart();
    try {
      this.recognition = this._createRecognition();
      this.startPending = true;
      this.recognition.start();
      return true;
    } catch (error) {
      this.startPending = false;
      this._handleError('start-failed');
      return false;
    }
  }

  _scheduleRestart(delayMs) {
    if (!this.enabled || this.restartTimer !== null) return;
    this.restartCount += 1;
    if (this.restartCount > WEB_SPEECH_MAX_RESTARTS) { this.stop('restart-limit'); return; }
    const gen = this.generation;
    this.restartTimer = setTimeout(() => {
      this.restartTimer = null;
      if (gen !== this.generation) return;
      this.emit('restart', { count: this.restartCount });
      this._startRecognition();
    }, delayMs);
  }

  _clearRestart() {
    if (this.restartTimer !== null) clearTimeout(this.restartTimer);
    this.restartTimer = null;
  }
}
