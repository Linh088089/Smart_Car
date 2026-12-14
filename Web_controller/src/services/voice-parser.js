/** Browser speech-to-text adapter and preview-only command handling. */

import { store } from '../state/store.js';
import { parseVietnameseCommand, parseVietnameseControlCommand } from './voice-command-parser.js';
import { voiceCommandController } from './voice-command-controller.js';
import { WebSpeechEngine } from './web-speech-engine.js';

const MAX_NETWORK_RETRIES = 3;

export class VoiceParserService {
  constructor({ windowRef = globalThis.window, documentRef = globalThis.document,
    commandController = voiceCommandController } = {}) {
    this.window = windowRef;
    this.document = documentRef;
    this.commandController = commandController;
    this.isSupported = false;
    this.listeningRequested = false;
    this.networkFailures = 0;
    this.sessionId = 0;
    this.lastFinalKey = '';
    this.lastFinalAt = 0;
    this.engine = null;
    this.lastSpeechEndAt = null;
    this.nativeBridge = this.window?.SmartCarNativeVoice || null;
    this.nativeListening = false;
    this.nativeSessionToken = null;
    this.initSpeechAPI();
  }

  getSpeechAvailability() {
    if (this.nativeBridge) {
      let ready = false;
      let status = 'UNKNOWN';
      try { ready = this.nativeBridge.isReady?.() === true; status = String(this.nativeBridge.modelStatus?.() || 'UNKNOWN'); } catch (error) { }
      const online = this.nativeBridge.backend?.() === 'ANDROID_ONLINE';
      const reason = ready
        ? online ? 'Android SpeechRecognizer · Tiếng Việt · Wi-Fi có Internet.' : 'Nhận dạng tiếng Việt offline từ Android app.'
        : ({ NO_PROVIDER: 'Android chưa có dịch vụ nhận dạng giọng nói.', NETWORK_UNAVAILABLE: 'Wi-Fi chưa có Internet. Điều khiển tay vẫn khả dụng.',
          MODEL_ERROR: 'Android offline speech model gặp lỗi khởi tạo. Xem Logcat để biết chi tiết.' })[status]
          || 'Android đang khởi tạo dịch vụ nhận dạng hoặc model chưa sẵn sàng.';
      return { available: ready, offline: !online, native: true, reason };
    }
    if (!this.window || !this.window.isSecureContext) {
      return { available: false, reason: 'Micro cần HTTPS đáng tin cậy. HTTP 192.168.4.1 không đủ điều kiện; vẫn có thể gõ lệnh để xem preview.' };
    }
    if (!this.isSupported) {
      return { available: false, offline: false, reason: 'Trình duyệt không cung cấp SpeechRecognition. Hãy dùng engine offline trong Android WebView hoặc gõ lệnh để thử parser.' };
    }
    return { available: true, offline: false, reason: 'Web Speech · Tiếng Việt · cần Internet. Âm thanh có thể được xử lý bởi dịch vụ của trình duyệt.' };
  }

  isListeningEnabled() {
    return this.listeningRequested;
  }

  recordDiagnostic(code, details = {}) {
    const adapter = this.commandController?.adapter;
    if (typeof adapter?.recordControlDiagnostic === 'function') {
      adapter.recordControlDiagnostic(code, { voice_session_id: this.sessionId,
        voice_event_sequence: store.getState().voice.eventSequence, ...details });
    }
  }

  initSpeechAPI() {
    if (!this.window) return;
    this.window.__smartCarNativeVoiceResult = payload => this.handleNativeResult(payload);
    // Live partial from the native recognizer: display only, never reaches the command controller.
    this.window.__smartCarNativeVoicePartial = payload => {
      if (!this.listeningRequested || !this.nativeListening || !this.nativeSessionToken || payload?.sessionToken !== this.nativeSessionToken) return;
      const text = typeof payload.partial === 'string' ? payload.partial.trim().slice(0, 200) : '';
      if (!text) return;
      store.update('voice', { transcript: text, status: 'LISTENING', interim: true, parsedCommand: null, errorMessage: '' });
    };
    this.window.__smartCarNativeVoiceError = error => {
      const value = String(error || 'native-error');
      if (this.nativeListening) this.stopListening();
      if (value === 'app-backgrounded') return;
      if (value === 'microphone-permission-required') {
        this.listeningRequested = false;
        store.update('voice', { status: 'ERROR', errorMessage: 'Cho phép microphone rồi nhấn lại nút microphone.' });
        return;
      }
      this.handleRecognitionError(value);
    };
    this.window.__smartCarNativeVoiceStatus = status => {
      const value = String(status || 'UNKNOWN');
      if (value !== 'READY' && this.nativeListening) this.stopListening();
      const failed = value.startsWith('ANDROID_ASR_');
      store.update('voice', { nativeModelStatus: value, ...(failed ? { status: 'ERROR' } : {}),
        errorMessage: failed ? `Nhận dạng online đã dừng (${value}). Bật lại mic để thử.`
          : value === 'READY' ? '' : store.getState().voice.errorMessage });
      this.recordDiagnostic('VOICE_STATUS_SYNC', { native_model_status: value });
    };
    this.window.__smartCarNativeVoicePermission = granted => {
      store.update('voice', { nativePermission: granted ? 'GRANTED' : 'DENIED', errorMessage: granted ? '' : 'Microphone permission bị từ chối.' });
      this.recordDiagnostic(granted ? 'MIC_PERMISSION_GRANTED' : 'MIC_PERMISSION_DENIED');
    };
    this.window.__smartCarNativeVoiceAppPaused = () => {
      this.stopListening();
      store.update('voice', { status: 'IDLE', errorMessage: '' });
      this.recordDiagnostic('VOICE_APP_PAUSE');
    };
    try {
      if (this.nativeBridge?.syncStatus) this.nativeBridge.syncStatus();
      this.recordDiagnostic('VOICE_BRIDGE_READY_QUERY');
    } catch (error) { /* bridge may not be ready during page bootstrap */ }
    if (this.nativeBridge) {
      const stopNative = () => { if (this.nativeListening) this.stopListening(); };
      this.document?.addEventListener?.('visibilitychange', () => {
        if (this.isDocumentHidden()) stopNative();
      });
      this.window.addEventListener?.('pagehide', stopNative);
      return;
    }
    this.engine = new WebSpeechEngine({ windowRef: this.window, onEvent: event => this.handleEngineEvent(event) });
    this.isSupported = this.engine.isSupported();
    if (this.document?.addEventListener) {
      this.visibilityHandler = () => {
        // Hidden page / screen lock: cancel motion and stop the microphone. No automatic resume.
        if (this.isDocumentHidden() && this.listeningRequested) {
          this.commandController.cancelMotion?.('VOICE_PAGE_HIDDEN');
          this.stopListening();
        }
      };
      this.document.addEventListener('visibilitychange', this.visibilityHandler);
    }
    if (this.window?.addEventListener) {
      this.window.addEventListener('blur', () => this.stopListening());
    }
  }

  isDocumentHidden() {
    return this.document?.visibilityState === 'hidden';
  }

  /** Native (Android) error path: every native error is fatal and stops listening. */
  handleRecognitionError(error) {
    if (error === 'aborted' && (!this.listeningRequested || this.isDocumentHidden())) return;
    this.handleEngineError({ error, fatal: true });
  }

  /** Explicit Dashboard button action; never called by reconnect or readiness callbacks. */
  requestVoiceDrivingAuthorization() {
    const c = this.commandController;
    if (!c.adapter?.canEnableVoiceDrive?.() || this.isDocumentHidden() || !this.getSpeechAvailability().available)
      return false;
    if (store.getState().commandMode !== 'VOICE' && !c.adapter.setCommandMode('VOICE')) return false;
    if (!this.isListeningEnabled() && !this.startListening()) return false;
    return c.enableSupervisedLive(true);
  }

  startListening() {
    const availability = this.getSpeechAvailability();
    if (!availability.available) {
      store.update('voice', { status: 'ERROR', errorMessage: availability.reason });
      return false;
    }
    if (this.listeningRequested) return true;
    this.listeningRequested = true;
    this.sessionId += 1;
    store.update('voice', { sessionId: this.sessionId, eventSequence: 0, status: 'STARTING', errorMessage: '' });
    this.recordDiagnostic('VOICE_SESSION_START');
    if (this.nativeBridge) {
      try {
        const bytes = this.window.crypto.getRandomValues(new Uint8Array(16));
        this.nativeSessionToken = Array.from(bytes, byte => byte.toString(16).padStart(2, '0')).join('');
        if (this.nativeBridge.startListening(this.nativeSessionToken) !== true) throw new Error('native-start-failed');
        this.nativeListening = true;
        store.update('voice', { status: 'LISTENING', errorMessage: '' });
        return true;
      } catch (error) {
        this.nativeSessionToken = null;
        this.nativeListening = false;
        this.listeningRequested = false;
        store.update('voice', { status: 'ERROR', errorMessage: 'Android offline recognizer không khởi động được.' });
        return false;
      }
    }
    this.networkFailures = 0;
    return this.startRecognition();
  }

  startRecognition() {
    if (!this.listeningRequested || this.isDocumentHidden()) return false;
    this.networkFailures = 0;
    return this.engine.start();
  }

  /** Engine events: interim = preview only; final = the only input that may reach the command controller. */
  handleEngineEvent(event) {
    const perf = this.window?.performance;
    const mark = { engine_t: event.t, utterance_id: event.utteranceId };
    switch (event.type) {
      case 'start':
        store.update('voice', { status: 'LISTENING', errorMessage: '' });
        this.recordDiagnostic('VOICE_RECOGNITION_START');
        break;
      case 'speech-start':
        store.update('voice', { status: 'SPEECH_DETECTED', errorMessage: '' });
        this.recordDiagnostic('VOICE_SPEECH_START', mark);
        break;
      case 'speech-end':
        this.lastSpeechEndAt = event.t;
        store.update('voice', { status: 'PROCESSING' });
        this.recordDiagnostic('VOICE_SPEECH_END', mark);
        break;
      case 'interim':
        if (!this.listeningRequested || this.isDocumentHidden()) break;
        this.processInterimTranscript(event.transcript);
        break;
      case 'final':
        this.handleFinalTranscript(event);
        break;
      case 'end':
        this.recordDiagnostic('VOICE_RECOGNITION_END');
        break;
      case 'restart':
        this.recordDiagnostic('VOICE_RECOGNITION_RESTART', { restart_count: event.count });
        break;
      case 'error':
        this.handleEngineError(event);
        break;
      case 'session-stop':
        if (this.listeningRequested && event.reason !== 'user') this.listeningRequested = false;
        break;
      default:
        break;
    }
    void perf;
  }

  handleEngineError(event) {
    this.recordDiagnostic('VOICE_RECOGNITION_ERROR', { error: event.error, fatal: event.fatal });
    if (event.error === 'no-speech') return;
    if (event.fatal) {
      this.listeningRequested = false;
      this.commandController.cancelMotion?.('VOICE_RECOGNITION_ERROR');
      if (store.getState().commandMode === 'VOICE') this.commandController.setMode('MANUAL');
      const exhausted = event.error === 'network';
      const messages = {
        'not-allowed': 'Microphone bị từ chối. Cho phép quyền microphone cho trang HTTPS trong Chrome rồi bật lại.',
        'service-not-allowed': 'Trình duyệt không cho phép dịch vụ SpeechRecognition (WebView/Brave không có backend). Dùng Chrome Android.',
        'audio-capture': 'Không truy cập được microphone. Kiểm tra quyền và thiết bị micro.',
        'language-not-supported': 'Trình duyệt không có dịch vụ nhận dạng vi-VN.'
      };
      const message = exhausted
        ? 'Mất kết nối dịch vụ nhận dạng sau ba lần thử. Đã tắt nghe; kiểm tra Internet rồi bật lại.'
        : (messages[event.error] || `Lỗi SpeechRecognition (${event.error}); đã dừng để tránh tự khởi động lặp.`);
      store.update('voice', { status: 'ERROR', errorMessage: message });
    } else if (event.error === 'network') {
      this.commandController.cancelMotion?.('VOICE_NETWORK_RETRY');
      store.update('voice', { errorMessage: `Dịch vụ nhận dạng mất mạng; thử lại (${event.retry}/${MAX_NETWORK_RETRIES}).` });
    }
  }

  handleFinalTranscript(event) {
    if (!this.listeningRequested || this.isDocumentHidden()) return;
    // Only an utterance committed by the engine's Finalizer may reach the parser/controller.
    if (event.committed !== true) { this.recordDiagnostic('VOICE_UNCOMMITTED_FINAL_IGNORED', { utterance_id: event.utteranceId }); return; }
    const transcript = event.transcript;
    const t0 = event.t;
    this.processTranscript(transcript);
    const controlCommand = parseVietnameseControlCommand(transcript);
    store.update('voice', { eventSequence: store.getState().voice.eventSequence + 1 });
    const parseDoneAt = this.window?.performance?.now?.() ?? t0;
    if (controlCommand?.type === 'VOICE_OFF') {
      this.stopListening();
      this.commandController.execute(controlCommand);
    } else if (controlCommand) {
      const sessionId = this.sessionId;
      this.commandController.execute(controlCommand, { transcript,
        isCurrent: () => this.sessionId === sessionId && this.listeningRequested && !this.isDocumentHidden() });
    }
    const dispatchedAt = this.window?.performance?.now?.() ?? t0;
    store.update('voice', { latency: { finalAt: t0, speechEndAt: this.lastSpeechEndAt ?? null,
      speechEndToFinalMs: this.lastSpeechEndAt != null ? Math.round(t0 - this.lastSpeechEndAt) : null,
      parseMs: +(parseDoneAt - t0).toFixed(2), dispatchMs: +(dispatchedAt - t0).toFixed(2) } });
    this.recordDiagnostic('VOICE_FINAL_PROCESSED', { transcript, utterance_id: event.utteranceId,
      parse_ms: +(parseDoneAt - t0).toFixed(2), dispatch_ms: +(dispatchedAt - t0).toFixed(2) });
  }

  /**
   * Stop the microphone session.
   * Default: also cancels motion and revokes the operator's voice authorisation (mic off / error / page hidden).
   * `keepAuthorisation` is only for the recognition lifecycle that is NOT a safety event; callers must not use it
   * for faults, permission loss, backgrounding or errors.
   */
  stopListening({ keepAuthorisation = false } = {}) {
    const wasListening = this.listeningRequested;
    this.listeningRequested = false;
    this.nativeSessionToken = null;
    if (keepAuthorisation) this.commandController.stopDriveKeepAuthorisation?.('VOICE_RECOGNITION_RESTART');
    else this.commandController.cancelMotion?.();
    if (this.nativeBridge && this.nativeListening) {
      try { this.nativeBridge.stopListening?.(); } catch (error) { /* native cleanup is best effort */ }
      this.nativeListening = false;
    }
    this.engine?.stop('user');
    store.update('voice', { status: 'IDLE', errorMessage: '', ...(wasListening ? { activeMotionMode: 'STOPPED' } : {}) });
    if (wasListening) this.recordDiagnostic('VOICE_SESSION_STOP');
  }

  parseCommandGrammar(text) {
    return parseVietnameseCommand(text);
  }

  handleNativeResult(payload) {
    if (!this.listeningRequested || !this.nativeListening || this.isDocumentHidden() ||
        !this.nativeSessionToken || payload?.sessionToken !== this.nativeSessionToken) return;
    const transcript = payload.transcript;
    if (typeof transcript !== 'string' || !transcript.trim() || transcript.length > 512) return;
    const key = transcript.normalize('NFC').toLocaleLowerCase('vi-VN').replace(/\s+/g, ' ').trim();
    const now = Date.now();
    if (key === this.lastFinalKey && now - this.lastFinalAt < 1800) return;
    this.lastFinalKey = key;
    this.lastFinalAt = now;
    this.processTranscript(transcript);
    const command = parseVietnameseControlCommand(transcript);
    store.update('voice', { eventSequence: store.getState().voice.eventSequence + 1 });
    if (command?.type === 'VOICE_OFF') this.stopListening();
    if (command) {
      const token = payload.sessionToken;
      this.commandController.execute(command, { transcript,
        isCurrent: () => this.nativeSessionToken === token && this.nativeListening &&
          this.listeningRequested && !this.isDocumentHidden() });
    }
  }

  processTranscript(rawText) {
    const transcript = String(rawText || '').trim();
    const parsed = parseVietnameseCommand(transcript);
    if (parsed) {
      store.update('voice', { transcript, status: 'RECOGNIZED', parsedCommand: parsed, errorMessage: '', interim: false });
      this.recordDiagnostic('VOICE_COMMAND_PARSED', { transcript, command_type: parsed.voiceType,
        distance_m: parsed.distance_m ?? null, speed_mps: parsed.speed_mps ?? parsed.requestedSpeedMps ?? null,
        blockers: parsed.blockers ?? [] });
    } else {
      store.update('voice', { transcript, status: 'ERROR', parsedCommand: null, interim: false, errorMessage: `Chưa hiểu câu lệnh: “${transcript}”` });
      this.recordDiagnostic('VOICE_COMMAND_REJECTED', { transcript, reason: 'UNRECOGNIZED_OR_AMBIGUOUS' });
    }
    return parsed;
  }

  processInterimTranscript(rawText) {
    const transcript = String(rawText || '').trim();
    if (!transcript) return null;
    const parsed = parseVietnameseCommand(transcript);
    store.update('voice', {
      transcript,
      status: 'LISTENING',
      interim: true,
      parsedCommand: parsed ? { ...parsed, previewOnly: true, execution: 'PREVIEW_ONLY' } : null,
      errorMessage: ''
    });
    this.recordDiagnostic('VOICE_INTERIM_TRANSCRIPT', {
      transcript,
      command_type: parsed?.voiceType || null,
      preview_only: true
    });
    return parsed;
  }
}

export const voiceParser = new VoiceParserService();
