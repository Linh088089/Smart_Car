/**
 * Vietnamese Voice Assistant Widget Component
 * Speech-to-text with explicit safe-command mode. Voice movement remains locked.
 */

import { store } from '../state/store.js';
import { coalesceVisual } from '../utils/visual-coalesce.js';
import { voiceParser } from '../services/voice-parser.js';
import { wsAdapter } from '../services/websocket-adapter.js';
import { voiceCommandController } from '../services/voice-command-controller.js';

export function initVoiceAssistantWidget(container) {
  container.innerHTML = `
    <div class="cockpit-card area-voice">
      <div class="card-header">
        <span class="card-title">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <path d="M12 1a3 3 0 0 0-3 3v8a3 3 0 0 0 6 0V4a3 3 0 0 0-3-3z"/>
            <path d="M19 10v2a7 7 0 0 1-14 0v-2"/>
            <line x1="12" y1="19" x2="12" y2="23"/>
            <line x1="8" y1="23" x2="16" y2="23"/>
          </svg>
          TRỢ LÝ GIỌNG NÓI TIẾNG VIỆT
        </span>
        <span id="badgeVoiceStatus" class="card-badge badge-demo">SẴN SÀNG</span>
      </div>

      <div class="voice-assistant-body">
        <!-- Microphone Button & Pulse Ring -->
        <div class="mic-button-wrapper">
          <button id="btnMicTrigger" class="btn-mic" title="Nhận câu nói để xem trước command">
            <svg viewBox="0 0 24 24">
              <path d="M12 1a3 3 0 0 0-3 3v8a3 3 0 0 0 6 0V4a3 3 0 0 0-3-3z"/>
              <path d="M19 10v2a7 7 0 0 1-14 0v-2"/>
              <line x1="12" y1="19" x2="12" y2="23" stroke="currentColor" stroke-width="2"/>
              <line x1="8" y1="23" x2="16" y2="23" stroke="currentColor" stroke-width="2"/>
            </svg>
          </button>
          <div class="mic-pulse-ring"></div>
        </div>

        <div id="txtMicAvailability" class="voice-mic-help" role="status"></div>
        <button id="btnVoiceMode" class="btn btn-secondary" type="button" aria-pressed="false">BẬT CHẾ ĐỘ LỆNH AN TOÀN</button>
        <button id="btnVoiceLive" class="btn btn-secondary" type="button" aria-pressed="false">SUPERVISED LIVE (ĐANG KHÓA)</button>
        <div id="txtVoiceExecution" class="voice-preview-notice" role="status">Voice chỉ được phép STOP / E-STOP; lệnh chuyển động đang khóa chờ kiểm chứng phần cứng.</div>
        <div id="txtVoiceLiveState" class="voice-preview-notice" role="status">Chưa có phiên giọng nói.</div>

        <!-- Transcript & Feedback Box -->
        <div class="voice-status-box">
          <div style="font-size:10px; color:var(--text-muted); text-transform:uppercase;">VĂN BẢN NHẬN DIỆN:</div>
          <div id="txtVoiceTranscript" class="voice-transcript">Chưa có khẩu lệnh nào...</div>
          <div id="txtVoiceIntent" class="voice-parsed-intent"></div>
          <div id="txtVoiceLatency" class="voice-preview-notice" role="status"></div>
        <pre id="txtVoiceCommandPreview" class="voice-command-preview" aria-live="polite">Chưa có command preview.</pre>
        </div>

        <!-- Quick Voice Command Suggestions (Click to simulate speech) -->
        <div class="voice-suggestions">
          <button class="voice-chip" data-cmd="Chạy thẳng 5 mét">"Chạy thẳng 5 mét"</button>
          <button class="voice-chip" data-cmd="Chạy 2 mét">"Chạy 2 mét"</button>
          <button class="voice-chip" data-cmd="Xe tiến">"Xe tiến"</button>
          <button class="voice-chip" data-cmd="Xe lùi">"Xe lùi"</button>
          <button class="voice-chip" data-cmd="Rẽ trái">"Rẽ trái"</button>
          <button class="voice-chip" data-cmd="Rẽ phải">"Rẽ phải"</button>
          <button class="voice-chip" data-cmd="Dừng xe">"Dừng xe"</button>
          <button class="voice-chip" data-cmd="Đặt tốc độ 0,8 m/s">"Đặt tốc độ 0,8 m/s"</button>
          <button class="voice-chip" data-cmd="Tăng tốc">"Tăng tốc"</button>
          <button class="voice-chip" data-cmd="Giảm tốc">"Giảm tốc"</button>
          <button class="voice-chip" data-cmd="Tốc độ hiện tại">"Tốc độ hiện tại"</button>
          <button class="voice-chip" data-cmd="Quãng đường đã đi">"Quãng đường đã đi"</button>
          <button class="voice-chip" data-cmd="Trạng thái xe">"Trạng thái xe"</button>
          <button class="voice-chip" data-cmd="Tắt điều khiển giọng nói">"Tắt điều khiển giọng nói"</button>
          <button class="voice-chip" data-cmd="Lùi 25 centimet">"Lùi 25 centimet"</button>
          <button class="voice-chip" data-cmd="Quay đầu">"Quay đầu"</button>
        </div>

        <!-- Manual Text Input Fallback -->
        <div style="display:flex; gap:6px; width:100%; margin-top:4px;">
          <input type="text" id="inputVoiceSim" class="cockpit-input"
            placeholder="Nhập câu để xem trước (vd: chạy 1,25 m)..." style="font-size:12px;" />
          <button id="btnSendVoiceSim" class="btn btn-secondary" style="padding:4px 12px; font-size:11px;">
            XEM TRƯỚC
          </button>
        </div>
        <div class="voice-preview-notice">Tiến/lùi/rẽ chỉ hiển thị preview và luôn bị từ chối ở bước thực thi. Không có voice DRIVE.</div>
      </div>
    </div>
  `;

  const btnMic = container.querySelector('#btnMicTrigger');
  const btnVoiceMode = container.querySelector('#btnVoiceMode');
  const btnVoiceLive = container.querySelector('#btnVoiceLive');
  const txtVoiceExecution = container.querySelector('#txtVoiceExecution');
  const badgeVoice = container.querySelector('#badgeVoiceStatus');
  const txtTranscript = container.querySelector('#txtVoiceTranscript');
  const txtIntent = container.querySelector('#txtVoiceIntent');
  const txtPreview = container.querySelector('#txtVoiceCommandPreview');
  const txtLatency = container.querySelector('#txtVoiceLatency');
  const txtLiveState = container.querySelector('#txtVoiceLiveState');
  const micAvailability = container.querySelector('#txtMicAvailability');
  const chips = container.querySelectorAll('.voice-chip');
  const inputSim = container.querySelector('#inputVoiceSim');
  const btnSendSim = container.querySelector('#btnSendVoiceSim');

  let availability = voiceParser.getSpeechAvailability();
  let modelStatus = store.getState().voice.nativeModelStatus;
  const initialMode = store.getState().commandMode;
  btnVoiceMode.hidden = true; // redundant: the microphone button already switches to VOICE mode
  btnVoiceMode.setAttribute('aria-pressed', String(initialMode === 'VOICE'));
  btnVoiceMode.disabled = store.getState().isDemoMode;
  btnVoiceMode.textContent = initialMode === 'VOICE' ? 'TẮT CHẾ ĐỘ LỆNH AN TOÀN' : 'BẬT CHẾ ĐỘ LỆNH AN TOÀN';
  if (initialMode === 'VOICE') txtVoiceExecution.textContent = 'Đã bật Voice mode. Chỉ STOP / E-STOP được phép gửi; chuyển động vẫn bị khóa.';
  micAvailability.textContent = availability.reason;
  btnMic.disabled = !availability.available;
  btnMic.title = availability.available ? availability.reason : 'Micro hiện không khả dụng';
  // Trigger speech recognition
  btnMic.addEventListener('click', () => {
    if (voiceParser.isListeningEnabled()) {
      voiceParser.stopListening();
      if (store.getState().commandMode === 'VOICE') wsAdapter.setCommandMode('MANUAL');
    } else {
      if (store.getState().commandMode !== 'VOICE' && !wsAdapter.setCommandMode('VOICE')) {
        store.update('voice', { status: 'ERROR', errorMessage: 'Voice mode chỉ khả dụng trong HARDWARE REAL; không gửi lệnh xe.' });
        return;
      }
      voiceParser.startListening();
    }
  });

  btnVoiceMode.addEventListener('click', () => {
    const nextMode = store.getState().commandMode === 'VOICE' ? 'MANUAL' : 'VOICE';
    if (nextMode === 'MANUAL') voiceParser.stopListening();
    wsAdapter.setCommandMode(nextMode);
  });
  btnVoiceLive.addEventListener('click', () => {
    if (store.getState().voice.executionMode === 'SUPERVISED_LIVE') {
      voiceCommandController.cancelMotion('VOICE_LIVE_DISABLED');
      return;
    }
    const enabled = voiceParser.requestVoiceDrivingAuthorization();
    store.update('voice', { commandStatus: enabled ? 'Đã cho phép lái bằng giọng nói.' : 'Không cấp được quyền: kiểm tra micro, CLAIM, ARM và CAN.' });
  });

  // Suggestion chips
  chips.forEach(chip => {
    chip.addEventListener('click', () => {
      if (voiceParser.isListeningEnabled()) voiceParser.stopListening();
      voiceParser.processTranscript(chip.dataset.cmd);
    });
  });

  // Manual text simulation
  const handleSimSend = () => {
    const text = inputSim.value.trim();
    if (text) {
      if (voiceParser.isListeningEnabled()) voiceParser.stopListening();
      voiceParser.processTranscript(text);
      inputSim.value = '';
    }
  };

  btnSendSim.addEventListener('click', handleSimSend);
  inputSim.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') handleSimSend();
  });

  const renderLiveState = () => {
    const state = store.getState();
    const voice = state.voice;
    const commissioned = wsAdapter.voiceCommissioningReady();
    const live = voice.executionMode === 'SUPERVISED_LIVE';
    const canGrant = commissioned && wsAdapter.canEnableVoiceDrive() && availability.available;
    btnVoiceLive.disabled = !live && !canGrant;
    btnVoiceLive.title = live ? 'Thu hồi quyền; dừng phiên chạy hiện tại.' : !availability.available
      ? availability.reason : canGrant ? 'Bật micro nếu cần và cấp quyền sau khi bạn bấm.' : 'Cần CLAIM, ARM và telemetry CAN hợp lệ.';
    btnVoiceLive.setAttribute('aria-pressed', String(live));
    btnVoiceLive.textContent = !commissioned ? 'LÁI BẰNG GIỌNG NÓI CHƯA SẴN SÀNG'
      : live ? 'THU HỒI QUYỀN LÁI BẰNG GIỌNG NÓI' : voiceParser.isListeningEnabled()
        ? 'CHO PHÉP LÁI BẰNG GIỌNG NÓI' : 'BẬT MICRO VÀ CHO PHÉP LÁI BẰNG GIỌNG NÓI';
    const motion = state.motionTask;
    const remaining = motion.fresh && motion.progressPermille != null && voice.parsedCommand?.distance_m != null
      ? ` · còn ${(voice.parsedCommand.distance_m * (1000 - motion.progressPermille) / 1000).toFixed(2)} m` : '';
    // Desired state is NOT shown as fact: the headline comes from real telemetry; desired/accepted are separate fields.
    const DESIRED_VI = { FORWARD: 'tiến', REVERSE: 'lùi', STOPPED: 'dừng', ESTOP: 'DỪNG KHẨN CẤP', DIRECTION_CHANGE: 'đổi chiều', FAULT: 'LỖI/THU HỒI' };
    const t = state.telemetry;
    const fresh = t.fresh === true && !state.isDemoMode;
    const duty = fresh && Number.isFinite(t.activeDuty) ? t.activeDuty : null;
    const moving = fresh && Number.isFinite(t.speedMps) && Math.abs(t.speedMps) > 0.02;
    let actual;
    if (state.safety.isEstopActive) actual = 'DỪNG KHẨN CẤP (xác nhận từ xe)';
    else if (!fresh) actual = 'không có telemetry — không xác nhận được';
    else if (duty > 0 && moving) actual = 'motor xuất PWM, encoder ghi nhận bánh quay';
    else if (duty > 0) actual = 'motor có xuất PWM, encoder chưa ghi nhận bánh quay';
    else actual = 'motor dừng (duty 0)';
    const pwmInfo = voice.requestedPwm != null
      ? `PWM yêu cầu: ${voice.requestedPwm}% · lệnh: ${voice.appliedPwmCommand ?? '—'}%`
      : `Slider: ${state.controls.throttlePercent}%`;
    const accepted = voice.liveDeadlineAt ? `đã gửi (${pwmInfo})` : 'không có lệnh đang chạy';
    const desiredVi = `Mong muốn: ${DESIRED_VI[voice.desiredMotion] || 'dừng'} · Lệnh: ${accepted} · Thực tế: ${actual}`;
    txtLiveState.textContent = `${desiredVi} · Phiên #${voice.sessionId} · ${voice.status} · ${voice.executionMode}${voice.liveDeadlineAt ? ' · ĐANG GỬI LỆNH' : ''}${remaining} · ${state.session.isController ? 'CONTROLLER' : 'OBSERVER'} · ARM ${state.session.isArmed ? 'YES' : 'NO'} · CAN ${state.connection.canBus} · STM32 ${state.connection.stm32} · ${state.telemetry.fresh ? `đo ${state.telemetry.speedMps ?? '—'} m/s, ${state.telemetry.distanceM ?? '—'} m` : 'telemetry STALE'}`;
  };

  // State updates
  const paintVoice = coalesceVisual(() => {
    const voice = store.getState().voice;
    if (modelStatus !== voice.nativeModelStatus) {
      modelStatus = voice.nativeModelStatus;
      availability = voiceParser.getSpeechAvailability();
      micAvailability.textContent = availability.reason;
      btnMic.disabled = !availability.available;
      btnMic.title = availability.reason;
    }
    renderLiveState();
    if (voice.commandStatus) txtVoiceExecution.textContent = voice.commandStatus;
    if (voice.status === 'LISTENING' || voice.status === 'SPEECH_DETECTED') {
      btnMic.classList.add('listening');
      const hasInterim = voice.interim === true && voice.transcript;
      badgeVoice.textContent = voice.status === 'SPEECH_DETECTED' || hasInterim ? 'ĐÃ NGHE THẤY GIỌNG' : 'ĐANG NGHE...';
      badgeVoice.className = 'card-badge badge-connected';
      txtTranscript.textContent = hasInterim ? `… ${voice.transcript}` : 'Đang lắng nghe âm thanh từ microphone...';
      txtIntent.textContent = hasInterim && voice.parsedCommand
        ? `Ứng viên (chỉ xem trước, KHÔNG thực thi): ${voice.parsedCommand.voiceType || voice.parsedCommand.type}` : '';
      txtLatency.textContent = '';
    } else if (voice.status === 'PROCESSING') {
      btnMic.classList.remove('listening');
      badgeVoice.textContent = 'XỬ LÝ...';
      badgeVoice.className = 'card-badge badge-demo';
      txtTranscript.textContent = voice.transcript ? `"${voice.transcript}"` : 'Đang chờ kết quả cuối từ dịch vụ nhận dạng...';
    } else if (voice.status === 'RECOGNIZED') {
      btnMic.classList.toggle('listening', voiceParser.isListeningEnabled());
      badgeVoice.textContent = 'ĐÃ NHẬN DẠNG GIỌNG';
      badgeVoice.className = 'card-badge badge-demo';
      txtTranscript.textContent = `"${voice.transcript}"`;
      if (voice.parsedCommand) {
        const blockers = voice.parsedCommand.blockers || [];
        txtIntent.textContent = voice.parsedCommand.missing_unit
          ? `⚠ Thiếu đơn vị tốc độ; chưa tự suy ra ${voice.parsedCommand.missing_unit}.`
          : blockers.length
            ? `Dạng lệnh: ${voice.parsedCommand.type} · cổng production: ${blockers.join(', ')}`
            : `Dạng lệnh: ${voice.parsedCommand.type} · xem kết quả thực thi riêng`;
        txtPreview.textContent = JSON.stringify(voice.parsedCommand, null, 2);
      }
      const lat = voice.latency;
      txtLatency.textContent = lat ? `Độ trễ (callback trình duyệt, không phải lúc hết nói thật): speech-end→final ${lat.speechEndToFinalMs ?? '—'} ms · parse ${lat.parseMs} ms · dispatch ${lat.dispatchMs} ms` : '';
    } else if (voice.status === 'ERROR') {
      btnMic.classList.toggle('listening', voiceParser.isListeningEnabled());
      badgeVoice.textContent = 'LỖI / TỪ CHỐI';
      badgeVoice.className = 'card-badge badge-estop';
      txtTranscript.textContent = voice.errorMessage || 'Lỗi nhận dạng';
      txtIntent.textContent = '';
      txtPreview.textContent = 'Chưa có command preview.';
    } else {
      btnMic.classList.remove('listening');
      badgeVoice.textContent = 'SẴN SÀNG';
      badgeVoice.className = 'card-badge badge-demo';
    }
  });
  store.subscribe('voice', paintVoice);
  store.subscribe('commandMode', mode => {
    btnVoiceMode.setAttribute('aria-pressed', String(mode === 'VOICE'));
    btnVoiceMode.textContent = mode === 'VOICE' ? 'TẮT CHẾ ĐỘ LỆNH AN TOÀN' : 'BẬT CHẾ ĐỘ LỆNH AN TOÀN';
    if (mode === 'MANUAL' && voiceParser.isListeningEnabled()) voiceParser.stopListening();
    renderLiveState();
  });
  store.subscribe('isDemoMode', isDemo => {
    btnVoiceMode.disabled = isDemo;
    if (isDemo && store.getState().commandMode === 'VOICE') {
      voiceParser.stopListening();
      wsAdapter.setCommandMode('MANUAL');
    }
  });
  const paintLiveState = coalesceVisual(() => renderLiveState());
  ['session', 'connection', 'telemetry', 'motionTask'].forEach(key => store.subscribe(key, paintLiveState));
  renderLiveState();
}

