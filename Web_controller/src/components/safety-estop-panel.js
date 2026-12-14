/**
 * Safety & Emergency Stop Panel Component
 * Multi-tier fail-safe manager and hardware watchdog diagnostic monitor.
 */

import { wsAdapter } from '../services/websocket-adapter.js';
import { store } from '../state/store.js';

export function initSafetyEstopPanel(container) {
  container.innerHTML = `
    <div class="cockpit-card area-safety">
      <div class="card-header">
        <span class="card-title" style="color:var(--accent-crimson);">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <path d="M10.29 3.86L1.82 18a2 2 0 0 0 1.71 3h16.94a2 2 0 0 0 1.71-3L13.71 3.86a2 2 0 0 0-3.42 0z"/>
            <line x1="12" y1="9" x2="12" y2="13"/>
            <line x1="12" y1="17" x2="12.01" y2="17"/>
          </svg>
          HỆ THỐNG AN TOÀN & DỪNG KHẨN CẤP
        </span>
        <span id="badgeEstopState" class="card-badge badge-connected">AN TOÀN</span>
      </div>

      <div style="display:flex; flex-direction:column; gap:12px;">
        <div style="display:flex;gap:6px;flex-wrap:wrap;">
          <button id="btnClaimControl" class="btn btn-secondary">CLAIM CONTROL</button>
          <button id="btnArmVehicle" class="btn btn-secondary">ARM</button>
          <button id="btnDisarmVehicle" class="btn btn-secondary">DISARM</button>
          <button id="btnReleaseControl" class="btn btn-secondary">RELEASE</button>
        </div>
        <div id="txtArmReadiness" role="status" style="font-size:11px;overflow-wrap:anywhere;"></div>
        <div id="txtControlSession" role="status" style="font-size:11px;overflow-wrap:anywhere;">DEMO — KHÔNG ĐIỀU KHIỂN PHẦN CỨNG</div>
        <div id="txtRealTelemetry" style="font-size:11px;overflow-wrap:anywhere;"></div>
        <!-- Massive Emergency Stop Button -->
        <button id="btnTriggerEstop" class="btn-estop">
          <svg width="24" height="24" viewBox="0 0 24 24" fill="currentColor">
            <rect x="5" y="5" width="14" height="14" rx="2" />
          </svg>
          EMERGENCY STOP (E-STOP)
        </button>

        <!-- Latched Fault Alert Banner -->
        <div id="estopAlertBox" style="display:none; background:rgba(255,23,68,0.15); border:1px solid #FF1744; border-radius:6px; padding:8px 12px; font-size:12px; color:#FF8A80;">
          <div style="font-weight:700; margin-bottom:2px;">⚠️ ĐÃ KÍCH HOẠT DỪNG KHẨN CẤP (LATCHED)</div>
          <div id="txtEstopReason" style="font-size:11px; color:#FFCDD2; margin-bottom:8px;">Hệ thống động cơ và bánh lái đã bị ngắt toàn bộ.</div>
          <button id="btnResetEstop" class="btn btn-secondary" style="width:100%; border-color:#FF5252; color:#FFFFFF; font-size:11px; padding:4px;">
            MỞ KHÓA VÀ RESET LỖI (CLEAR E-STOP)
          </button>
        </div>

        <div id="faultClearPanel" style="display:none; background:rgba(255,152,0,0.10); border:1px solid #FF9800; border-radius:6px; padding:8px 12px; font-size:12px;">
          <div style="font-weight:700; margin-bottom:4px;">LỖI CÓ THỂ XÓA: <span id="txtClearFaultCode">—</span></div>
          <div style="font-size:11px; margin-bottom:8px;">Xóa cờ lỗi không sửa nguyên nhân vật lý CAN. Nếu lỗi còn tồn tại, STM32 sẽ báo lại và ARM tiếp tục bị khóa.</div>
          <button id="btnClearFault" class="btn btn-secondary" style="width:100%; border-color:#FF9800;">CLEAR FAULT</button>
          <div id="txtClearFaultStatus" role="status" style="font-size:11px; margin-top:6px;"></div>
        </div>

        <!-- Watchdog & Link Diagnostics -->
        <div style="display:grid; grid-template-columns:1fr 1fr; gap:6px; font-size:11px;">
          <div style="background:var(--bg-surface); padding:6px; border-radius:4px; border:1px solid var(--border-subtle);">
            <div style="color:var(--text-muted);">HEARTBEAT TIMEOUT:</div>
            <div class="tabular-nums" style="color:var(--accent-green); font-weight:700;">200 ms (COMMAND TIMEOUT)</div>
          </div>
          <div style="background:var(--bg-surface); padding:6px; border-radius:4px; border:1px solid var(--border-subtle);">
            <div style="color:var(--text-muted);">PHANH DRV8871:</div>
            <div id="txtBrakeStatus" class="tabular-nums" style="color:var(--text-primary); font-weight:700;">READY (IN1/IN2)</div>
          </div>
        </div>
      </div>
    </div>
  `;

  const btnEstop = container.querySelector('#btnTriggerEstop');
  const alertBox = container.querySelector('#estopAlertBox');
  const txtReason = container.querySelector('#txtEstopReason');
  const btnReset = container.querySelector('#btnResetEstop');
  const badgeState = container.querySelector('#badgeEstopState');
  const txtBrake = container.querySelector('#txtBrakeStatus');
  const faultClearPanel = container.querySelector('#faultClearPanel');
  const btnClearFault = container.querySelector('#btnClearFault');
  const txtClearFaultCode = container.querySelector('#txtClearFaultCode');
  const txtClearFaultStatus = container.querySelector('#txtClearFaultStatus');

  // Move the same E-STOP node into a fixed mobile dock on narrow viewports.
  // Reparenting keeps its handler and state; desktop returns it to its original place.
  const mobileEstopDock = document.getElementById('mobileEstopDock');
  const mobileLayout = window.matchMedia('(max-width: 992px)');
  function placeEstopForViewport() {
    if (!mobileEstopDock) return;
    if (mobileLayout.matches) mobileEstopDock.appendChild(btnEstop);
    else alertBox.before(btnEstop);
  }
  placeEstopForViewport();
  if (mobileLayout.addEventListener) mobileLayout.addEventListener('change', placeEstopForViewport);
  else mobileLayout.addListener?.(placeEstopForViewport);

  btnEstop.addEventListener('click', () => {
    if (!store.getState().isDemoMode) wsAdapter.sendEmergencyStop();
    store.triggerEStop('NGƯỜI DÙNG NHẤN NÚT E-STOP');
  });

  btnReset.addEventListener('click', () => {
    if (store.getState().isDemoMode) store.resetEStop();
    else wsAdapter.clearFault();
  });
  btnClearFault.addEventListener('click', () => {
    const s = store.getState();
    if (!wsAdapter.canRequestFaultClear()) return;
    const code = `0x${(s.telemetry.faultFlags ?? 0).toString(16).padStart(2, '0')}`;
    const confirmed = window.confirm(`Gửi CLEAR_FAULT cho ${code}? Xe vẫn DISARMED. Xóa cờ không sửa lỗi vật lý CAN.`);
    if (confirmed) wsAdapter.requestFaultClear(true);
  });

  container.querySelector('#btnClaimControl').addEventListener('click', () => wsAdapter.claimControl());
  container.querySelector('#btnArmVehicle').addEventListener('click', () => wsAdapter.requestArm());
  container.querySelector('#btnDisarmVehicle').addEventListener('click', () => wsAdapter.cancelControl(true, 'user_disarm'));
  container.querySelector('#btnReleaseControl').addEventListener('click', () => wsAdapter.releaseControl());
  function renderSession() {
    const s = store.getState();
    const real = !s.isDemoMode;
    const session = s.session;
    const d = session.lastWebDisarmDiagnostic;
    const diagnostic = d ? ` / first=${d.reason} t=${d.timestamp_epoch_ms} ctrl=${d.controller_id} ws=${d.websocket_state} buf=${d.buffered_amount}B bp=${d.backpressure_age_ms}ms driveAge=${d.last_drive_age_ms ?? 'n/a'}ms fault=${d.fault_flags ?? 'n/a'} veh=${d.vehicle_state ?? 'n/a'} estop=${d.is_estop} stmArm=${d.stm32_is_armed ?? 'n/a'} ctrlArm=${d.esp32_control_armed ?? 'n/a'}` : '';
    container.querySelector('#txtControlSession').textContent = !real ? 'DEMO — KHÔNG ĐIỀU KHIỂN PHẦN CỨNG'
      : `${s.connection.websocket} / ${s.connection.dataState || 'STALE'} / ${session.isController ? 'CONTROLLER' : 'OBSERVER'} / ${session.armPending ? 'ARM PENDING' : session.isArmed ? 'ARMED' : 'DISARMED'} ${session.lastError || ''}${session.lastWebDisarmSource ? ` / WEB DISARM: ${session.lastWebDisarmSource}` : ''} / armState=${session.armState || 'DISARMED'}${session.armInhibit ? ` inhibit=${session.armInhibit}` : ''}${diagnostic}`;
    const armReadiness = wsAdapter.getArmReadiness();
    const armButton = container.querySelector('#btnArmVehicle');
    armButton.disabled = !real || !armReadiness.eligible;
    container.querySelector('#txtArmReadiness').textContent = armReadiness.eligible
      ? 'ARM sẵn sàng — chỉ kích hoạt sau thao tác người dùng.'
      : `ARM bị khóa: ${armReadiness.reason}`;
    container.querySelector('#btnClaimControl').disabled = !real || s.connection.websocket !== 'CONNECTED' || session.isController;
    btnReset.disabled = real && !session.isController;
    const faultFlags = telFlags(s.telemetry.faultFlags);
    const clearMask = faultFlags & 0xfc;
    faultClearPanel.style.display = real && !s.safety.isEstopActive && clearMask ? 'block' : 'none';
    btnClearFault.disabled = !wsAdapter.canRequestFaultClear();
    txtClearFaultCode.textContent = `0x${faultFlags.toString(16).padStart(2, '0')}`;
    const clearStatus = s.safety.faultClearStatus;
    const statusText = {
      PENDING: 'Đã gửi yêu cầu; đang chờ telemetry STM32 mới.',
      CLEARED: 'Telemetry STM32 mới xác nhận các bit lỗi yêu cầu đã xóa. Xe vẫn DISARMED.',
      PERSISTING: 'STM32 vẫn báo lỗi; ARM tiếp tục bị khóa. Kiểm tra nguyên nhân vật lý CAN.',
      UNCONFIRMED: 'Chưa có telemetry STM32 xác nhận; không coi là đã xóa.',
      REJECTED: `ESP32 từ chối: ${s.safety.faultClearReason}`,
      SEND_FAILED: 'Không gửi được yêu cầu CLEAR_FAULT.',
      INTERRUPTED: 'Mất kết nối trước khi STM32 xác nhận.',
      REAPPEARED: 'Lỗi đã xuất hiện lại; ARM tiếp tục bị khóa.'
    };
    txtClearFaultStatus.textContent = statusText[clearStatus] || '';
    if (real) {
      badgeState.textContent = s.safety.isEstopActive ? 'E-STOP LATCHED' : s.connection.dataState === 'STALE' || s.connection.dataState === 'DISCONNECTED' ? 'DATA STALE' : s.connection.dataState === 'FAULT' ? 'FAULT' : session.isArmed ? 'ARMED' : 'DISARMED';
      badgeState.className = `card-badge ${session.isArmed && s.connection.dataState === 'CONNECTED' ? 'badge-connected' : 'badge-demo'}`;
      txtBrake.textContent = s.telemetry.fresh ? `MOTOR: ${s.telemetry.motorState}` : 'CH?A C? D? LI?U M?I';
    }
    const tel = s.telemetry;
    container.querySelector('#txtRealTelemetry').textContent = !real ? ''
      : `Motor: ${tel.motorState} | Servo: ${tel.servoState} | Vehicle: ${tel.vehicleState} | Góc lệnh STM32: ${Number.isFinite(tel.steeringCommandDeg) ? tel.steeringCommandDeg.toFixed(1) + '°' : '—'} | Duty: ${tel.activeDuty ?? '—'}% | CAN LINK: ${s.connection.canBus} | STM32 DATA: ${s.connection.stm32 === 'ONLINE' ? 'FRESH' : 'STALE'} | SAFETY: ${s.connection.safetyStatus} | MOTION: ${s.connection.motionReadiness}${s.connection.motionReadinessReason ? ` (${s.connection.motionReadinessReason})` : ''} | Fault flags: ${tel.faultFlags ?? '—'} | Encoder: ${tel.encoderCalibrated == null ? 'STALE' : tel.encoderCalibrated ? 'Đã hiệu chuẩn' : 'Chưa hiệu chuẩn'}`;
  }
  for (const key of ['session', 'connection', 'telemetry', 'isDemoMode', 'safety']) store.subscribe(key, renderSession);
  renderSession();

  store.subscribe('safety', (safety) => {
    if (safety.isEstopActive) {
      btnEstop.classList.add('active-fault');
      alertBox.style.display = 'block';
      txtReason.textContent = safety.faultReason || 'Lỗi an toàn hệ thống';
      badgeState.textContent = 'E-STOP LATCHED';
      badgeState.className = 'card-badge badge-estop';
      txtBrake.textContent = store.getState().isDemoMode ? 'DEMO STOP' : 'COAST / SERVO DISABLE — CHỜ TELEMETRY';
      txtBrake.style.color = 'var(--accent-crimson)';
    } else {
      btnEstop.classList.remove('active-fault');
      alertBox.style.display = 'none';
      badgeState.textContent = 'AN TOÀN';
      badgeState.className = 'card-badge badge-connected';
      txtBrake.textContent = 'READY (IN1/IN2)';
      txtBrake.style.color = 'var(--text-primary)';
    }
  });
}

function telFlags(value) { return Number.isInteger(value) ? value & 0xff : 0; }

