/**
 * Header Bar Component
 * Displays system identity, connection status indicators, mode toggles, and battery.
 */

import { store } from '../state/store.js';
import { Formatters } from '../utils/formatters.js';

export function initHeaderBar(container) {
  container.innerHTML = `
    <header class="cockpit-header">
      <div class="brand-section">
        <span class="brand-badge">SC-01</span>
        <div class="brand-title">
          <span>SMART CAR SYSTEM</span>
          <span class="brand-subtitle">STM32F446RE &bull; ESP32 DEV &bull; CAN 500K</span>
        </div>
      </div>

      <div class="header-status-group">
        <!-- Demo / Real Mode Switch -->
        <button id="btnModeToggle" class="btn btn-secondary card-badge badge-demo" title="Nhấn để đổi chế độ">
          <span id="modeText">DEMO MODE</span>
        </button>

        <!-- ESP32 Wi-Fi -->
        <div class="status-pill" title="ESP32 Dashboard WebSocket transport">
          <span id="dotWifi" class="status-indicator-dot online"></span>
          <span class="pill-text">ESP32 LINK</span>
        </div>

        <!-- CAN Bus 500kbps -->
        <div id="canStatusPill" class="status-pill" title="CAN link state from ESP32 gateway">
          <span id="dotCan" class="status-indicator-dot online"></span>
          <span class="pill-text">CAN 500K</span>
        </div>

        <!-- STM32 Core -->
        <div id="stmStatusPill" class="status-pill" title="Freshness of STM32 telemetry">
          <span id="dotStm32" class="status-indicator-dot online"></span>
          <span class="pill-text">STM32</span>
        </div>

        <!-- Battery 3S Li-ion -->
        <div class="battery-pill" title="Nguồn pin 3S Li-ion (9.6V - 12.6V)">
          <svg class="battery-icon-svg" viewBox="0 0 24 24">
            <rect x="2" y="6" width="18" height="12" rx="2" fill="none" stroke="currentColor" stroke-width="2"/>
            <rect id="batteryFill" x="4" y="8" width="12" height="8" rx="1" fill="currentColor"/>
            <path d="M22 10v4" stroke="currentColor" stroke-width="2" stroke-linecap="round"/>
          </svg>
          <span id="txtBatteryVolts" class="tabular-nums">12.1V</span>
          <span id="txtBatteryPct" class="tabular-nums">(88%)</span>
        </div>
      </div>
    </header>
  `;

  // Bind Mode Switch
  const btnMode = container.querySelector('#btnModeToggle');
  const modeText = container.querySelector('#modeText');
  btnMode.addEventListener('click', () => {
    const isDemo = store.getState().isDemoMode;
    const newDemo = !isDemo;
    store.update('isDemoMode', newDemo);
    if (newDemo) {
      modeText.textContent = 'DEMO MODE';
      btnMode.className = 'btn btn-secondary card-badge badge-demo';
      store.addLog('INFO', 'SYS', 'CHUYỂN SANG CHẾ ĐỘ DEMO (MÔ PHỎNG NỘI BỘ)');
    } else {
      modeText.textContent = 'HARDWARE REAL';
      btnMode.className = 'btn btn-secondary card-badge badge-connected';
      store.addLog('WARN', 'SYS', 'CHUYỂN SANG CHẾ ĐỘ PHẦN CỨNG THẬT (KẾT NỐI ESP32 WEBSOCKET)');
    }
  });

  // Subscribe to state updates
  store.subscribe('telemetry', (telemetry) => {
    const txtVolts = container.querySelector('#txtBatteryVolts');
    const txtPct = container.querySelector('#txtBatteryPct');
    const batteryFill = container.querySelector('#batteryFill');

    if (txtVolts) txtVolts.textContent = Number.isFinite(telemetry.batteryVoltage) ? Formatters.voltage(telemetry.batteryVoltage) : 'Chưa đo';
    if (txtPct) txtPct.textContent = Number.isFinite(telemetry.batteryPercent) ? `(${telemetry.batteryPercent}%)` : '';
    if (batteryFill) {
      const fillW = Number.isFinite(telemetry.batteryPercent) ? Math.max(1, (telemetry.batteryPercent / 100) * 14) : 0;
      batteryFill.setAttribute('width', fillW.toFixed(1));
    }
  });

  store.subscribe('connection', (conn) => {
    const dotWifi = container.querySelector('#dotWifi');
    const dotCan = container.querySelector('#dotCan');
    const dotStm32 = container.querySelector('#dotStm32');
    const canPill = container.querySelector('#canStatusPill');
    const stmPill = container.querySelector('#stmStatusPill');

    if (dotWifi) dotWifi.className = `status-indicator-dot ${conn.esp32Wifi === 'ONLINE' ? 'online' : 'error'}`;
    if (dotCan) dotCan.className = `status-indicator-dot ${conn.canBus === 'ONLINE' ? 'online' : 'error'}`;
    if (dotStm32) dotStm32.className = `status-indicator-dot ${conn.stm32 === 'ONLINE' ? 'online' : 'error'}`;
    if (canPill) canPill.title = `CAN LINK ${conn.canBus || 'UNKNOWN'}; independent of STM32 fault flags`;
    if (stmPill) stmPill.title = `STM32 TELEMETRY ${conn.stm32 || 'UNKNOWN'}; SAFETY ${conn.safetyStatus || 'UNKNOWN'}; MOTION ${conn.motionReadiness || 'NOT READY'}${conn.motionReadinessReason ? `: ${conn.motionReadinessReason}` : ''}`;
  });
}

