/**
 * Application Bootstrap & Module Orchestration (Round 2 Refined)
 * Smart Car Control System - Automotive Cockpit Dashboard
 */

import { store } from './state/store.js';
import { mockTelemetry } from './services/mock-telemetry.js';
import { wsAdapter } from './services/websocket-adapter.js';

import { initHeaderBar } from './components/header-bar.js';
import { initSpeedometerGauge } from './components/speedometer-gauge.js';
import { initCarChassisView } from './components/car-chassis-view.js';
import { initSteeringSlider } from './components/steering-slider.js';
import { initManualDrivePad } from './components/manual-drive-pad.js';
import { initVoiceAssistantWidget } from './components/voice-assistant-widget.js';
import { initSafetyEstopPanel } from './components/safety-estop-panel.js';
import { initSystemLogger } from './components/system-logger.js';

document.addEventListener('DOMContentLoaded', () => {
  console.log('🚀 Khởi tạo Smart Car Control System Web Dashboard...');

  // 1. Mount Header
  const headerContainer = document.getElementById('mountHeader');
  if (headerContainer) initHeaderBar(headerContainer);

  // 2. Mount Gauges & Car View
  const telemetryContainer = document.getElementById('mountTelemetry');
  if (telemetryContainer) initSpeedometerGauge(telemetryContainer);

  const carViewContainer = document.getElementById('mountCarView');
  if (carViewContainer) initCarChassisView(carViewContainer);

  // 3. Mount Steering & Drive
  const steeringContainer = document.getElementById('mountSteering');
  if (steeringContainer) initSteeringSlider(steeringContainer);

  const manualPadContainer = document.getElementById('mountManualPad');
  if (manualPadContainer) initManualDrivePad(manualPadContainer);

  // 4. Mount Safety
  const safetyContainer = document.getElementById('mountSafety');
  if (safetyContainer) initSafetyEstopPanel(safetyContainer);

  // 5. Mount Voice
  const voiceContainer = document.getElementById('mountVoice');
  if (voiceContainer) initVoiceAssistantWidget(voiceContainer);

  // 6. Mount Logs
  const logsContainer = document.getElementById('mountLogs');
  if (logsContainer) initSystemLogger(logsContainer);

  // 7. Responsive Mobile Tab Switcher (< 992px)
  const tabButtons = document.querySelectorAll('.mobile-tab-btn');
  const colLeft = document.getElementById('colLeft');
  const colCenter = document.getElementById('colCenter');
  const colRight = document.getElementById('colRight');

  function updateMobileTab(targetTab) {
    const cockpitGrid = document.querySelector('.cockpit-grid');
    if (cockpitGrid) cockpitGrid.dataset.mobileTab = targetTab;
    if (window.innerWidth >= 992) {
      // Desktop: restore standard 3-column layout
      if (colLeft) {
        colLeft.style.display = 'flex';
        colLeft.classList.remove('mobile-hero-row');
      }
      if (colCenter) colCenter.style.display = 'flex';
      if (colRight) {
        colRight.style.display = 'flex';
        const v = document.getElementById('mountVoice');
        const l = document.getElementById('mountLogs');
        if (v) v.style.display = 'block';
        if (l) l.style.display = 'block';
      }
      document.getElementById('mountSteering')?.style.setProperty('display', 'block');
      document.getElementById('mountManualPad')?.style.setProperty('display', 'block');
      document.getElementById('mountSafety')?.style.setProperty('display', 'block');
      return;
    }

    tabButtons.forEach(btn => {
      btn.classList.toggle('active', btn.dataset.tab === targetTab);
    });

    if (targetTab === 'tabControls') {
      // Show compact telemetry + chassis and full driving controls & E-stop!
      if (colLeft) {
        colLeft.style.display = 'grid';
        colLeft.classList.add('mobile-hero-row');
      }
      if (colCenter) colCenter.style.display = 'flex';
      if (colRight) colRight.style.display = 'none';
    } else if (targetTab === 'tabMissions') {
      // Show Voice Assistant
      if (colLeft) colLeft.style.display = 'none';
      if (colCenter) colCenter.style.display = 'flex';
      document.getElementById('mountSteering')?.style.setProperty('display', 'none');
      document.getElementById('mountManualPad')?.style.setProperty('display', 'none');
      document.getElementById('mountSafety')?.style.setProperty('display', 'block');
      if (colRight) {
        colRight.style.display = 'flex';
        const v = document.getElementById('mountVoice');
        const l = document.getElementById('mountLogs');
        if (v) v.style.display = 'block';
        if (l) l.style.display = 'none';
      }
    } else if (targetTab === 'tabDiagnostics') {
      // Show System Logs
      if (colLeft) colLeft.style.display = 'none';
      if (colCenter) colCenter.style.display = 'flex';
      document.getElementById('mountSteering')?.style.setProperty('display', 'none');
      document.getElementById('mountManualPad')?.style.setProperty('display', 'none');
      document.getElementById('mountSafety')?.style.setProperty('display', 'block');
      if (colRight) {
        colRight.style.display = 'flex';
        const v = document.getElementById('mountVoice');
        const l = document.getElementById('mountLogs');
        if (v) v.style.display = 'none';
        if (l) l.style.display = 'block';
      }
    }
    if (targetTab === 'tabControls') {
      document.getElementById('mountSteering')?.style.setProperty('display', 'block');
      document.getElementById('mountManualPad')?.style.setProperty('display', 'block');
      document.getElementById('mountSafety')?.style.setProperty('display', 'block');
    }
  }

  tabButtons.forEach(btn => {
    btn.addEventListener('click', () => updateMobileTab(btn.dataset.tab));
  });

  window.addEventListener('resize', () => {
    const activeBtn = document.querySelector('.mobile-tab-btn.active');
    updateMobileTab(activeBtn ? activeBtn.dataset.tab : 'tabControls');
  });

  // Initial call
  const initialActive = document.querySelector('.mobile-tab-btn.active');
  updateMobileTab(initialActive ? initialActive.dataset.tab : 'tabControls');

  window.addEventListener('pagehide', (event) => {
    if (!store.getState().isDemoMode) {
      wsAdapter.cancelControl(true, 'pagehide');
    }
  });

  // 8. Mode Switch Handling — registered FIRST so the subscriber is live before the
  // auto-detect below fires isDemoMode=false.
  store.subscribe('isDemoMode', (isDemo) => {
    if (isDemo) {
      wsAdapter.disconnect();
      store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false });
      mockTelemetry.start();
    } else {
      mockTelemetry.stop();
      store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false });
      store.update('distanceMission', { isActive: false });
      wsAdapter.connect();
    }
  });

  // 8b. Auto-detect hardware mode: if loaded from the ESP32 AP, switch to HARDWARE REAL
  // immediately. The subscriber above is already live at this point.
  if (location.hostname === '192.168.4.1') {
    store.update('isDemoMode', false); // subscriber runs synchronously → wsAdapter.connect() called
    store.addLog('WARN', 'SYS', 'HARDWARE REAL: nguồn gốc 192.168.4.1 — kết nối ESP32 WebSocket tự động.');
  } else {
    mockTelemetry.start();
  }

  store.addLog('INFO', 'SYS', 'HỆ THỐNG ĐÃ SẴN SÀNG Ở CHẾ ĐỘ DEMO MÔ PHỎNG.');
});
