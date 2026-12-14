/**
 * Speedometer & Telemetry Gauge Component
 * SVG Arc Speedometer with dynamic stroke-dashoffset animation.
 */

import { store } from '../state/store.js';
import { wsAdapter } from '../services/websocket-adapter.js';
import { coalesceVisual } from '../utils/visual-coalesce.js';
import { Formatters } from '../utils/formatters.js';

export function initSpeedometerGauge(container) {
  let displayUnit = 'm/s'; // 'm/s' or 'km/h'

  container.innerHTML = `
    <div class="cockpit-card area-telemetry">
      <div class="card-header">
        <span class="card-title">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <circle cx="12" cy="12" r="10"/>
            <polyline points="12 6 12 12 16 14"/>
          </svg>
          TELEMETRY & VẬN TỐC
        </span>
        <button id="btnUnitToggle" class="card-badge btn-secondary" style="cursor:pointer;" title="Đổi đơn vị hiển thị">
          ĐƠN VỊ: <span id="txtUnitBadge">M/S</span>
        </button>
      </div>

      <div class="speedometer-container">
        <svg class="gauge-svg" viewBox="0 0 240 200">
          <defs>
            <linearGradient id="speedCyanGrad" x1="0%" y1="0%" x2="100%" y2="0%">
              <stop offset="0%" stop-color="#00E5C9" />
              <stop offset="70%" stop-color="#00F0FF" />
              <stop offset="100%" stop-color="#FFB300" />
            </linearGradient>
          </defs>

          <!-- Gauge Background Arc (240 deg sweep) -->
          <path class="gauge-bg-arc"
            d="M 40 170 A 90 90 0 1 1 200 170" />

          <!-- Gauge Dynamic Fill Arc -->
          <path id="gaugeFillArc" class="gauge-fill-arc"
            d="M 40 170 A 90 90 0 1 1 200 170" />

          <!-- Tick Marks -->
          <g stroke="#273754" stroke-width="2">
            <line x1="40" y1="170" x2="48" y2="164" />
            <line x1="60" y1="100" x2="68" y2="102" />
            <line x1="120" y1="70" x2="120" y2="80" />
            <line x1="180" y1="100" x2="172" y2="102" />
            <line x1="200" y1="170" x2="192" y2="164" />
          </g>
        </svg>

        <div class="gauge-center-text">
          <span id="txtSpeedVal" class="gauge-speed-val tabular-nums">0.00</span>
          <span id="txtSpeedUnit" class="gauge-speed-unit">M/S</span>
        </div>
      </div>

      <div id="txtCtrlMode" class="telemetry-cell-label" style="text-align:center"></div>

      <!-- Telemetry Sub-Cells -->
      <div class="telemetry-row">
        <div class="telemetry-cell">
          <div class="telemetry-cell-label">MOTOR RPM</div>
          <div id="txtMotorRpm" class="telemetry-cell-value tabular-nums">0</div>
        </div>
        <div class="telemetry-cell">
          <div class="telemetry-cell-label">QUÃNG ĐƯỜNG</div>
          <div id="txtTotalDist" class="telemetry-cell-value tabular-nums">0.00 m</div>
        </div>
        <div class="telemetry-cell">
          <div class="telemetry-cell-label">ENCODER TICK</div>
          <div id="txtEncoderTicks" class="telemetry-cell-value tabular-nums">0</div>
        </div>
      </div>
    </div>
  `;

  const txtSpeedVal = container.querySelector('#txtSpeedVal');
  const txtSpeedUnit = container.querySelector('#txtSpeedUnit');
  const txtUnitBadge = container.querySelector('#txtUnitBadge');
  const btnUnitToggle = container.querySelector('#btnUnitToggle');
  const gaugeFillArc = container.querySelector('#gaugeFillArc');
  const txtCtrlMode = container.querySelector('#txtCtrlMode');
  const txtMotorRpm = container.querySelector('#txtMotorRpm');
  const txtTotalDist = container.querySelector('#txtTotalDist');
  const txtEncoderTicks = container.querySelector('#txtEncoderTicks');

  // Arc length is ~377 for 240 deg arc
  const ARC_LENGTH = 377;
  gaugeFillArc.style.strokeDasharray = ARC_LENGTH;
  gaugeFillArc.style.strokeDashoffset = ARC_LENGTH;

  btnUnitToggle.addEventListener('click', () => {
    displayUnit = (displayUnit === 'm/s') ? 'km/h' : 'm/s';
    txtUnitBadge.textContent = displayUnit.toUpperCase();
    txtSpeedUnit.textContent = displayUnit.toUpperCase();
    updateDisplay(store.getState().telemetry);
  });

  function updateDisplay(telemetry) {
    if (!store.getState().isDemoMode && !telemetry.fresh) {
      txtSpeedVal.textContent = txtMotorRpm.textContent = txtTotalDist.textContent = txtEncoderTicks.textContent = '—';
      gaugeFillArc.style.strokeDashoffset = ARC_LENGTH; return;
    }
    const speed = (displayUnit === 'km/h') ? telemetry.speedKmh : telemetry.speedMps;
    txtSpeedVal.textContent = (displayUnit === 'km/h') ? speed.toFixed(1) : speed.toFixed(2);

    // Speed ratio based on max speed (~0.6 m/s or 2.2 km/h)
    const maxVal = (displayUnit === 'km/h') ? 2.2 : 0.6;
    const ratio = Math.min(1.0, Math.max(0.0, speed / maxVal));
    const offset = ARC_LENGTH - (ratio * ARC_LENGTH);
    gaugeFillArc.style.strokeDashoffset = offset;

    // Keep actual measured encoder velocity & applied motor duty strictly separate from configured/estimated targets.
    const state = store.getState(), session = wsAdapter.voiceDrive;
    const dist = wsAdapter.activeDistanceMission;
    const vel = session?.speedMode === 'VELOCITY' || dist?.mode === 'VELOCITY' || telemetry.velocityState === 'RUNNING';
    const mode = vel ? (session?.engineering ? 'VELOCITY (encoder danh định)' : 'VELOCITY') : 'PWM';
    const fmtMps = n => Number.isFinite(n) ? `${n.toFixed(2)} m/s` : '—';
    const cfgMode = state.controls.configuredSpeedMode === 'VELOCITY' ? 'PI' : 'PWM';
    const cfgLabel = cfgMode === 'PI'
      ? `cấu hình PI ${fmtMps(state.controls.targetVelocityMps)}`
      : `cấu hình PWM ${state.controls.throttlePercent}%`;
    const activeTarget = vel && session?.speedMode === 'VELOCITY'
      ? ` · yêu cầu ${fmtMps(session.targetCmps / 100)}`
      : dist?.mode === 'VELOCITY' && Number.isFinite(dist.speedMms)
        ? ` · yêu cầu ${fmtMps(dist.speedMms / 1000)}`
        : '';
    txtCtrlMode.textContent = `${mode}${activeTarget} · ${cfgLabel} · encoder đo ${fmtMps(telemetry.speedMps)} · PWM thực ${telemetry.activeDuty ?? '—'}%`;
    txtMotorRpm.textContent = Formatters.rpm(telemetry.rpm);
    txtTotalDist.textContent = Formatters.distance(telemetry.distanceM);
    txtEncoderTicks.textContent = Number.isFinite(telemetry.encoderTicks) ? telemetry.encoderTicks.toLocaleString() : '—';
  }

  const paintTelemetry = coalesceVisual(() => updateDisplay(store.getState().telemetry));
  store.subscribe('telemetry', paintTelemetry);
  store.subscribe('voice', paintTelemetry);
  store.subscribe('controls', paintTelemetry);
}

