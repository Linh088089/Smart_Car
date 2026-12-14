/**
 * Steering Controller & Virtual Angle Slider Component
 * Provides precise steering angle control with safety clamping and auto-centering.
 */

import { store } from '../state/store.js';
import { CommandValidator } from '../utils/command-validator.js';
import { Formatters } from '../utils/formatters.js';
import { wsAdapter } from '../services/websocket-adapter.js';

export function initSteeringSlider(container) {
  container.innerHTML = `
    <div class="cockpit-card area-steering-ctrl">
      <div class="card-header">
        <span class="card-title">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <circle cx="12" cy="12" r="10"/>
            <path d="M12 2a14.5 14.5 0 0 0 0 20 14.5 14.5 0 0 0 0-20"/>
            <path d="M2 12h20"/>
          </svg>
          ĐIỀU KHIỂN BÁNH LÁI SERVO
        </span>
        <button id="btnCenterSteer" class="btn btn-secondary" style="padding: 2px 10px; font-size: 11px;">
          TRẢ VỀ TÂM (0°)
        </button>
      </div>

      <div class="cockpit-slider-container">
        <div class="slider-label-row">
          <span>TRÁI (-35°)</span>
          <span id="txtCurrentAngleBadge" class="slider-val-badge">0.0°</span>
          <span>PHẢI (+35°)</span>
        </div>

        <input type="range" id="steeringRange" class="cockpit-slider"
          min="-35" max="35" step="0.5" value="0" />

        <!-- Quick Angle Preset Buttons -->
        <div style="display:flex; justify-content:space-between; gap:6px; margin-top:8px;">
          <button class="btn btn-secondary btn-preset-angle" data-angle="-30" style="flex:1; padding:4px; font-size:11px;">-30° TRÁI</button>
          <button class="btn btn-secondary btn-preset-angle" data-angle="-15" style="flex:1; padding:4px; font-size:11px;">-15°</button>
          <button class="btn btn-secondary btn-preset-angle" data-angle="0" style="flex:1; padding:4px; font-size:11px;">0° TÂM</button>
          <button class="btn btn-secondary btn-preset-angle" data-angle="15" style="flex:1; padding:4px; font-size:11px;">+15°</button>
          <button class="btn btn-secondary btn-preset-angle" data-angle="30" style="flex:1; padding:4px; font-size:11px;">+30° PHẢI</button>
        </div>
      </div>
    </div>
  `;

  const steeringRange = container.querySelector('#steeringRange');
  const txtCurrentAngleBadge = container.querySelector('#txtCurrentAngleBadge');
  const btnCenterSteer = container.querySelector('#btnCenterSteer');
  const presetButtons = container.querySelectorAll('.btn-preset-angle');

  function setSteering(angle) {
    if (wsAdapter.overrideVoiceDrive()) {
      steeringRange.value = store.getState().controls.steeringAngleDeg;
      return false;
    }
    const clamped = CommandValidator.clampSteeringAngle(angle);
    steeringRange.value = clamped;
    txtCurrentAngleBadge.textContent = Formatters.angle(clamped);
    store.update('controls', { steeringAngleDeg: clamped });
    return true;
  }

  steeringRange.addEventListener('input', (e) => {
    setSteering(e.target.value);
  });

  btnCenterSteer.addEventListener('click', () => {
    if (!setSteering(0)) return;
    store.addLog('INFO', 'DRIVE', 'TRẢ BÁNH LÁI VỀ VỊ TRÍ TRUNG TÂM (0°)');
  });

  presetButtons.forEach(btn => {
    btn.addEventListener('click', () => {
      const angle = parseFloat(btn.dataset.angle);
      if (!setSteering(angle)) return;
      store.addLog('INFO', 'DRIVE', `ĐẶT GÓC LÁI NHANH: ${Formatters.angle(angle)}`);
    });
  });

  store.subscribe('controls', (controls) => {
    if (parseFloat(steeringRange.value) !== controls.steeringAngleDeg) {
      steeringRange.value = controls.steeringAngleDeg;
      txtCurrentAngleBadge.textContent = Formatters.angle(controls.steeringAngleDeg);
    }
  });
}

