/**
 * 2D Top-View Car Chassis & Steering Visualization Component
 * Clean vector SVG representation with dynamically pivoting front steering wheels.
 */

import { store } from '../state/store.js';
import { coalesceVisual } from '../utils/visual-coalesce.js';
import { Formatters } from '../utils/formatters.js';

export function initCarChassisView(container) {
  container.innerHTML = `
    <div class="cockpit-card area-steering">
      <div class="card-header">
        <span class="card-title">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <path d="M12 2a10 10 0 1 0 10 10A10 10 0 0 0 12 2zm0 18a8 8 0 1 1 8-8 8 8 0 0 1-8 8z"/>
            <path d="M12 6v6l4 2"/>
          </svg>
          MÔ HÌNH XE & BÁNH LÁI (TOP VIEW)
        </span>
        <span id="badgeSteerDirection" class="card-badge badge-demo">THẲNG</span>
      </div>

      <div class="car-view-container">
        <svg class="car-svg" viewBox="0 0 200 300">
          <defs>
            <!-- Chassis Gradient -->
            <linearGradient id="chassisGrad" x1="0%" y1="0%" x2="100%" y2="100%">
              <stop offset="0%" stop-color="#182236" />
              <stop offset="100%" stop-color="#0E1422" />
            </linearGradient>

            <!-- Wheel Gradient -->
            <linearGradient id="tireGrad" x1="0%" y1="0%" x2="100%" y2="0%">
              <stop offset="0%" stop-color="#2D3A52" />
              <stop offset="50%" stop-color="#141B2B" />
              <stop offset="100%" stop-color="#2D3A52" />
            </linearGradient>
          </defs>

          <!-- Center Reference Axis -->
          <line x1="100" y1="20" x2="100" y2="280" stroke="#1B263B" stroke-width="1" stroke-dasharray="4,4" />

          <!-- Rear Wheel Axle -->
          <rect x="35" y="215" width="130" height="6" rx="3" fill="#24334D" />

          <!-- Rear Left Wheel (Drive Wheel, 65mm diameter prop) -->
          <rect x="25" y="195" width="22" height="46" rx="4" fill="url(#tireGrad)" stroke="#384D74" stroke-width="1.5" />
          
          <!-- Rear Right Wheel (Drive Wheel) -->
          <rect x="153" y="195" width="22" height="46" rx="4" fill="url(#tireGrad)" stroke="#384D74" stroke-width="1.5" />

          <!-- Belt Drive & Pulley Schematic (16T to 20T) -->
          <ellipse cx="100" cy="218" rx="12" ry="7" fill="#1B263B" stroke="#00F0FF" stroke-width="1" />

          <!-- Aerodynamic Car Body Shell -->
          <path d="M 60 70 
                   C 60 38, 78 28, 100 28 
                   C 122 28, 140 38, 140 70 
                   L 144 190 
                   C 144 240, 126 260, 100 260 
                   C 74 260, 56 240, 56 190 
                   Z" 
                fill="url(#chassisGrad)" 
                stroke="#273754" 
                stroke-width="2" />

          <!-- Windshield & Cockpit Silhouette -->
          <path d="M 68 90 Q 100 80 132 90 L 128 140 Q 100 134 72 140 Z" 
                fill="#07090E" 
                stroke="#1B263B" 
                stroke-width="1" />

          <!-- Microcontroller Boards Placement Indicator -->
          <rect x="80" y="152" width="40" height="24" rx="2" fill="#141B2D" stroke="#00F0FF" stroke-width="1" />
          <text x="100" y="167" fill="#00F0FF" font-size="8" font-family="monospace" text-anchor="middle">STM32</text>

          <rect x="84" y="184" width="32" height="20" rx="2" fill="#141B2D" stroke="#00E676" stroke-width="1" />
          <text x="100" y="197" fill="#00E676" font-size="7" font-family="monospace" text-anchor="middle">ESP32</text>

          <!-- Front Axle Tie-Rod -->
          <rect x="35" y="72" width="130" height="4" rx="2" fill="#24334D" />

          <!-- FRONT LEFT STEERING WHEEL (Pivots around center (cx=36, cy=74)) -->
          <g id="frontLeftWheelGroup" transform="rotate(0, 36, 74)">
            <rect x="25" y="51" width="22" height="46" rx="4" fill="url(#tireGrad)" stroke="#00F0FF" stroke-width="1.5" />
            <!-- Wheel Center Pivot Dot -->
            <circle cx="36" cy="74" r="3" fill="#00F0FF" />
            <line x1="36" y1="51" x2="36" y2="97" stroke="#00F0FF" stroke-width="1" stroke-dasharray="2,2" />
          </g>

          <!-- FRONT RIGHT STEERING WHEEL (Pivots around center (cx=164, cy=74)) -->
          <g id="frontRightWheelGroup" transform="rotate(0, 164, 74)">
            <rect x="153" y="51" width="22" height="46" rx="4" fill="url(#tireGrad)" stroke="#00F0FF" stroke-width="1.5" />
            <!-- Wheel Center Pivot Dot -->
            <circle cx="164" cy="74" r="3" fill="#00F0FF" />
            <line x1="164" y1="51" x2="164" y2="97" stroke="#00F0FF" stroke-width="1" stroke-dasharray="2,2" />
          </g>

          <!-- Ackerman Dynamic Steering Angle Line -->
          <line id="steeringVectorLine" x1="100" y1="74" x2="100" y2="35" stroke="#00F0FF" stroke-width="2" stroke-linecap="round" />
        </svg>

        <div class="steering-angle-overlay">
          <span>GÓC LÁI LỆNH:</span>
          <span id="txtOverlayAngle" class="tabular-nums" style="color:var(--accent-cyan); font-weight:700;">0.0°</span>
        </div>
      </div>
    </div>
  `;

  const frontLeftWheel = container.querySelector('#frontLeftWheelGroup');
  const frontRightWheel = container.querySelector('#frontRightWheelGroup');
  const steeringVectorLine = container.querySelector('#steeringVectorLine');
  const txtOverlayAngle = container.querySelector('#txtOverlayAngle');
  const badgeSteerDirection = container.querySelector('#badgeSteerDirection');

  function renderAngle() {
    const state = store.getState();
    const angle = state.isDemoMode ? state.controls.steeringAngleDeg : state.telemetry.steeringCommandDeg;
    if (!Number.isFinite(angle)) { txtOverlayAngle.textContent = '—'; badgeSteerDirection.textContent = 'STALE'; return; }

    // Rotate front wheels around their physical kingpin centers
    frontLeftWheel.setAttribute('transform', `rotate(${angle}, 36, 74)`);
    frontRightWheel.setAttribute('transform', `rotate(${angle}, 164, 74)`);

    // Dynamic steering vector indicator
    const rad = (angle - 90) * (Math.PI / 180);
    const lineLen = 42;
    const endX = 100 + lineLen * Math.cos(rad);
    const endY = 74 + lineLen * Math.sin(rad);
    steeringVectorLine.setAttribute('x2', endX.toFixed(1));
    steeringVectorLine.setAttribute('y2', endY.toFixed(1));

    txtOverlayAngle.textContent = Formatters.angle(angle);

    if (Math.abs(angle) < 1.0) {
      badgeSteerDirection.textContent = 'THẲNG';
      badgeSteerDirection.className = 'card-badge badge-demo';
    } else if (angle < 0) {
      badgeSteerDirection.textContent = `TRÁI ${Math.abs(angle).toFixed(0)}°`;
      badgeSteerDirection.className = 'card-badge badge-connected';
    } else {
      badgeSteerDirection.textContent = `PHẢI ${angle.toFixed(0)}°`;
      badgeSteerDirection.className = 'card-badge badge-connected';
    }
  }
  const paintAngle = coalesceVisual(() => renderAngle(store.getState().controls));
  store.subscribe('controls', paintAngle);
  store.subscribe('telemetry', paintAngle);
}

