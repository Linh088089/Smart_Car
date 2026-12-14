/**
 * Manual Drive Pad Component (Automotive D-Pad)
 * Ergonomic directional touch pad with pointer events & keyboard controls.
 */

import { wsAdapter } from '../services/websocket-adapter.js';
import { store } from '../state/store.js';
import { CommandValidator } from '../utils/command-validator.js';
import { CONTROL_DIAGNOSTIC_REASON } from '../services/control-diagnostics.js';
import {
  pwmToVelocity,
  velocityToPwm,
  clampSliderVelocityMps,
  clampSliderPwmPct,
  resolvePhysicalDirection,
  PI_DUTY_CEILING_PCT
} from '../services/speed-lut.js';

export function initManualDrivePad(container) {
  container.innerHTML = `
    <div class="cockpit-card area-manual">
      <div class="card-header">
        <span class="card-title">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <polygon points="12 2 19 21 12 17 5 21 12 2"/>
          </svg>
          ĐIỀU KHIỂN THỦ CÔNG (D-PAD)
        </span>
        <span id="badgeCurrentCmd" class="card-badge badge-demo">LỆNH: DỪNG</span>
      </div>

      <div class="dpad-container">
        <!-- 3x3 D-Pad Grid -->
        <div class="dpad-grid">
          <!-- Row 1: Top Left Empty, FORWARD, Top Right Empty -->
          <div></div>
          <button id="btnFwd" class="dpad-btn" data-cmd="FORWARD" title="Nhấn giữ để tiến (Phím W hoặc Mũi tên Lên)">
            <svg viewBox="0 0 24 24"><path d="M12 4l-8 8h5v8h6v-8h5z"/></svg>
            <span>TIẾN</span>
          </button>
          <div></div>

          <!-- Row 2: LEFT, STOP/BRAKE, RIGHT -->
          <button id="btnLeft" class="dpad-btn" data-cmd="LEFT" title="Bẻ lái trái (Phím A hoặc Mũi tên Trái)">
            <svg viewBox="0 0 24 24"><path d="M4 12l8-8v5h8v6h-8v5z"/></svg>
            <span>TRÁI</span>
          </button>

          <button id="btnStop" class="dpad-btn btn-stop" data-cmd="STOP" title="Phanh / Dừng xe (Phím Space)">
            <svg viewBox="0 0 24 24"><rect x="6" y="6" width="12" height="12" rx="2"/></svg>
            <span>D?NG</span>
          </button>

          <button id="btnRight" class="dpad-btn" data-cmd="RIGHT" title="Bẻ lái phải (Phím D hoặc Mũi tên Phải)">
            <svg viewBox="0 0 24 24"><path d="M20 12l-8-8v5H4v6h8v5z"/></svg>
            <span>PHẢI</span>
          </button>

          <!-- Row 3: Bottom Left Empty, REVERSE, Bottom Right Empty -->
          <div></div>
          <button id="btnRev" class="dpad-btn" data-cmd="REVERSE" title="Nhấn giữ để lùi (Phím S hoặc Mũi tên Xuống)">
            <svg viewBox="0 0 24 24"><path d="M12 20l8-8h-5V4H9v8H4z"/></svg>
            <span>LÙI</span>
          </button>
          <div></div>
        </div>

        <!-- Throttle Slider -->
        <div class="cockpit-slider-container" style="width:100%; margin-top:8px;">
          <div class="slider-label-row">
            <span>GIỚI HẠN TỐC ĐỘ (PWM)</span>
            <span id="txtThrottleBadge" class="slider-val-badge">40%</span>
          </div>
          <input type="range" id="throttleRange" class="cockpit-slider"
            min="10" max="100" step="1" value="40" />
        </div>

        <!-- Synchronized Velocity Slider (V6.4.3) -->
        <div class="cockpit-slider-container" style="width:100%; margin-top:8px;">
          <div class="slider-label-row">
            <span>Giới hạn tốc độ (m/s)</span>
            <span id="txtVelocityBadge" class="slider-val-badge">0.35 m/s</span>
          </div>
          <input type="range" id="velocityRange" class="cockpit-slider"
            min="0.07" max="0.90" step="0.01" value="0.35" />
          <div id="txtSpeedSyncStatus" style="font-size:11px; color:var(--text-secondary,#9aa6b2); margin-top:4px; line-height:1.35;">
            Chế độ: PWM (40%) · Ước lượng (tham chiếu tiến): ~0.35 m/s
          </div>
        </div>
      </div>
    </div>
  `;

  const badgeCurrentCmd = container.querySelector('#badgeCurrentCmd');
  const throttleRange = container.querySelector('#throttleRange');
  const txtThrottleBadge = container.querySelector('#txtThrottleBadge');
  const velocityRange = container.querySelector('#velocityRange');
  const txtVelocityBadge = container.querySelector('#txtVelocityBadge');
  const txtSpeedSyncStatus = container.querySelector('#txtSpeedSyncStatus');
  const dpadButtons = container.querySelectorAll('.dpad-btn');
  let isSyncingSliders = false;
  const pressedKeys = new Set();
  const activePointers = new Map();
  const activeTouchPointers = new Set();
  let oppositeDirectionConflict = false;

  function pressedDriveCommands() {
    const commands = [...activePointers.values()].filter(cmd => cmd === 'FORWARD' || cmd === 'REVERSE');
    for (const code of pressedKeys) {
      if (code === 'KeyW' || code === 'ArrowUp') commands.push('FORWARD');
      if (code === 'KeyS' || code === 'ArrowDown') commands.push('REVERSE');
    }
    return commands;
  }

  function startDirectionInput(cmd) {
    if (wsAdapter.overrideVoiceDrive()) return;
    if (!store.getState().isDemoMode && store.getState().commandMode !== 'MANUAL') return;
    const directions = new Set(pressedDriveCommands());
    if (directions.has('FORWARD') && directions.has('REVERSE')) {
      oppositeDirectionConflict = true;
      if (wsAdapter.holdActive) wsAdapter.stop();
      store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false });
      badgeCurrentCmd.textContent = 'LỆNH: DỪNG — XUNG ĐỘT HƯỚNG';
      return;
    }
    if (!oppositeDirectionConflict) sendCommand(cmd, true);
  }

  function endDirectionInput(cmd) {
    const remaining = pressedDriveCommands();
    if (oppositeDirectionConflict) {
      if (remaining.length === 0) oppositeDirectionConflict = false;
      return; // Conflict requires every direction input to be released before a new press.
    }
    if (remaining.includes(cmd)) return;
    if (wsAdapter.holdActive) wsAdapter.stop();
  }

  function clearLocalInputs() {
    pressedKeys.clear();
    activePointers.clear();
    activeTouchPointers.clear();
    oppositeDirectionConflict = false;
    dpadButtons.forEach(button => button.classList.remove('pressed'));
  }

  function formatSyncStatus(controls) {
    const state = store.getState();
    const mode = controls.configuredSpeedMode === 'VELOCITY' ? 'VELOCITY' : 'PWM';
    const physDir = resolvePhysicalDirection(state, wsAdapter);
    const dirLabel = physDir === 'REVERSE' ? 'lùi' : physDir === 'FORWARD' ? 'tiến' : 'tham chiếu tiến';
    const pending = wsAdapter.pendingDistanceSpeedUpdate;
    const pendingTag = pending
      ? ` · Đang chờ STM32 xác nhận (${pending.mode === 'PWM' ? `${pending.dutyPct}%` : `${(pending.speedMms / 1000).toFixed(2)} m/s`})`
      : '';
    if (mode === 'PWM') {
      const est = pwmToVelocity(controls.throttlePercent, physDir);
      const estText = est.deadZone
        ? '0.00 m/s (vùng chết lùi 10–20%: không quay)'
        : `~${est.velocityMps.toFixed(2)} m/s${est.sliderClamped ? ' (ngoài dải thanh trượt PI)' : ''}`;
      return `Chế độ chọn: PWM (${controls.throttlePercent}%) · Ước lượng (${dirLabel}): ${estText}${pendingTag}`;
    }
    const vTarget = clampSliderVelocityMps(controls.targetVelocityMps);
    const inv = velocityToPwm(vTarget, physDir);
    const warn = inv.piSaturationRisk
      ? ` · Cảnh báo: vượt trần PI ${PI_DUTY_CEILING_PCT}% (tối đa ~${inv.piCeilingMps.toFixed(2)} m/s ${dirLabel})`
      : inv.belowMeasuredMin && physDir === 'REVERSE'
        ? ' · Dưới mốc đo lùi 30% (PI tự bù vùng chết)'
        : '';
    return `Chế độ chọn: PI VELOCITY (${vTarget.toFixed(2)} m/s) · PWM ước lượng (${dirLabel}): ~${inv.pwmPct}%${warn}${pendingTag}`;
  }

  // Render from the authoritative target. Programmatic sync never triggers recursive input events.
  function paintSpeedControls(controls = store.getState().controls) {
    isSyncingSliders = true;
    try {
      const pwmVal = clampSliderPwmPct(controls.throttlePercent);
      const pwmStr = String(pwmVal);
      if (throttleRange.value !== pwmStr) throttleRange.value = pwmStr;
      const pwmBadge = controls.configuredSpeedMode === 'VELOCITY' ? `~${pwmStr}%` : `${pwmStr}%`;
      if (txtThrottleBadge.textContent !== pwmBadge) txtThrottleBadge.textContent = pwmBadge;

      const velVal = clampSliderVelocityMps(controls.targetVelocityMps);
      const velStr = velVal.toFixed(2);
      if (velocityRange && velocityRange.value !== velStr) velocityRange.value = velStr;
      if (txtVelocityBadge) {
        const physDir = resolvePhysicalDirection(store.getState(), wsAdapter);
        const est = controls.configuredSpeedMode === 'PWM' ? pwmToVelocity(pwmVal, physDir) : null;
        const velBadge = controls.configuredSpeedMode === 'PWM'
          ? (est.deadZone ? '0.00 m/s' : `~${est.velocityMps.toFixed(2)} m/s`)
          : `${velStr} m/s`;
        if (txtVelocityBadge.textContent !== velBadge) txtVelocityBadge.textContent = velBadge;
      }
      if (txtSpeedSyncStatus) {
        const msg = formatSyncStatus(controls);
        if (txtSpeedSyncStatus.textContent !== msg) txtSpeedSyncStatus.textContent = msg;
      }
    } finally {
      isSyncingSliders = false;
    }
  }

  // Recompute equivalent display when direction changes without mutating the authoritative configured target.
  let lastPhysDir = resolvePhysicalDirection(store.getState(), wsAdapter);
  function refreshEquivalentOnDirectionChange() {
    const state = store.getState();
    const physDir = resolvePhysicalDirection(state, wsAdapter);
    if (physDir === lastPhysDir) {
      paintSpeedControls(state.controls);
      return;
    }
    lastPhysDir = physDir;
    const c = state.controls;
    if (c.configuredSpeedMode === 'VELOCITY') {
      const inv = velocityToPwm(c.targetVelocityMps, physDir);
      store.update('controls', {
        throttlePercent: inv.pwmPct,
        estimatedPwmPct: inv.rawPwmPct,
        speedEstimateDir: physDir,
        speedSyncWarning: inv.piSaturationRisk ? `PI_CEILING_${PI_DUTY_CEILING_PCT}` : ''
      });
    } else {
      const est = pwmToVelocity(c.throttlePercent, physDir);
      store.update('controls', {
        targetVelocityMps: est.sliderVelocityMps,
        estimatedVelocityMps: est.velocityMps,
        speedEstimateDir: physDir,
        speedSyncWarning: est.deadZone ? 'REVERSE_DEAD_ZONE' : ''
      });
    }
  }

  paintSpeedControls(store.getState().controls);
  store.subscribe('controls', paintSpeedControls);
  store.subscribe('telemetry', refreshEquivalentOnDirectionChange);
  store.subscribe('motionTask', () => paintSpeedControls(store.getState().controls));

  function isActiveDistanceMission() {
    const st = store.getState().motionTask?.state;
    return !!wsAdapter.activeDistanceMission && (st === 'ACCEPTED' || st === 'RUNNING');
  }

  throttleRange.addEventListener('input', (e) => {
    if (isSyncingSliders) return;
    const val = clampSliderPwmPct(CommandValidator.clampThrottle(e.target.value));
    const state = store.getState();
    const physDir = resolvePhysicalDirection(state, wsAdapter);
    const est = pwmToVelocity(val, physDir);

    if (isActiveDistanceMission() && wsAdapter.canVoiceDrive()) {
      // During active Group D mission: send authoritative update and wait for STM32 0x204 ACK.
      if (wsAdapter.updateDistanceSpeed({ mode: 'PWM', dutyPct: val })) {
        store.update('voice', { commandStatus: `DISTANCE PWM ${val}%: Đã gửi — chờ STM32 xác nhận` });
        paintSpeedControls(store.getState().controls);
      }
      return;
    }
    if (wsAdapter.voiceDrive && !wsAdapter.voiceDrive.decel && wsAdapter.voiceDrive.dir !== 'STOP') {
      if (wsAdapter.voiceDrive.speedMode === 'VELOCITY') {
        // Live continuous PI -> PWM transition handled safely via callback if registered, otherwise stop safely.
        wsAdapter.onSliderSpeedModeRequest?.({ mode: 'PWM', pwmPercent: val });
        return;
      }
      // Active continuous PWM voice session: update authoritative PWM directly without canceling voice session.
      store.update('controls', {
        configuredSpeedMode: 'PWM',
        throttlePercent: val,
        targetVelocityMps: est.sliderVelocityMps,
        estimatedVelocityMps: est.velocityMps,
        estimatedPwmPct: val,
        speedEstimateDir: physDir,
        speedSyncWarning: est.deadZone ? 'REVERSE_DEAD_ZONE' : ''
      });
      store.update('voice', { speedMode: 'PWM', speedSource: 'WEB', requestedPwm: val });
      return;
    }
    store.update('controls', {
      configuredSpeedMode: 'PWM',
      throttlePercent: val,
      targetVelocityMps: est.sliderVelocityMps,
      estimatedVelocityMps: est.velocityMps,
      estimatedPwmPct: val,
      speedEstimateDir: physDir,
      speedSyncWarning: est.deadZone ? 'REVERSE_DEAD_ZONE' : ''
    });
    store.update('voice', { speedMode: 'PWM', speedSource: 'WEB' });
  });

  if (velocityRange) {
    velocityRange.addEventListener('input', (e) => {
      if (isSyncingSliders) return;
      const vel = clampSliderVelocityMps(Number(e.target.value));
      const state = store.getState();
      const physDir = resolvePhysicalDirection(state, wsAdapter);
      const inv = velocityToPwm(vel, physDir);

      if (isActiveDistanceMission() && wsAdapter.canVoiceDrive()) {
        // Active Group D distance mission: send VELOCITY update (works for both PWM->PI and PI->PI) and wait for 0x204 ACK.
        if (wsAdapter.updateDistanceSpeed({ mode: 'VELOCITY', speedMms: Math.round(vel * 1000) })) {
          store.update('voice', { commandStatus: `DISTANCE VELOCITY ${vel.toFixed(2)} m/s: Đã gửi — chờ STM32 xác nhận` });
          paintSpeedControls(store.getState().controls);
        }
        return;
      }
      if (wsAdapter.voiceDrive && !wsAdapter.voiceDrive.decel && wsAdapter.voiceDrive.dir !== 'STOP') {
        if (wsAdapter.voiceDrive.speedMode === 'VELOCITY') {
          const cmps = Math.round(vel * 100);
          if (wsAdapter.setVoiceSpeed({ mode: 'VELOCITY', targetCmps: cmps })) {
            store.update('controls', {
              configuredSpeedMode: 'VELOCITY',
              targetVelocityMps: vel,
              throttlePercent: inv.pwmPct,
              estimatedPwmPct: inv.rawPwmPct,
              estimatedVelocityMps: vel,
              speedEstimateDir: physDir,
              speedSyncWarning: inv.piSaturationRisk ? `PI_CEILING_${PI_DUTY_CEILING_PCT}` : ''
            });
            store.update('voice', { speedMode: 'VELOCITY', speedSource: 'WEB', targetSpeedMps: vel });
          }
          return;
        }
        // Active continuous PWM -> PI transition handled safely via controller callback.
        wsAdapter.onSliderSpeedModeRequest?.({ mode: 'VELOCITY', velocityMps: vel });
        return;
      }
      // Stationary or manual: configure speed mode only — NEVER start motor movement.
      store.update('controls', {
        configuredSpeedMode: 'VELOCITY',
        targetVelocityMps: vel,
        throttlePercent: inv.pwmPct,
        estimatedPwmPct: inv.rawPwmPct,
        estimatedVelocityMps: vel,
        speedEstimateDir: physDir,
        speedSyncWarning: inv.piSaturationRisk ? `PI_CEILING_${PI_DUTY_CEILING_PCT}` : ''
      });
      store.update('voice', { speedMode: 'VELOCITY', speedSource: 'WEB', targetSpeedMps: vel });
    });
  }

  // Action Dispatcher
  function sendCommand(cmd, isPressing) {
    if (isPressing && cmd !== 'STOP' && wsAdapter.overrideVoiceDrive()) return;
    const safety = store.getState().safety;
    const realHardware = !store.getState().isDemoMode;
    if (realHardware && store.getState().commandMode !== 'MANUAL' && cmd !== 'STOP') return;
    // Hardware observation confirmed that the assembled drivetrain turns
    // opposite to the current manual-pad labels. Keep Demo semantics intact,
    // and invert only the Web manual control's outgoing direction mapping.
    const driveDirection = realHardware && cmd === 'FORWARD' ? 'REVERSE'
      : realHardware && cmd === 'REVERSE' ? 'FORWARD' : cmd;
    if (safety.isEstopActive && cmd !== 'STOP') {
      store.addLog('WARN', 'DRIVE', 'HỆ THỐNG ĐANG E-STOP! TỪ CHỐI LỆNH CHẠY.');
      return;
    }

    if (realHardware && (cmd === 'FORWARD' || cmd === 'REVERSE') && isPressing && !wsAdapter.startHold(driveDirection)) return;
    if (!store.getState().isDemoMode && cmd === 'STOP') wsAdapter.stop();

    if (cmd === 'FORWARD' || cmd === 'REVERSE') {
      const activeCmd = isPressing ? cmd : 'STOP';
      store.update('controls', {
        activeDriveCmd: isPressing ? driveDirection : 'STOP',
        isPointerHolding: isPressing
      });
      badgeCurrentCmd.textContent = `LỆNH: ${activeCmd}`;
    } else if (cmd === 'LEFT') {
      if (isPressing) {
        const currentAngle = store.getState().controls.steeringAngleDeg;
        let targetAngle;
        if (currentAngle > 0 && currentAngle <= 5) {
          targetAngle = 0.0; // Bắt dính chính xác về thẳng lái (0°) khi đang lệch phải nhẹ
        } else {
          targetAngle = Math.max(-35.0, currentAngle - 5.0);
        }
        targetAngle = Math.round(targetAngle * 10) / 10;
        store.update('controls', { steeringAngleDeg: targetAngle });
      }
    } else if (cmd === 'RIGHT') {
      if (isPressing) {
        const currentAngle = store.getState().controls.steeringAngleDeg;
        let targetAngle;
        if (currentAngle < 0 && currentAngle >= -5) {
          targetAngle = 0.0; // Bắt dính chính xác về thẳng lái (0°) khi đang lệch trái nhẹ
        } else {
          targetAngle = Math.min(35.0, currentAngle + 5.0);
        }
        targetAngle = Math.round(targetAngle * 10) / 10;
        store.update('controls', { steeringAngleDeg: targetAngle });
      }
    } else if (cmd === 'STOP') {
      store.update('controls', {
        activeDriveCmd: 'STOP',
        isPointerHolding: false
      });
      badgeCurrentCmd.textContent = 'LỆNH: DỪNG';
      store.addLog('INFO', 'DRIVE', 'LỆNH PHANH DỪNG XE THỦ CÔNG');
    }
  }

  // Pointer Events (Mobile Touch & Mouse)
  dpadButtons.forEach(btn => {
    const cmd = btn.dataset.cmd;

    const handleStart = (e) => {
      e.preventDefault();
      if (activePointers.has(e.pointerId)) return;
      wsAdapter.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.POINTER_DOWN, { command: cmd, pointer_id: e.pointerId,
        pointer_type: e.pointerType || 'unknown', is_primary: e.isPrimary ?? null,
        event_trusted: e.isTrusted, document_hidden: document.hidden,
        active_pointer_ids: [...activePointers.keys(), e.pointerId],
        active_touch_count: activeTouchPointers.size + (e.pointerType === 'touch' ? 1 : 0) });
      const sameButtonAlreadyPressed = [...activePointers.values()].includes(cmd);
      activePointers.set(e.pointerId, cmd);
      if (e.pointerType === 'touch') activeTouchPointers.add(e.pointerId);
      try { btn.setPointerCapture(e.pointerId); } catch {}
      btn.classList.add('pressed');
      if (cmd === 'FORWARD' || cmd === 'REVERSE') startDirectionInput(cmd);
      else if (cmd !== 'STOP' || !sameButtonAlreadyPressed) sendCommand(cmd, true);
    };

    const handleEnd = (e) => {
      e.preventDefault();
      if (!activePointers.has(e.pointerId)) return;
      const activeCmd = activePointers.get(e.pointerId);
      const diagnosticCode = e.type === 'pointercancel' ? CONTROL_DIAGNOSTIC_REASON.POINTER_CANCEL
        : e.type === 'lostpointercapture' ? CONTROL_DIAGNOSTIC_REASON.POINTER_LOST_CAPTURE : CONTROL_DIAGNOSTIC_REASON.POINTER_UP;
      wsAdapter.recordControlDiagnostic(diagnosticCode, { command: activeCmd, pointer_id: e.pointerId,
        pointer_type: e.pointerType || 'unknown', event_trusted: e.isTrusted,
        active_pointers_before: activePointers.size, active_pointer_ids: [...activePointers.keys()],
        active_touch_count: activeTouchPointers.size, document_hidden: document.hidden });
      activePointers.delete(e.pointerId);
      activeTouchPointers.delete(e.pointerId);
      if (![...activePointers.values()].includes(activeCmd)) btn.classList.remove('pressed');
      if (activeCmd === 'FORWARD' || activeCmd === 'REVERSE') endDirectionInput(activeCmd);
    };

    btn.addEventListener('pointerdown', handleStart);
    btn.addEventListener('pointerup', handleEnd);
    btn.addEventListener('pointercancel', handleEnd);
    btn.addEventListener('lostpointercapture', handleEnd);
  });

  // Safety Window Blur
  window.addEventListener('blur', () => {
    const activePointerIds = [...activePointers.keys()];
    const activeTouchCount = activeTouchPointers.size;
    const pressedCommands = pressedDriveCommands();
    clearLocalInputs();
    wsAdapter.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WINDOW_BLUR, { document_hidden: document.hidden,
      active_pointer_ids: activePointerIds, active_touch_count: activeTouchCount,
      pressed_drive_commands: pressedCommands });
    if (!store.getState().isDemoMode) wsAdapter.cancelControl(true, 'window_blur');
    else sendCommand('STOP', false);
  });
  window.addEventListener('focus', () => {
    wsAdapter.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WINDOW_FOCUS, { document_hidden: document.hidden,
      active_pointer_ids: [...activePointers.keys()] });
  });

  document.addEventListener('visibilitychange', () => {
    if (document.hidden) {
      const activePointerIds = [...activePointers.keys()];
      const activeTouchCount = activeTouchPointers.size;
      const pressedCommands = pressedDriveCommands();
      clearLocalInputs();
      wsAdapter.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.TAB_HIDDEN, { visibility_state: document.visibilityState,
        active_pointer_ids: activePointerIds, active_touch_count: activeTouchCount,
        pressed_drive_commands: pressedCommands });
      if (!store.getState().isDemoMode) wsAdapter.cancelControl(true, 'document_hidden');
      else sendCommand('STOP', false);
    } else {
      wsAdapter.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.TAB_VISIBLE, { visibility_state: document.visibilityState });
    }
  });
  window.addEventListener('pagehide', (event) => {
    wsAdapter.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.PAGEHIDE, { persisted: event?.persisted ?? false,
      active_pointer_ids: [...activePointers.keys()], active_touch_count: activeTouchPointers.size,
      pressed_drive_commands: pressedDriveCommands() });
  });
  dpadButtons.forEach(btn => btn.addEventListener('contextmenu', e => e.preventDefault()));
  store.subscribe('isDemoMode', clearLocalInputs);
  store.subscribe('safety', (safety) => {
    if (safety.isEstopActive) clearLocalInputs();
  });
  // Keyboard Shortcuts (W, S, A, D, Space)
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return;
    if (pressedKeys.has(e.code)) return; // Prevent key repeat flooding
    pressedKeys.add(e.code);

    if (e.code === 'KeyW' || e.code === 'ArrowUp') {
      container.querySelector('#btnFwd')?.classList.add('pressed');
      startDirectionInput('FORWARD');
    } else if (e.code === 'KeyS' || e.code === 'ArrowDown') {
      container.querySelector('#btnRev')?.classList.add('pressed');
      startDirectionInput('REVERSE');
    } else if (e.code === 'KeyA' || e.code === 'ArrowLeft') {
      container.querySelector('#btnLeft')?.classList.add('pressed');
      sendCommand('LEFT', true);
    } else if (e.code === 'KeyD' || e.code === 'ArrowRight') {
      container.querySelector('#btnRight')?.classList.add('pressed');
      sendCommand('RIGHT', true);
    } else if (e.code === 'Space') {
      container.querySelector('#btnStop')?.classList.add('pressed');
      sendCommand('STOP', true);
    }
  });

  window.addEventListener('keyup', (e) => {
    pressedKeys.delete(e.code);

    if (e.code === 'KeyW' || e.code === 'ArrowUp' || e.code === 'KeyS' || e.code === 'ArrowDown') {
      container.querySelector('#btnFwd')?.classList.remove('pressed');
      container.querySelector('#btnRev')?.classList.remove('pressed');
      endDirectionInput(e.code === 'KeyW' || e.code === 'ArrowUp' ? 'FORWARD' : 'REVERSE');
    } else if (e.code === 'KeyA' || e.code === 'ArrowLeft') {
      container.querySelector('#btnLeft')?.classList.remove('pressed');
    } else if (e.code === 'KeyD' || e.code === 'ArrowRight') {
      container.querySelector('#btnRight')?.classList.remove('pressed');
    } else if (e.code === 'Space') {
      container.querySelector('#btnStop')?.classList.remove('pressed');
    }
  });
}

