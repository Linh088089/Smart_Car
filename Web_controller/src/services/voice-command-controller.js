import { store } from '../state/store.js';
import { wsAdapter } from './websocket-adapter.js';
import { pwmToVelocity, velocityToPwm, resolvePhysicalDirection, PI_DUTY_CEILING_PCT, PI_MIN_MPS, PI_MAX_MPS } from './speed-lut.js';

// Production CAN DLC8 target is integer cm/s, 5..100. Accept only floating-point
// representation noise; never round a spoken fractional cm/s into a legal target.
function velocityCmps(mps) {
  if (!Number.isFinite(mps)) return null;
  const scaled = mps * 100, cmps = Math.round(scaled);
  return cmps >= 5 && cmps <= 400 && Math.abs(scaled - cmps) <= 1e-7 ? cmps : null;
}
const WIRE_VELOCITY_RANGE = 'CAN hỗ trợ 0,05–4,00 m/s (CAN v2), bước đúng 0,01 m/s; dải thực tế phụ thuộc hiệu chuẩn.';

export class VoiceCommandController {
  constructor(adapter = wsAdapter) {
    this.adapter = adapter;
    // Desired motion state (A01-A05). Each burst stays bounded by the adapter's 1000 ms deadline / 25% PWM;
    // a burst is never renewed from a cached speech result.
    this.desired = null;      // { direction, dir, throttle, steerDdeg, token } | null
    this.lastDirection = null; // direction to resume after a normal operator stop
    this.resumeOk = false;
    this.token = 0;
    this.pendingChange = null; // DIRECTION_CHANGE: opposite/mode-switch command waits for confirmed motor stop
    this.pendingChangeTimer = null;
    // Group B: independent steering state. null = no voice steering override (use the Web steering slider).
    this.voiceSteerDdeg = null;
    if (adapter) {
      adapter.onVoiceDriveEnded = (reason, revoke) => this.onBurstEnded(reason, revoke);
      adapter.onSliderSpeedModeRequest = (req) => this._handleSliderModeTransition(req);
    }
  }

  _syncControlsForPwm(pwm, physDir = null) {
    const est = pwmToVelocity(pwm, physDir);
    store.update('controls', {
      configuredSpeedMode: 'PWM',
      throttlePercent: pwm,
      targetVelocityMps: est.sliderVelocityMps,
      estimatedVelocityMps: est.velocityMps,
      estimatedPwmPct: pwm,
      speedEstimateDir: physDir,
      speedSyncWarning: est.deadZone ? 'REVERSE_DEAD_ZONE' : ''
    });
  }

  _syncControlsForVelocity(velMps, physDir = null) {
    const inv = velocityToPwm(velMps, physDir);
    store.update('controls', {
      configuredSpeedMode: 'VELOCITY',
      targetVelocityMps: velMps,
      throttlePercent: inv.pwmPct,
      estimatedPwmPct: inv.rawPwmPct,
      estimatedVelocityMps: velMps,
      speedEstimateDir: physDir,
      speedSyncWarning: inv.piSaturationRisk ? `PI_CEILING_${PI_DUTY_CEILING_PCT}` : ''
    });
  }

  _handleSliderModeTransition(req) {
    const running = this.adapter.voiceDrive;
    if (!running || running.decel || running.dir === 'STOP') return false;
    const physDir = running.dir === 'REVERSE' ? 'FORWARD' : 'REVERSE';
    if (req.mode === 'PWM') {
      this._syncControlsForPwm(req.pwmPercent, physDir);
      store.update('voice', { speedMode: 'PWM', speedSource: 'WEB' });
      const cmd = { type: 'DRIVE', direction: physDir, basicPwmCommand: true, voiceType: physDir === 'FORWARD' ? 'VOICE_FORWARD_CONTINUOUS' : 'VOICE_REVERSE_CONTINUOUS' };
      return this._scheduleSafeTransition(cmd, { isCurrent: running.isCurrent }, `PWM ${req.pwmPercent}%: dừng mượt phiên PI — chuyển sang PWM`);
    }
    if (req.mode === 'VELOCITY') {
      const cmps = Math.round(req.velocityMps * 100);
      const rejected = this.adapter.velocityTargetRejection?.(running.dir, cmps);
      if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: cmps });
      this._syncControlsForVelocity(req.velocityMps, physDir);
      store.update('voice', { speedMode: 'VELOCITY', speedSource: 'WEB', targetSpeedMps: req.velocityMps });
      const cmd = { type: 'DRIVE', direction: physDir, explicitSpeedMps: req.velocityMps, voiceType: physDir === 'FORWARD' ? 'VOICE_FORWARD_CONTINUOUS' : 'VOICE_REVERSE_CONTINUOUS' };
      return this._scheduleSafeTransition(cmd, { isCurrent: running.isCurrent }, `VELOCITY ${req.velocityMps.toFixed(2)} m/s: dừng mượt phiên PWM — chuyển sang PI`);
    }
    return false;
  }

  _clearPendingChange() {
    this.pendingChange = null;
    if (this.pendingChangeTimer != null) {
      clearTimeout(this.pendingChangeTimer);
      this.pendingChangeTimer = null;
    }
  }

  _isDistanceTaskActive() {
    const st = store.getState().motionTask?.state;
    return st === 'RUNNING' || st === 'ACCEPTED';
  }

  _scheduleSafeTransition(command, recognition, statusMsg = 'VOICE_DRIVE: dừng chuyển động cũ để chuyển hướng/chế độ — chờ encoder xác nhận đã dừng') {
    this._clearPendingChange();
    this.desired = null;
    this.token++;
    this.pendingChange = { command, recognition, token: this.token };
    const mine = this.pendingChange;
    this._setMotionState('DECELERATING');
    if (this.adapter.voiceDrive) {
      this.adapter.decelerateVoiceDrive('VOICE_DIRECTION_CHANGE', () => {
        if (this.pendingChange === mine) this._setMotionState('DIRECTION_CHANGE');
      });
    } else if (this._isDistanceTaskActive()) {
      this.adapter.stop(true);
      this._setMotionState('DIRECTION_CHANGE');
    }
    this.pendingChangeTimer = setTimeout(() => {
      if (this.pendingChange !== mine) return;
      this._clearPendingChange();
      this._setMotionState('STOPPED');
      this._refuse('VOICE_DIRECTION_CHANGE_TIMEOUT', 'Không xác nhận được xe đã dừng nên không chuyển lệnh.');
    }, 4000);
    store.update('voice', { commandStatus: statusMsg });
    return true;
  }

  _setMotionState(label) {
    store.update('voice', { desiredMotion: label });
  }
  clearDesired(allowResume) {
    this.desired = null;
    this.token++;
    this.resumeOk = allowResume && this.lastDirection !== null;
    if (!allowResume) { this.lastDirection = null; this.lastVelocityMps = null; }
  }
  /** A burst ended. This only updates bookkeeping; it never starts or renews motor output. */
  onBurstEnded(reason, revoke) {
    if (reason === 'VOICE_DIRECTION_CHANGE' && !revoke) return;   // our own controlled deceleration: keep the pending reversal
    this._clearPendingChange();
    if (revoke) {
      this.clearDesired(false);
      this._setMotionState(['STOP', 'VOICE_MODE_CHANGED', 'VOICE_SESSION_STOPPED', 'VOICE_SUPERSEDED'].includes(reason) ? 'STOPPED' : 'FAULT');
      return;
    }
    if (this.desired) { this.clearDesired(true); this._setMotionState('STOPPED'); } // bounded burst finished: no automatic renewal
  }

  setMode(mode) {
    return this.adapter.setCommandMode(mode);
  }
  enableSupervisedLive(confirmed = false) {
    if (this.adapter.voiceDrive) return false;
    this.cancelMotion('VOICE_MODE_CHANGED');
    const commissioned = this.adapter.voiceCommissioningReady?.() === true;
    const eligible = confirmed === true && commissioned && this.adapter.canVoiceDrive();
    store.update('voice', { executionMode: eligible ? 'SUPERVISED_LIVE' : 'PREVIEW_ONLY',
      liveConfirmed: eligible, liveRejectReason: eligible ? '' : commissioned ? 'LIVE_INTERLOCKS_NOT_READY' : 'VOICE_COMMISSIONING_LOCKED' });
    if (eligible) this.adapter.recordVoiceAuthTransition?.('GRANTED', 'OPERATOR_AUTHORISED', 'Người vận hành đã cho phép lái bằng giọng nói');
    return eligible;
  }

  cancelMotion(reason = 'VOICE_SESSION_STOPPED') {
    this.adapter.cancelVoiceDrive?.(reason);
  }

  /** Stop any running voice burst (STOP is sent) but KEEP the operator's authorisation. */
  stopDriveKeepAuthorisation(reason = 'VOICE_BURST_ENDED') {
    this.adapter.cancelVoiceDrive?.(reason, true, false);
  }

  /** Group C + Group D V6.4: change speed of the RUNNING continuous session OR active distance mission. Stopped/disarmed => value stored, NO motion. */
  _adjustSpeed(command, recognition) {
    const s = store.getState();
    const running = this.adapter.voiceDrive;
    const live = s.voice.executionMode === 'SUPERVISED_LIVE' && s.voice.liveConfirmed;
    const active = !!running && !running.decel && running.dir !== 'STOP' && live && this.adapter.canVoiceDrive();
    const distMission = !running ? this.adapter.activeDistanceMission : null;
    const distPending = !running ? this.adapter.pendingDistanceSpeedUpdate : null;
    const distBase = distPending ?? distMission;
    const distActive = !running && !!distMission && this._isDistanceTaskActive() && live && this.adapter.canVoiceDrive();
    if (running && !active) return this._refuse('VOICE_SESSION_NOT_ADJUSTABLE', 'Chờ xe dừng hẳn hoặc kiểm tra quyền điều khiển.');
    if (!running && !distActive && s.voice.speedMode === 'VELOCITY' && s.voice.lastDriveEnd === 'VOICE_DEADLINE_EXPIRED' &&
        (command.type === 'SPEED_INC' || command.type === 'SPEED_DEC'))
      return this._refuse('VOICE_VELOCITY_SESSION_ENDED', 'Phiên vận tốc đã hết hạn. Không đổi PWM mặc định; cần lệnh tiến mới.');

    const velocityMode = (active && running.speedMode === 'VELOCITY') ||
                         (distActive && distBase.mode === 'VELOCITY');
    const activeDir = active ? running.dir : distActive ? distMission.dir : null;
    const clampPwm = v => Math.max(10, Math.min(this.adapter.voiceCommissioning.pwmLimit, Math.round(v)));

    // Resolve the requested target.
    let req;
    if (command.type === 'SET_PWM') req = { mode: 'PWM', pwm: command.pwmPercent };
    else if (command.type === 'SET_SPEED') {
      const v = command.requestedSpeedMps ?? command.value;
      const cmps = velocityCmps(v);
      if (cmps == null) return this._refuse('VOICE_VELOCITY_OUT_OF_RANGE', WIRE_VELOCITY_RANGE);
      req = { mode: 'VELOCITY', cmps };
    } else {
      const sign = command.type === 'SPEED_INC' ? 1 : -1;
      if (velocityMode) {
        const curCmps = active ? running.targetCmps : Math.round((distBase.speedMms ?? 0) / 10);
        const stepCmps = Math.round((command.velocityStepMps ?? 0.1) * 100);
        const rawCmps = curCmps + sign * stepCmps;
        // Respect authorized envelope boundaries cleanly (e.g. 0.07..0.90 m/s).
        if (distActive) {
          if (sign < 0 && curCmps <= 7) return this._refuse('VOICE_SPEED_AT_MINIMUM', 'Đã ở tốc độ thấp nhất.');
          if (sign > 0 && curCmps >= 90) return this._refuse('VOICE_SPEED_AT_MAXIMUM', 'Đã ở tốc độ cao nhất.');
          req = { mode: 'VELOCITY', cmps: Math.max(7, Math.min(90, rawCmps)) };
        } else {
          if (!Number.isFinite(rawCmps) || rawCmps < 5) return this._refuse('VOICE_SPEED_AT_MINIMUM', 'Đã ở tốc độ thấp nhất.');
          if (rawCmps > 400) return this._refuse('VOICE_SPEED_AT_MAXIMUM', 'Đã ở tốc độ cao nhất.');
          req = { mode: 'VELOCITY', cmps: rawCmps };
        }
      } else {
        const cur = distActive && Number.isFinite(distBase.dutyPct)
          ? Math.round(distBase.dutyPct)
          : Math.round(Number(s.controls.throttlePercent));
        const pwm = (Number.isFinite(cur) ? cur : 0) + sign * (command.pwmStepPct ?? 10);
        if (pwm < 10 && cur <= 10) return this._refuse('VOICE_SPEED_AT_MINIMUM', 'Đã ở mức thấp nhất.');
        if (pwm > this.adapter.voiceCommissioning.pwmLimit && cur >= this.adapter.voiceCommissioning.pwmLimit)
          return this._refuse('VOICE_SPEED_AT_MAXIMUM', 'Đã ở mức cao nhất.');
        req = { mode: 'PWM', pwm: clampPwm(pwm) };
      }
    }
    if (req.mode === 'PWM' && (!Number.isFinite(req.pwm) || req.pwm < 10 || req.pwm > this.adapter.voiceCommissioning.pwmLimit))
      return this._refuse('VOICE_PWM_OUT_OF_RANGE', `Mức PWM phải từ mười đến ${this.adapter.voiceCommissioning.pwmLimit} phần trăm.`);

    if (req.mode === 'PWM') {
      if (distActive) {
        // Supports both Group D PWM->PWM updates AND Group D PI->PWM bumpless transitions on STM32.
        if (!this.adapter.updateDistanceSpeed?.({ mode: 'PWM', dutyPct: req.pwm }))
          return this._refuse('VOICE_SPEED_CHANGE_FAILED', 'Không thể đổi tốc độ tác vụ quãng đường lúc này.');
        store.update('voice', { commandStatus: `DISTANCE PWM ${req.pwm}%: Đã gửi — chờ STM32 xác nhận` });
        return true;
      }
      const physDir = resolvePhysicalDirection(s, this.adapter);
      if (active && velocityMode) {
        // Live continuous PI -> PWM safe transition: update configured PWM, decel to standstill, restart in PWM preserving direction & steering.
        this._syncControlsForPwm(req.pwm, physDir);
        store.update('voice', { speedMode: 'PWM', speedSource: 'VOICE', requestedPwm: req.pwm });
        const cmdDir = running.dir === 'REVERSE' ? 'FORWARD' : 'REVERSE';
        const synth = { type: 'DRIVE', direction: cmdDir, basicPwmCommand: true, voiceType: cmdDir === 'FORWARD' ? 'VOICE_FORWARD_CONTINUOUS' : 'VOICE_REVERSE_CONTINUOUS' };
        return this._scheduleSafeTransition(synth, recognition ?? { isCurrent: running.isCurrent }, `PWM ${req.pwm}%: dừng mượt phiên PI — chuyển sang PWM`);
      }
      // Web slider is the PWM source of truth for continuous/idle PWM.
      this._syncControlsForPwm(req.pwm, physDir);
      store.update('voice', { speedSource: 'VOICE', requestedPwm: active ? req.pwm : s.voice.requestedPwm });
      if (active) {
        if (!this.adapter.setVoiceSpeed({ mode: 'PWM' })) return this._refuse('VOICE_SPEED_CHANGE_FAILED', 'Không thể đổi tốc độ lúc này.');
        store.update('voice', { speedMode: 'PWM', commandStatus: `PWM ${req.pwm}%: cập nhật trong session đang chạy` });
        this._speak(`Đã đặt PWM ${req.pwm} phần trăm.`);
      } else {
        store.update('voice', { speedMode: 'PWM', commandStatus: `PWM ${req.pwm}%: đã ghi nhận, xe đang dừng — không chạy` });
        this._speak(`Đã đặt PWM ${req.pwm} phần trăm. Xe chưa chạy.`);
      }
      return true;
    }
    if (distActive) {
      // Both active PI distance updates AND active PWM -> PI distance transitions wait for authoritative STM32 0x204 ACK.
      const rejected = this.adapter.velocityTargetRejection?.(activeDir, req.cmps);
      if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: req.cmps });
      if (!this.adapter.updateDistanceSpeed?.({ mode: 'VELOCITY', speedMms: req.cmps * 10 }))
        return this._refuse('VOICE_VELOCITY_CONTROL_NOT_AVAILABLE', 'Không thể cập nhật vận tốc tác vụ quãng đường lúc này.');
      store.update('voice', { commandStatus: `DISTANCE VELOCITY ${(req.cmps / 100).toFixed(2)} m/s: Đã gửi — chờ STM32 xác nhận` });
      return true;
    }
    const velMps = req.cmps / 100;
    const physDir = resolvePhysicalDirection(s, this.adapter);
    if (!velocityMode) {
      if (active) {
        // Live continuous PWM -> PI safe transition: validate against direction envelope, sync sliders, decel to standstill, restart in PI.
        const rejected = this.adapter.velocityTargetRejection?.(running.dir, req.cmps);
        if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: req.cmps });
        this._syncControlsForVelocity(velMps, physDir);
        store.update('voice', { speedMode: 'VELOCITY', speedSource: 'VOICE', targetSpeedMps: velMps });
        const cmdDir = running.dir === 'REVERSE' ? 'FORWARD' : 'REVERSE';
        const synth = { type: 'DRIVE', direction: cmdDir, explicitSpeedMps: velMps, voiceType: cmdDir === 'FORWARD' ? 'VOICE_FORWARD_CONTINUOUS' : 'VOICE_REVERSE_CONTINUOUS' };
        return this._scheduleSafeTransition(synth, recognition ?? { isCurrent: running.isCurrent }, `VELOCITY ${velMps.toFixed(2)} m/s: dừng mượt phiên PWM — chuyển sang PI`);
      }
      // Stationary speed configuration: check 0.07..0.90 m/s range and sync sliders without starting motor movement.
      if (velMps < PI_MIN_MPS - 1e-6 || velMps > PI_MAX_MPS + 1e-6) {
        return this._refuse('VOICE_VELOCITY_OUTSIDE_VALIDATED_ENVELOPE', `Vận tốc hỗ trợ từ ${PI_MIN_MPS.toFixed(2)} đến ${PI_MAX_MPS.toFixed(2)} m/s.`);
      }
      const piCapable = this.adapter.velocityReady?.() || this.adapter.velocityNominalReady?.() || this.adapter.velocityEngineeringReady?.();
      if (piCapable) {
        this._syncControlsForVelocity(velMps, null);
        store.update('voice', { speedMode: 'VELOCITY', speedSource: 'VOICE', targetSpeedMps: velMps,
          commandStatus: `Đã đặt vận tốc ${velMps.toFixed(2)} m/s (chế độ PI); xe đang dừng — không chạy.` });
      } else {
        store.update('voice', { targetSpeedMps: velMps,
          commandStatus: `Đã lưu vận tốc ${velMps.toFixed(2)} m/s; xe đang dừng — không chạy.` });
      }
      return true;
    }
    const rejected = this.adapter.velocityTargetRejection?.(activeDir, req.cmps);
    if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: req.cmps });
    if (!this.adapter.setVoiceSpeed({ mode: 'VELOCITY', targetCmps: req.cmps }))
      return this._refuse('VOICE_VELOCITY_CONTROL_NOT_AVAILABLE', 'Bộ điều khiển tốc độ chưa sẵn sàng hoặc chưa được hiệu chuẩn.');
    this.lastVelocityMps = velMps;
    // Relative adjustments inside a transient PI session must not overwrite an intentional PWM configuredSpeedMode.
    if (command.type === 'SET_SPEED') {
      this._syncControlsForVelocity(velMps, physDir);
    } else if (s.controls.configuredSpeedMode === 'VELOCITY') {
      this._syncControlsForVelocity(velMps, physDir);
    }
    store.update('voice', { speedMode: 'VELOCITY', speedSource: 'VOICE', targetSpeedMps: velMps,
      commandStatus: `VELOCITY ${velMps.toFixed(2)} m/s: cập nhật trong session đang chạy` });
    this._speak('Đã đổi tốc độ.');
    return true;
  }

  execute(command, recognition = null) {
    if (!command) return this.reject('COMMAND_NOT_RECOGNIZED');
    if (command.type === 'VOICE_OFF') {
      if (store.getState().commandMode === 'VOICE') this.adapter.setCommandMode('MANUAL');
      store.update('voice', { activeMotionMode: 'STOPPED', commandStatus: 'VOICE_OFF: micro và nguồn lệnh giọng nói đã tắt; xe không tự ARM.' });
      return true;
    }
    if (store.getState().commandMode !== 'VOICE') return this.reject('VOICE_MODE_DISABLED');

    if (['STATUS', 'SPEED_QUERY', 'ODOMETRY_QUERY'].includes(command.type)) {
      const state = store.getState();
      const t = state.telemetry;
      let spokenText = '';
      let displayValue = '';
      const live = !state.isDemoMode && state.connection.websocket === 'CONNECTED' && t.fresh === true;
      const NO_DATA = 'Chưa nhận được dữ liệu từ xe.';
      if (command.type === 'SPEED_QUERY') {
        if (!live || !Number.isFinite(t.speedMps)) { spokenText = NO_DATA; displayValue = 'no fresh telemetry'; }
        else { const v = t.speedMps.toFixed(2); spokenText = `Tốc độ hiện tại là ${v.replace('.',',')} mét trên giây.`; displayValue = `${v} m/s`; }
      } else if (command.type === 'ODOMETRY_QUERY') {
        if (!live || !Number.isFinite(t.distanceM)) { spokenText = NO_DATA; displayValue = 'no fresh telemetry'; }
        else { const v = t.distanceM.toFixed(2); spokenText = `Xe đã đi được ${v.replace('.',',')} mét.`; displayValue = `${v} m`; }
      } else {
        // STATUS (connection state is always reportable; vehicle values only from fresh real telemetry)
        const link = state.connection.websocket === 'CONNECTED' ? 'Đã kết nối ESP32' : 'Chưa kết nối ESP32';
        if (!live) { spokenText = `${link}. ${NO_DATA}`; displayValue = `link=${state.connection.websocket} no fresh telemetry`; }
        else {
          const arm = state.session.isArmed ? 'đã ARM' : 'DISARM';
          const can = state.connection.canBus === 'ONLINE' ? 'CAN bình thường' : 'CAN mất kết nối';
          const mot = t.motorState ? t.motorState : 'không rõ';
          const bat = t.batteryValid === true && Number.isFinite(t.batteryVoltage) ? `, pin ${t.batteryVoltage.toFixed(1)} vôn` : '';
          spokenText = `${link}. Xe ${arm}. ${can}. Động cơ ${mot}${bat}.`;
          displayValue = `ARM=${state.session.isArmed?'YES':'NO'} MOTOR=${mot} CAN=${state.connection.canBus}`;
        }
      }
      store.update('voice', { commandStatus: `STATUS: ${displayValue}` });
      this._speak(spokenText);
      return true;
    }
    if (command.type === 'SET_SPEED' || command.type === 'SPEED_INC' || command.type === 'SPEED_DEC' || command.type === 'SET_PWM') {
      return this._adjustSpeed(command, recognition);
    }
    if (!['DRIVE', 'RUN_DISTANCE', 'MOVE', 'TURN', 'TURN_AROUND', 'SET_SPEED', 'SET_PWM', 'SPEED_INC', 'SPEED_DEC', 'STOP', 'ESTOP', 'RESUME', 'MOVE_AND_STEER'].includes(command.type))
      return this.reject('COMMAND_NOT_WHITELISTED');

    if (command.type === 'RESUME') {
      const live0 = store.getState().voice;
      if (!this.resumeOk || !this.lastDirection) return this._refuse('VOICE_RESUME_NOT_ALLOWED', 'Không có hướng chạy trước đó để tiếp tục.');
      if (live0.executionMode !== 'SUPERVISED_LIVE' || !live0.liveConfirmed) return this._refuse('VOICE_NOT_AUTHORISED', 'Chưa được phép lái bằng giọng nói.');
      command = { type: 'DRIVE', direction: this.lastDirection, basicPwmCommand: true, resume: true, explicitSpeedMps: this.lastVelocityMps };
    }
    if (command.type === 'STOP') {
      this._clearPendingChange();
      const running = this.adapter.voiceDrive;
      this.clearDesired(true);
      let sent;
      if (running && !running.decel) {
        this._setMotionState('DECELERATING');
        sent = this.adapter.decelerateVoiceDrive('VOICE_STOP', () => this._setMotionState('STOPPED'));  // ramp down, then STOP; ARM + authorisation kept
      } else { this._setMotionState('STOPPED'); sent = this.adapter.stop(true); } // already decelerating/idle: stop now
      if (sent === true && this.adapter.voiceDrive === null) sent = true; // a spoken stop ends the burst but keeps the operator's authorisation
      return this.report(sent ? 'SENT_UNCONFIRMED' : 'SEND_FAILED', 'STOP');
    }
    if (command.type === 'ESTOP') {
      const sent = this.adapter.sendEmergencyStop();
      this._clearPendingChange();
      this.voiceSteerDdeg = null;
      this.clearDesired(false); this._setMotionState('ESTOP');
      return this.report(sent ? 'SENT_UNCONFIRMED' : 'SEND_FAILED', 'ESTOP');
    }

    // An ordinary movement command always uses configured PWM. Only an
    // explicit velocity or a newly authorized RESUME can use PI.
    let velocityRequest = null;
    if (command.explicitSpeedMps != null) {
      // C5/C6: physical velocity needs the STM32 closed-loop regulator. Never substitute the Web PWM when it is unavailable.
      const cmps = velocityCmps(command.explicitSpeedMps);
      if (cmps == null) return this._refuse('VOICE_VELOCITY_OUT_OF_RANGE', WIRE_VELOCITY_RANGE);
      const dir = command.direction === 'FORWARD' ? 'REVERSE' : 'FORWARD';
      const rejected = this.adapter.velocityTargetRejection?.(dir, cmps);
      if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: cmps });
      if (!this.adapter.velocityReady?.() && !this.adapter.velocityEngineeringReady?.() && !this.adapter.velocityNominalReady?.())
        return this._refuse('VOICE_VELOCITY_CONTROL_NOT_AVAILABLE', 'VELOCITY chưa được mở khóa: cần hiệu chuẩn hoặc quyền danh định và telemetry STM32 hợp lệ.');
      velocityRequest = { targetCmps: cmps };
    }
    const live = store.getState().voice;
    if (live.executionMode === 'SUPERVISED_LIVE' && live.liveConfirmed &&
        (command.type === 'RUN_DISTANCE' || command.type === 'MOVE')) {
      if (command.type === 'MOVE' && !velocityRequest)
        return this._refuse('VOICE_VELOCITY_REQUIRED', 'Lệnh kết hợp quãng đường và vận tốc cần vận tốc hợp lệ theo m/s.');
      if (!this.adapter.canVoiceDrive()) return this._refuse('VOICE_INTERLOCKS_NOT_READY', 'Không thể thực hiện lệnh quãng đường vì hệ thống chưa sẵn sàng.');
      if (typeof recognition?.isCurrent !== 'function' || !recognition.isCurrent())
        return this._refuse('VOICE_SESSION_STALE', null);
      const distanceMm = Math.round((command.distanceMeters ?? 0) * 1000);
      if (!Number.isInteger(distanceMm) || distanceMm < 100 || distanceMm > 5000)
        return this._refuse('VOICE_DISTANCE_OUT_OF_RANGE', 'Quãng đường hỗ trợ từ 0,10 đến 5,00 mét.');
      // Safely stop any active continuous motion or distance mission before starting the new distance run.
      if (this.adapter.voiceDrive || this._isDistanceTaskActive()) {
        return this._scheduleSafeTransition(command, recognition, 'DISTANCE_RUN: đang dừng chuyển động cũ — chờ encoder xác nhận đã dừng');
      }
      if (!this.adapter.distanceNominalReady?.())
        return this._refuse('VOICE_DISTANCE_NOT_READY', 'Xe phải đứng yên và có telemetry danh định hợp lệ trước khi chạy theo quãng đường.');
      const dir = command.direction === 'FORWARD' ? 'REVERSE' : 'FORWARD';
      let sent = false;
      const sDist = store.getState();
      const useConfiguredPi = !velocityRequest && sDist.controls.configuredSpeedMode === 'VELOCITY' && Number.isFinite(sDist.controls.targetVelocityMps);
      if (velocityRequest || useConfiguredPi) {
        const cmps = velocityRequest ? velocityRequest.targetCmps : Math.round(sDist.controls.targetVelocityMps * 100);
        const rejected = this.adapter.velocityTargetRejection?.(dir, cmps);
        if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: cmps });
        sent = this.adapter.startDistanceRun?.(dir, distanceMm, { mode: 'VELOCITY', speedMms: cmps * 10 }) === true;
        if (sent) this.lastVelocityMps = cmps / 100;
      } else {
        const throttle = Math.max(10, Math.min(this.adapter.voiceCommissioning.pwmLimit, Math.round(sDist.controls.throttlePercent)));
        sent = this.adapter.startDistanceRun?.(dir, distanceMm, { mode: 'PWM', dutyPct: throttle }) === true;
      }
      if (sent) {
        this.lastDirection = command.direction;
        this.resumeOk = false;
        this._setMotionState(command.direction);
      }
      return this.report(sent ? 'SENT_UNCONFIRMED' : 'SEND_FAILED', `DISTANCE_RUN_${command.direction}`);
    }
    if (live.executionMode === 'SUPERVISED_LIVE' && live.liveConfirmed &&
        (command.basicPwmCommand === true || velocityRequest) && ['DRIVE', 'TURN', 'MOVE_AND_STEER'].includes(command.type)) {
      if (!this.adapter.canVoiceDrive()) return this._refuse('VOICE_INTERLOCKS_NOT_READY', 'Không thể thực hiện lệnh vì hệ thống chưa sẵn sàng.');
      if (typeof recognition?.isCurrent !== 'function' || !recognition.isCurrent())
        return this._refuse('VOICE_SESSION_STALE', null);
      const s = store.getState();
      const steering = command.type === 'TURN';
      if (command.type === 'MOVE_AND_STEER') {
        // One coherent command: set the steering target first, then run distance or continuous movement (idempotent, ramped, reversal-safe).
        const steerDdeg = Math.round(command.angleDeg * 10);
        if (!Number.isFinite(command.angleDeg) || Math.abs(command.angleDeg) > 35) return this._refuse('VOICE_STEER_LIMIT', 'Góc lái vượt giới hạn cho phép ba mươi lăm độ.');
        this.voiceSteerDdeg = steerDdeg;
        store.update('controls', { steeringAngleDeg: command.angleDeg });
        if (this.adapter.voiceDrive) {
          this.adapter.updateVoiceSteer?.(steerDdeg);
        } else if (command.distanceMeters != null && this.adapter.canDrive?.()) {
          // Latch steering angle on ESP32/STM32 before dispatching DISTANCE_RUN (duty 0).
          this.adapter.sendDriveCommand?.(0, command.angleDeg, 'STOP');
        }
        if (command.distanceMeters != null) {
          return this.execute({
            type: command.explicitSpeedMps != null ? 'MOVE' : 'RUN_DISTANCE',
            direction: command.direction,
            distanceMeters: command.distanceMeters,
            voiceType: command.voiceType,
            explicitSpeedMps: command.explicitSpeedMps ?? null
          }, recognition);
        }
        return this.execute({ type: 'DRIVE', direction: command.direction, basicPwmCommand: command.explicitSpeedMps == null, voiceType: command.voiceType, explicitSpeedMps: command.explicitSpeedMps }, recognition);
      }
      if (steering) {
        const a = command.angleDeg;
        if (!Number.isFinite(a) || Math.abs(a) > 35) return this._refuse('VOICE_STEER_LIMIT', 'Góc lái vượt giới hạn cho phép ba mươi lăm độ.');
        const steerDdeg = Math.round(a * 10);
        if (this.voiceSteerDdeg === steerDdeg && this.adapter.voiceDrive) {   // identical repeat: idempotent
          store.update('voice', { commandStatus: `STEERING ${a}°: lệnh lặp, không đổi` }); return true;
        }
        if (this.adapter.voiceDrive) {
          if (this.adapter.updateVoiceSteer(steerDdeg)) {   // moving: change the target inside the running session
            this.voiceSteerDdeg = steerDdeg; store.update('controls', { steeringAngleDeg: a });
            store.update('voice', { commandStatus: `STEERING ${a}°: cập nhật trong session đang chạy` });
            this._speak(a === 0 ? 'Đã thẳng lái.' : a < 0 ? 'Đã rẽ trái.' : 'Đã rẽ phải.');
            return true;
          }
        }
        // Stationary or running a distance mission: update steering target without propulsion or cancelling distance.
        this.voiceSteerDdeg = steerDdeg; store.update('controls', { steeringAngleDeg: a });
        if (this.adapter.canDrive?.()) this.adapter.sendDriveCommand(0, a, 'STOP');   // servo-only update (duty 0)
        const distRunning = store.getState().motionTask?.state === 'RUNNING';
        store.update('voice', { commandStatus: distRunning
          ? `STEERING ${a}°: cập nhật góc lái trong tác vụ quãng đường`
          : `STEERING ${a}°: đặt mục tiêu lái, xe đang dừng — không chạy` });
        this._speak(a === 0 ? 'Đã thẳng lái.' : a < 0 ? 'Đã rẽ trái.' : 'Đã rẽ phải.');
        return true;
      }
      // Group B: a movement command keeps the active steering target (voice override if set, else the Web slider).
      const angle = steering ? command.angleDeg
        : (this.voiceSteerDdeg != null ? this.voiceSteerDdeg / 10 : s.controls.steeringAngleDeg);
      // PWM source: Web slider (store.controls.throttlePercent), capped at 10..pwmLimit.
      // No voice-specific ceiling — the user's slider is the single source of truth.
      const throttle = steering ? 0 : Math.max(10, Math.min(this.adapter.voiceCommissioning.pwmLimit, Math.round(s.controls.throttlePercent)));
      // The installed drivetrain uses the same inverted CAN direction as the manual D-pad.
      const dir = steering ? 'STOP' : command.direction === 'FORWARD' ? 'REVERSE' : 'FORWARD';
      if (!Number.isFinite(angle) || Math.abs(angle) > 35 || !Number.isInteger(throttle) || (!steering && throttle < 10))
        return this._refuse('VOICE_SETPOINT_INVALID', 'Không thể thực hiện lệnh vì thông số không hợp lệ.');
      const running = this.adapter.voiceDrive;
      const useConfiguredPi = !steering && !velocityRequest && s.controls.configuredSpeedMode === 'VELOCITY' && Number.isFinite(s.controls.targetVelocityMps);
      const effectiveVelReq = velocityRequest ?? (useConfiguredPi ? { targetCmps: Math.round(s.controls.targetVelocityMps * 100) } : null);
      if (useConfiguredPi) {
        const rejected = this.adapter.velocityTargetRejection?.(dir, effectiveVelReq.targetCmps);
        if (rejected) return this._refuse(rejected.code, rejected.message, { target_cmps: effectiveVelReq.targetCmps });
      }
      const requestedMode = effectiveVelReq ? 'VELOCITY' : 'PWM';
      if (!steering && this._isDistanceTaskActive()) {
        return this._scheduleSafeTransition(command, recognition, 'VOICE_DRIVE: hủy tác vụ quãng đường cũ — chờ encoder xác nhận đã dừng');
      }
      if (running && !steering && running.dir === dir && running.speedMode === requestedMode) {
        if (effectiveVelReq && !running.decel) {
          if (!this.adapter.setVoiceSpeed({ mode: 'VELOCITY', targetCmps: effectiveVelReq.targetCmps }))
            return this._refuse('VOICE_VELOCITY_CONTROL_NOT_AVAILABLE', 'Không thể đặt tốc độ theo mét trên giây lúc này.');
          this.lastVelocityMps = effectiveVelReq.targetCmps / 100;
          store.update('voice', { commandStatus: `VELOCITY ${(effectiveVelReq.targetCmps / 100).toFixed(2)} m/s: cập nhật trong session đang chạy` });
          return true;
        }
        // Same direction & same mode again: never STOP/restart. Tick will read the slider live every 40 ms.
        if (running.decel) { this._clearPendingChange(); this.adapter.resumeVoiceAccel(); this.token++;
          this.desired = { direction: command.direction, dir, throttle, steerDdeg: Math.round(angle * 10), token: this.token };
          this.lastDirection = command.direction; this.resumeOk = false; this._setMotionState(command.direction); }
        store.update('voice', { commandStatus: `VOICE_DRIVE ${command.direction}: đang chạy (PWM = ${throttle}%)` });
        return true;
      }
      if (running && !steering && running.dir !== 'STOP' && (running.dir !== dir || running.speedMode !== requestedMode)) {
        // Opposite direction OR mode switch (PWM <-> VELOCITY): safely stop active session and wait for confirmed standstill.
        return this._scheduleSafeTransition(command, recognition);
      }
      if (running && steering) {
        // Group B: steering while a motion session runs -> change the steering target INSIDE the session; no stop/restart.
        const steerDdeg = Math.round(angle * 10);
        if (this.adapter.updateVoiceSteer(steerDdeg)) {
          this.voiceSteerDdeg = steerDdeg;
          store.update('controls', { steeringAngleDeg: angle });
          store.update('voice', { commandStatus: `STEERING ${angle}°: cập nhật trong session đang chạy` });
          this._speak(angle === 0 ? 'Đã thẳng lái.' : angle < 0 ? 'Đã rẽ trái.' : 'Đã rẽ phải.');
          return true;
        }
      }
      if (running && !steering) { this.desired = null; this.adapter.cancelVoiceDrive('VOICE_SUPERSEDED', true, false); } // a newer motion command replaces the session
      const name = steering ? (angle < 0 ? 'rẽ trái' : 'rẽ phải') : (command.direction === 'FORWARD' ? 'tiến lên' : 'lùi xe');
      const setpoint = { dir, throttle, steerDdeg: Math.round(angle * 10), isCurrent: recognition.isCurrent,
        ...(effectiveVelReq ? { speedMode: 'VELOCITY', targetCmps: effectiveVelReq.targetCmps } : {}) };
      const sent = this.adapter.startVoiceDrive(setpoint);
      if (!sent) return this._refuse('VOICE_LIVE_SEND_FAILED', 'Không gửi được lệnh đến xe.');
      if (effectiveVelReq) store.update('voice', { speedMode: 'VELOCITY', speedSource: velocityRequest ? 'VOICE' : 'WEB', targetSpeedMps: effectiveVelReq.targetCmps / 100 });
      else if (!steering) store.update('voice', { speedMode: 'PWM', speedSource: 'WEB' });
      this.token++;
      if (steering) {
        this.voiceSteerDdeg = Math.round(angle * 10);
        store.update('controls', { steeringAngleDeg: angle });
        this.desired = null; this.resumeOk = false;
      } else {
        this.desired = { direction: command.direction, dir, throttle, steerDdeg: Math.round(angle * 10), token: this.token };
        this.lastDirection = command.direction; this.lastVelocityMps = effectiveVelReq ? effectiveVelReq.targetCmps / 100 : null; this.resumeOk = false;
        this._setMotionState(command.direction);
      }
      store.update('voice', { activeMotionMode: command.direction ?? 'STEER', pendingMotionName: name,
        commandStatus: `VOICE_DRIVE ${name.toUpperCase()}: ĐÃ GỬI, CHỜ XÁC NHẬN TỪ STM32` });
      this._speak(`Đã nhận lệnh ${name}.`);
      return true;
    }
    const reason = command.blockers?.length ? command.blockers.join(',') : 'HARDWARE_VALIDATION_AND_SUPERVISION_REQUIRED';
    store.update('voice', { activeMotionMode: 'STOPPED' });
    return this.reject(`VOICE_MOTION_PREVIEW_ONLY: ${reason}`);
  }

  observeTelemetry(packet, fresh) {
    const session = this.adapter.voiceDrive;
    if (session?.speedMode === 'VELOCITY' && fresh && packet.velocity_state === 'RUNNING' &&
        packet.vehicle_state === (session.dir === 'REVERSE' ? 'MANUAL_REVERSE' : 'MANUAL_FORWARD') && !session.stm32RunningConfirmed) {
      session.stm32RunningConfirmed = true;
      store.update('voice', { commandStatus: 'VELOCITY: STM32 xác nhận PI đang chạy.' });
    }
    const pc = this.pendingChange;
    if (pc) {
      const s = store.getState();
      const unsafeOrRevoked = packet.is_estop === true || s.safety.isEstopActive === true ||
        s.session.isArmed !== true || s.connection.canBus !== 'ONLINE' ||
        s.connection.websocket !== 'CONNECTED' || s.voice.executionMode !== 'SUPERVISED_LIVE' ||
        !s.voice.liveConfirmed || ['FAULT', 'ESTOP', 'DISARMED'].includes(packet.vehicle_state);
      if (unsafeOrRevoked) {
        this._clearPendingChange();
        this._setMotionState(packet.is_estop || s.safety.isEstopActive ? 'ESTOP' : 'STOPPED');
        return;
      }
      // Transition needs active session ended, distance mission inactive, duty 0, and STM32 filtered stationary flag.
      if (fresh && !this.adapter.voiceDrive && !this._isDistanceTaskActive() &&
          packet.active_duty === 0 && packet.is_stationary === true) {
        this._clearPendingChange();
        if (pc.recognition?.isCurrent?.() === true) this.execute(pc.command, pc.recognition);
        else { this._setMotionState('STOPPED'); this._refuse('VOICE_SESSION_STALE', null); }
        return;
      }
    }
    const pending = store.getState().voice.pendingSafetyCommand;
    if (!pending || !fresh) return;
    if (pending === 'ESTOP' && packet.is_estop) {
      this.report('STM32_TELEMETRY_CONFIRMED', 'ESTOP');
      this._speak('Đã dừng khẩn cấp.');
    } else if (pending === 'STOP' && packet.active_duty === 0 &&
        ['COAST', 'STOP', 'IDLE', 'ESTOP'].includes(packet.motor_state)) {
      this.report('STM32_TELEMETRY_CONFIRMED', 'STOP');
      this._speak('Xe đã dừng.');
    }
  }

  /** Request TTS via the native bridge if available; silently ignores if bridge absent. */
  _speak(text) {
    if (!text) return;
    try {
      const bridge = globalThis.window?.SmartCarNativeVoice;
      if (bridge && typeof bridge.speak === 'function') bridge.speak(String(text).slice(0, 300));
    } catch (_) { /* TTS is best-effort */ }
  }

  _refuse(reason, message, details = {}) {
    if (message) this._speak(message);
    return this.reject(reason, message, details);
  }

  reject(reason, message, details = {}) {
    this.adapter.recordControlDiagnostic?.('VOICE_EXECUTION_REJECTED', { reason, ...details });
    store.update('voice', { commandStatus: message ? `${message} [${reason}]` : `TỪ CHỐI: ${reason}`, pendingSafetyCommand: null });
    return false;
  }

  report(status, command) {
    const pending = status === 'SENT_UNCONFIRMED' ? command : null;
    store.update('voice', { commandStatus: `${command}: ${status}`, pendingSafetyCommand: pending });
    return status === 'SENT_UNCONFIRMED';
  }
}

export const voiceCommandController = new VoiceCommandController();
store.subscribe('telemetry', telemetry => {
  voiceCommandController.observeTelemetry({
    motor_state: telemetry.motorState,
    vehicle_state: telemetry.vehicleState,
    velocity_state: telemetry.velocityState,
    active_duty: telemetry.activeDuty,
    is_stationary: telemetry.isStationary,
    is_estop: store.getState().safety.isEstopActive
  }, telemetry.fresh === true);
});
store.subscribe('safety', safety => {
  if (safety.isEstopActive) {
    voiceCommandController._clearPendingChange();
    voiceCommandController.observeTelemetry({ is_estop: true }, store.getState().telemetry.fresh === true);
  }
});
store.subscribe('session', session => {
  if (session.isArmed !== true) voiceCommandController._clearPendingChange();
});
store.subscribe('connection', conn => {
  if (conn.websocket !== 'CONNECTED' || conn.canBus !== 'ONLINE') voiceCommandController._clearPendingChange();
});
