/**
 * Centralized State Management Store (Pub-Sub Architecture)
 * Smart Car Control System - Automotive Cockpit
 */

class CockpitStore {
  constructor() {
    this.subscribers = new Map();
    this.state = {
      isDemoMode: true,
      commandMode: 'MANUAL', // MANUAL or VOICE; one active command source at a time.
      
      session: { armSource: '', disarmSource: '', firstArmLossCause: null, clientId: 0, controllerId: 0, isController: false, isArmed: false, armPending: false, lastError: '', lastWebDisarmSource: '', lastWebDisarmDiagnostic: null, controlDiagnostics: [], armIntent: false, armInhibit: null, armState: 'DISARMED' },
      // Hardware and Link Status
      connection: {
        esp32Wifi: 'ONLINE', // In DEMO: ONLINE
        canBus: 'ONLINE',    // In DEMO: ONLINE (Simulated)
        stm32: 'ONLINE',     // In DEMO: ONLINE (Simulated)
        safetyStatus: 'UNKNOWN',
        motionReadiness: 'NOT READY',
        motionReadinessReason: 'Chưa có telemetry',
        websocket: 'DISCONNECTED', // Explicitly DISCONNECTED when not on real ws
        latencyMs: 24,
        lastHeartbeatTick: Date.now()
      },

      // Vehicle Telemetry
      telemetry: {
        speedMps: 0.0,
        speedKmh: 0.0,
        rpm: 0,
        distanceM: 0.0,
        encoderTicks: 0,
        batteryVoltage: 12.1,
        batteryPercent: 88,
        systemCounter: null,
        isStationary: null,
        voicePresence: false,
        voiceMaxMs: 1000,
        pwmDutyPermille: 0, // 0 to 1000
        motorState: 'IDLE', // 'IDLE', 'FORWARD', 'REVERSE', 'BRAKING', 'ESTOP'
        temperatureC: 28.5
      },

      // Driver Commands & Actuators
      controls: {
        throttlePercent: 40,
        configuredSpeedMode: 'PWM', // 'PWM' (default at startup) or 'VELOCITY' (explicitly selected)
        targetVelocityMps: 0.35,    // Synchronized velocity slider value (0.07..0.90 m/s, step 0.01)
        estimatedVelocityMps: 0.3548571428571428, // Raw LUT-derived estimate when configuredSpeedMode === 'PWM'
        estimatedPwmPct: 40,        // Raw inverse-LUT estimate when configuredSpeedMode === 'VELOCITY'
        speedEstimateDir: null,     // null = forward reference, 'FORWARD', or 'REVERSE'
        speedSyncWarning: '',       // Dead-zone / PI 95% ceiling / pending notice
        steeringAngleDeg: 0.0, // -35 to +35 deg
        activeDriveCmd: 'STOP',
        isPointerHolding: false
      },

      // Safety & Emergency Stop
      safety: {
        isEstopActive: false,
        faultReason: null,
        faultClearStatus: '',
        faultClearMask: 0,
        faultClearReason: '',
        watchdogTimeoutCount: 0
      },

      // Distance Mission Profile (Trapezoidal Execution)
      distanceMission: {
        isActive: false,
        targetMeters: 0.0,
        progressMeters: 0.0,
        progressPercent: 0,
        stage: 'IDLE' // 'ACCEL', 'CRUISE', 'DECEL', 'COMPLETE'
      },

      motionTask: {
        source: 'STALE', state: 'STALE', sequence: null, reason: null,
        progressPermille: null, speedMms: null, fresh: false
      },

      // Voice Assistant State
      voice: {
        status: 'IDLE', // 'IDLE', 'LISTENING', 'PROCESSING', 'RECOGNIZED', 'ERROR'
        transcript: '',
        parsedCommand: null,
        errorMessage: '',
        commandStatus: '',
        pendingSafetyCommand: null,
        sessionId: 0,
        eventSequence: 0,
        targetSpeedMps: null,      // selected velocity; never a default for Group A PWM
        activeMotionMode: 'STOPPED',
        requestedPwm: null,       // PWM target of the running voice session (live Web slider)
        requestedSteerDdeg: null,  // Steering target of the running session (Group B)
        appliedPwmCommand: null,  // PWM being commanded after ramp (a command, NOT telemetry)
        speedMode: 'PWM', speedSource: 'WEB',
        desiredMotion: 'STOPPED',
        nativeModelStatus: 'UNKNOWN',
        nativePermission: 'UNKNOWN',
        executionMode: 'PREVIEW_ONLY',
        liveConfirmed: false,
        liveDeadlineAt: 0,
        liveRejectReason: '',
        interim: false,
        latency: null
      },

      // System Event Logs
      logs: []
    };
  }

  getState() {
    return this.state;
  }

  subscribe(key, callback) {
    if (!this.subscribers.has(key)) {
      this.subscribers.set(key, new Set());
    }
    this.subscribers.get(key).add(callback);
    return () => this.subscribers.get(key).delete(callback);
  }

  notify(key, value) {
    if (this.subscribers.has(key)) {
      this.subscribers.get(key).forEach(cb => cb(value, this.state));
    }
    // Global subscriber for state inspectors
    if (this.subscribers.has('*')) {
      this.subscribers.get('*').forEach(cb => cb(key, value, this.state));
    }
  }

  update(key, partialOrValue) {
    if (typeof partialOrValue === 'object' && partialOrValue !== null && !Array.isArray(partialOrValue)) {
      const prev = this.state[key];
      // No-op update (every field identical): nothing to repaint and nobody's input changed, so skip the notify
      // fan-out. Authoritative processing lives in the adapter, not in subscribers, so safety logic is unaffected.
      if (prev && typeof prev === 'object' && !Array.isArray(prev) &&
          Object.keys(partialOrValue).every(k => Object.is(prev[k], partialOrValue[k]))) return;
      this.state[key] = { ...prev, ...partialOrValue };
    } else {
      this.state[key] = partialOrValue;
    }
    this.notify(key, this.state[key]);
  }

  addLog(level, category, message) {
    const time = new Date().toLocaleTimeString('vi-VN', { hour12: false });
    const logItem = {
      id: Date.now() + Math.random().toString(36).substr(2, 4),
      time,
      level, // 'INFO', 'WARN', 'ERR'
      category, // 'CAN', 'WIFI', 'DRIVE', 'VOICE', 'ESTOP'
      message
    };
    this.state.logs.unshift(logItem);
    if (this.state.logs.length > 50) this.state.logs.pop();
    this.notify('logs', this.state.logs);
  }

  triggerEStop(reason = 'NGƯỜI DÙNG KÍCH HOẠT E-STOP') {
    this.update('safety', { isEstopActive: true, faultReason: reason });
    this.update('controls', { activeDriveCmd: 'STOP' });
    this.update('distanceMission', { isActive: false, stage: 'IDLE' });
    if (this.state.isDemoMode) this.update('telemetry', { motorState: 'ESTOP', speedMps: 0.0, speedKmh: 0.0, rpm: 0 });
    this.addLog('ERR', 'ESTOP', `DỪNG KHẨN CẤP: ${reason}`);
  }

  resetEStop() {
    if (!this.state.isDemoMode) return; // Hardware latch clears only through confirmed telemetry.
    this.update('safety', { isEstopActive: false, faultReason: null });
    this.update('telemetry', { motorState: 'IDLE' });
    this.addLog('INFO', 'ESTOP', 'ĐÃ RESET TRẠNG THÁI KHẨN CẤP. HỆ THỐNG SẴN SÀNG.');
  }
}

export const store = new CockpitStore();

