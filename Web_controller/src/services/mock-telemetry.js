/**
 * Realistic Vehicle Dynamics & Telemetry Simulation Service
 * Runs in DEMO Mode when physical CAN/STM32 hardware is not connected.
 */

import { store } from '../state/store.js';

class MockTelemetryService {
  constructor() {
    this.intervalId = null;
    this.sampleRateHz = 50; // 50 Hz telematics loop
    this.dt = 1.0 / this.sampleRateHz;

    // Physical vehicle constants (from Project Specification)
    this.WHEEL_DIAMETER_M = 0.065; // 65mm
    this.WHEEL_CIRCUMFERENCE_M = Math.PI * this.WHEEL_DIAMETER_M; // ~0.2042 m
    this.PULLEY_RATIO = 20.0 / 16.0; // 1.25 gear reduction
    this.ENCODER_PPR = 11 * 4 * 18.75; // ~825 pulses per wheel turn

    // State accumulators
    this.currentVelocityMps = 0.0;
    this.totalDistanceMeters = 0.0;
    this.totalEncoderTicks = 0;
    this.batteryVoltageNominal = 12.1;
  }

  start() {
    if (this.intervalId) return;
    this.intervalId = setInterval(() => this.tick(), 1000 / this.sampleRateHz);
    store.addLog('INFO', 'SYS', 'KHỞI CHẠY MÔ PHỎNG ĐỘNG HỌC XE (DEMO PHYSICS ENGINE)');
  }

  stop() {
    if (this.intervalId) {
      clearInterval(this.intervalId);
      this.intervalId = null;
    }
  }

  tick() {
    const state = store.getState();
    if (!state.isDemoMode) return;

    // If E-Stop is engaged, lock physics to 0
    if (state.safety.isEstopActive) {
      this.currentVelocityMps = 0.0;
      store.update('telemetry', {
        speedMps: 0.0,
        speedKmh: 0.0,
        rpm: 0,
        pwmDutyPermille: 0,
        motorState: 'ESTOP'
      });
      return;
    }

    // Handle Distance Mission if active
    if (state.distanceMission.isActive) {
      this.tickDistanceMission(state);
    } else {
      this.tickManualDrive(state);
    }

    // Distance & Encoder Integration
    const deltaDistance = Math.abs(this.currentVelocityMps) * this.dt;
    this.totalDistanceMeters += deltaDistance;
    const deltaTicks = Math.round((deltaDistance / this.WHEEL_CIRCUMFERENCE_M) * this.ENCODER_PPR);
    this.totalEncoderTicks += (this.currentVelocityMps >= 0 ? deltaTicks : -deltaTicks);

    // Motor RPM Calculation (JGB37-520 rated 333 RPM)
    const wheelRps = Math.abs(this.currentVelocityMps) / this.WHEEL_CIRCUMFERENCE_M;
    const wheelRpm = wheelRps * 60.0;
    const motorRpm = Math.round(wheelRpm * this.PULLEY_RATIO);

    // Small realistic sensor noise for authenticy
    const jitter = (Math.random() - 0.5) * 0.01;
    const speedDisplayMps = Math.max(0, Math.abs(this.currentVelocityMps) + (this.currentVelocityMps !== 0 ? jitter : 0));
    const speedKmh = speedDisplayMps * 3.6;

    // Battery voltage sag under load
    const loadCurrent = (motorRpm / 333.0) * 1.8; // Up to 1.8A load
    const batteryVolts = Number((this.batteryVoltageNominal - (loadCurrent * 0.12)).toFixed(2));
    const batteryPct = Math.min(100, Math.max(10, Math.round(((batteryVolts - 9.6) / (12.6 - 9.6)) * 100)));

    let motorState = 'IDLE';
    if (this.currentVelocityMps > 0.02) motorState = 'FORWARD';
    else if (this.currentVelocityMps < -0.02) motorState = 'REVERSE';
    else if (state.controls.activeDriveCmd === 'STOP' && state.controls.isPointerHolding) motorState = 'BRAKING';

    store.update('telemetry', {
      speedMps: Number(speedDisplayMps.toFixed(2)),
      speedKmh: Number(speedKmh.toFixed(1)),
      rpm: motorRpm,
      distanceM: Number(this.totalDistanceMeters.toFixed(2)),
      encoderTicks: this.totalEncoderTicks,
      batteryVoltage: batteryVolts,
      batteryPercent: batteryPct,
      motorState
    });
  }

  tickManualDrive(state) {
    const throttle = state.controls.throttlePercent / 100.0;
    const maxSpeed = 0.55 * throttle; // Max ~0.55 m/s at 100%
    const accelRate = 0.8 * this.dt;  // 0.8 m/s^2
    const brakeRate = 2.4 * this.dt;  // Active braking

    const cmd = state.controls.activeDriveCmd;

    if (cmd === 'FORWARD') {
      if (this.currentVelocityMps < maxSpeed) {
        this.currentVelocityMps = Math.min(maxSpeed, this.currentVelocityMps + accelRate);
      }
    } else if (cmd === 'REVERSE') {
      const maxRevSpeed = -0.35 * throttle;
      if (this.currentVelocityMps > maxRevSpeed) {
        this.currentVelocityMps = Math.max(maxRevSpeed, this.currentVelocityMps - accelRate);
      }
    } else {
      // Coast or Brake to 0
      if (this.currentVelocityMps > 0) {
        this.currentVelocityMps = Math.max(0, this.currentVelocityMps - brakeRate);
      } else if (this.currentVelocityMps < 0) {
        this.currentVelocityMps = Math.min(0, this.currentVelocityMps + brakeRate);
      }
    }
  }

  tickDistanceMission(state) {
    const mission = state.distanceMission;
    const targetDist = mission.targetMeters;
    const currentProg = mission.progressMeters;
    const remaining = targetDist - currentProg;

    const maxSpeed = 0.40; // 0.4 m/s safe distance cruising
    const accel = 0.5;    // 0.5 m/s^2
    const decelDist = (this.currentVelocityMps * this.currentVelocityMps) / (2.0 * accel);

    if (remaining <= 0.02) {
      // Mission Complete
      this.currentVelocityMps = 0.0;
      store.update('distanceMission', {
        isActive: false,
        progressMeters: targetDist,
        progressPercent: 100,
        stage: 'COMPLETE'
      });
      store.addLog('INFO', 'DRIVE', `HOÀN THÀNH QUÃNG ĐƯỜNG: ${targetDist} MÉT`);
      return;
    }

    let stage = 'CRUISE';
    if (remaining <= decelDist) {
      stage = 'DECEL';
      this.currentVelocityMps = Math.max(0.08, this.currentVelocityMps - (accel * this.dt));
    } else if (this.currentVelocityMps < maxSpeed) {
      stage = 'ACCEL';
      this.currentVelocityMps = Math.min(maxSpeed, this.currentVelocityMps + (accel * this.dt));
    }

    const step = this.currentVelocityMps * this.dt;
    const newProgress = Math.min(targetDist, currentProg + step);
    const progressPercent = Math.min(100, Math.round((newProgress / targetDist) * 100));

    store.update('distanceMission', {
      progressMeters: Number(newProgress.toFixed(2)),
      progressPercent,
      stage
    });
  }
}

export const mockTelemetry = new MockTelemetryService();

