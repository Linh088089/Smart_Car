/**
 * Bidirectional Experimental PWM <-> Velocity Lookup Table (V6.4.3)
 *
 * Source: release/evidence_groupD_v6_pwm_characterization/pwm_velocity_summary.csv
 * (60 sessions, 5,324 steady-state samples on Group D V6, 1320 CPR, 0.1237597 mm/tick).
 * Exact full-precision coefficients matching SMART_CAR_STM32/src/speed/speed_controller.c.
 */

export const PWM_MIN_PCT = 10;
export const PWM_MAX_PCT = 100;
export const PI_DUTY_CEILING_PCT = 95;
export const PI_MIN_MPS = 0.07;
export const PI_MAX_MPS = 0.90;

/** Physical FORWARD (CAN dir=2) measured steady-state mean velocity (m/s) vs PWM (%). */
export const FORWARD_LUT = Object.freeze([
  Object.freeze({ pwm: 10, mps: 0.06894265232974911 }),
  Object.freeze({ pwm: 20, mps: 0.16609386281588448 }),
  Object.freeze({ pwm: 30, mps: 0.26058483754512635 }),
  Object.freeze({ pwm: 40, mps: 0.3548571428571428 }),
  Object.freeze({ pwm: 50, mps: 0.4530425531914894 }),
  Object.freeze({ pwm: 60, mps: 0.5458781362007169 }),
  Object.freeze({ pwm: 70, mps: 0.6456441281138791 }),
  Object.freeze({ pwm: 80, mps: 0.7359283154121864 }),
  Object.freeze({ pwm: 90, mps: 0.820735632183908 }),
  Object.freeze({ pwm: 100, mps: 0.9111875 })
]);

/**
 * Physical REVERSE (CAN dir=1) measured steady-state mean velocity (m/s) vs PWM (%).
 * PWM 10% and 20% measured 0.0 m/s (NO_ROTATION dead-zone).
 */
export const REVERSE_LUT = Object.freeze([
  Object.freeze({ pwm: 10, mps: 0.0, deadZone: true }),
  Object.freeze({ pwm: 20, mps: 0.0, deadZone: true }),
  Object.freeze({ pwm: 30, mps: 0.24789723320158102 }),
  Object.freeze({ pwm: 40, mps: 0.41357528957528955 }),
  Object.freeze({ pwm: 50, mps: 0.5439541984732825 }),
  Object.freeze({ pwm: 60, mps: 0.6320846153846154 }),
  Object.freeze({ pwm: 70, mps: 0.7078949416342412 }),
  Object.freeze({ pwm: 80, mps: 0.749023346303502 }),
  Object.freeze({ pwm: 90, mps: 0.7596459143968872 }),
  Object.freeze({ pwm: 100, mps: 0.8845000000000001 })
]);

function normalizeDir(direction) {
  if (direction === 'REVERSE') return { dir: 'REVERSE', isForwardReference: false, table: REVERSE_LUT };
  if (direction === 'FORWARD') return { dir: 'FORWARD', isForwardReference: false, table: FORWARD_LUT };
  return { dir: 'FORWARD', isForwardReference: true, table: FORWARD_LUT };
}

function interpolatePwmToMps(table, pwm) {
  if (pwm <= table[0].pwm) return table[0].mps;
  const last = table[table.length - 1];
  if (pwm >= last.pwm) return last.mps;
  for (let i = 1; i < table.length; i += 1) {
    const lo = table[i - 1];
    const hi = table[i];
    if (pwm <= hi.pwm) {
      const span = hi.pwm - lo.pwm;
      if (span <= 0) return hi.mps;
      const t = (pwm - lo.pwm) / span;
      return lo.mps + t * (hi.mps - lo.mps);
    }
  }
  return last.mps;
}

export const FORWARD_PI_CEILING_MPS = interpolatePwmToMps(FORWARD_LUT, PI_DUTY_CEILING_PCT);
export const REVERSE_PI_CEILING_MPS = interpolatePwmToMps(REVERSE_LUT, PI_DUTY_CEILING_PCT);

export function clampSliderVelocityMps(mps) {
  if (!Number.isFinite(mps)) return PI_MIN_MPS;
  const rounded = Math.round(mps * 100) / 100;
  return Math.max(PI_MIN_MPS, Math.min(PI_MAX_MPS, rounded));
}

export function clampSliderPwmPct(pwm) {
  if (!Number.isFinite(pwm)) return PWM_MIN_PCT;
  return Math.max(PWM_MIN_PCT, Math.min(PWM_MAX_PCT, Math.round(pwm)));
}

/**
 * Piecewise-linear experimental PWM (%) -> velocity (m/s).
 * Never invents positive velocity in the reverse 10-20% dead-zone and never hides clamping.
 */
export function pwmToVelocity(pwmPct, direction = null) {
  const { dir, isForwardReference, table } = normalizeDir(direction);
  const clampedPwm = Math.max(PWM_MIN_PCT, Math.min(PWM_MAX_PCT, Number(pwmPct)));
  const piCeilingMps = dir === 'REVERSE' ? REVERSE_PI_CEILING_MPS : FORWARD_PI_CEILING_MPS;

  if (!Number.isFinite(clampedPwm)) {
    return {
      pwmPct: PWM_MIN_PCT, velocityMps: 0, direction: dir, isForwardReference,
      deadZone: true, inTransitionZone: false,
      sliderVelocityMps: PI_MIN_MPS, sliderClamped: true,
      exceedsPiCeiling: false, piCeilingMps
    };
  }

  // Reverse dead-zone: PWM 10-20% produced 0.0 m/s NO_ROTATION in actual measurements.
  if (dir === 'REVERSE' && clampedPwm <= 20) {
    return {
      pwmPct: clampedPwm, velocityMps: 0.0, direction: dir, isForwardReference,
      deadZone: true, inTransitionZone: false,
      sliderVelocityMps: PI_MIN_MPS, sliderClamped: true,
      exceedsPiCeiling: false, piCeilingMps
    };
  }

  const velocityMps = interpolatePwmToMps(table, clampedPwm);
  const inTransitionZone = dir === 'REVERSE' && clampedPwm > 20 && clampedPwm < 30;
  const sliderVelocityMps = clampSliderVelocityMps(velocityMps);
  const sliderClamped = velocityMps < PI_MIN_MPS - 1e-6 || velocityMps > PI_MAX_MPS + 1e-6;
  const exceedsPiCeiling = velocityMps > piCeilingMps + 1e-6;

  return {
    pwmPct: clampedPwm,
    velocityMps,
    direction: dir,
    isForwardReference,
    deadZone: false,
    inTransitionZone,
    sliderVelocityMps,
    sliderClamped,
    exceedsPiCeiling,
    piCeilingMps
  };
}

/**
 * Inverse piecewise-linear experimental velocity (m/s) -> estimated equivalent PWM (%).
 * Safely skips flat dead-zone segments (dmps == 0) and reports PI 95% saturation risk.
 */
export function velocityToPwm(velocityMps, direction = null) {
  const { dir, isForwardReference, table } = normalizeDir(direction);
  const v = Number(velocityMps);
  const piCeilingMps = dir === 'REVERSE' ? REVERSE_PI_CEILING_MPS : FORWARD_PI_CEILING_MPS;

  if (!Number.isFinite(v) || v <= 0) {
    return {
      velocityMps: 0, pwmPct: PWM_MIN_PCT, rawPwmPct: PWM_MIN_PCT,
      direction: dir, isForwardReference,
      piSaturationRisk: false, piCeilingMps,
      belowMeasuredMin: true, exceedsMeasuredMax: false
    };
  }

  // First non-zero measured knot (PWM 10% for forward, PWM 30% for reverse).
  let firstMovingIdx = 0;
  while (firstMovingIdx < table.length && table[firstMovingIdx].mps <= 0) firstMovingIdx += 1;
  const firstMoving = table[firstMovingIdx];
  const last = table[table.length - 1];

  let rawPwmPct;
  let belowMeasuredMin = false;
  let exceedsMeasuredMax = false;

  if (v < firstMoving.mps) {
    belowMeasuredMin = true;
    if (firstMovingIdx > 0) {
      // Reverse: interpolate conservatively between the end of the dead-zone (20%, 0 m/s) and 30% (0.2479 m/s).
      const prev = table[firstMovingIdx - 1];
      const t = v / firstMoving.mps;
      rawPwmPct = prev.pwm + t * (firstMoving.pwm - prev.pwm);
    } else {
      // Forward below 10% knot (0.0689 m/s): stay at minimum 10% without extrapolating below hardware minimum.
      rawPwmPct = firstMoving.pwm;
    }
  } else if (v >= last.mps) {
    exceedsMeasuredMax = v > last.mps + 1e-6;
    rawPwmPct = last.pwm;
  } else {
    rawPwmPct = last.pwm;
    for (let i = Math.max(1, firstMovingIdx); i < table.length; i += 1) {
      const lo = table[i - 1];
      const hi = table[i];
      const dmps = hi.mps - lo.mps;
      if (dmps <= 1e-9) continue; // Guard against flat LUT segments
      if (v <= hi.mps) {
        const t = (v - lo.mps) / dmps;
        rawPwmPct = lo.pwm + t * (hi.pwm - lo.pwm);
        break;
      }
    }
  }

  const pwmPct = clampSliderPwmPct(rawPwmPct);
  const piSaturationRisk = v > piCeilingMps + 1e-6 || rawPwmPct > PI_DUTY_CEILING_PCT + 1e-6;

  return {
    velocityMps: v,
    pwmPct,
    rawPwmPct,
    direction: dir,
    isForwardReference,
    piSaturationRisk,
    piCeilingMps,
    belowMeasuredMin,
    exceedsMeasuredMax
  };
}

/**
 * Determine active physical direction ('FORWARD' | 'REVERSE') or null when stationary/unselected.
 * Preserves the hardware wire mapping: CAN/protocol 'REVERSE' = physical FORWARD, 'FORWARD' = physical REVERSE.
 */
export function resolvePhysicalDirection(state, wsAdapter = null) {
  const wireDir = wsAdapter?.activeDistanceMission?.dir
    || wsAdapter?.voiceDrive?.dir
    || (state?.controls?.activeDriveCmd !== 'STOP' ? state?.controls?.activeDriveCmd : null);
  if (wireDir === 'REVERSE') return 'FORWARD';
  if (wireDir === 'FORWARD') return 'REVERSE';
  const vs = state?.telemetry?.vehicleState;
  if (vs === 'MANUAL_REVERSE') return 'FORWARD';
  if (vs === 'MANUAL_FORWARD') return 'REVERSE';
  return null;
}
