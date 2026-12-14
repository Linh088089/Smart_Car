/**
 * Command Safety Validator & Parameter Clamping
 */

export const CommandValidator = {
  // Servo mechanical angle constraint (-35 deg to +35 deg)
  clampSteeringAngle(angle) {
    const val = parseFloat(angle);
    if (isNaN(val)) return 0.0;
    return Math.max(-35.0, Math.min(35.0, val));
  },

  // Motor throttle constraint (0% to 100%)
  clampThrottle(throttle) {
    const val = parseInt(throttle, 10);
    if (isNaN(val)) return 40;
    return Math.max(0, Math.min(100, val));
  },

  // Distance mission parameter constraint (0.1m to 25.0m)
  validateDistance(meters) {
    const val = parseFloat(meters);
    if (isNaN(val) || val <= 0) {
      return { valid: false, error: 'Quãng đường phải là số dương lớn hơn 0!' };
    }
    if (val < 0.1) {
      return { valid: false, error: 'Quãng đường tối thiểu là 0.1 mét.' };
    }
    if (val > 25.0) {
      return { valid: false, error: 'Quãng đường tối đa trong một lần chạy là 25.0 mét!' };
    }
    return { valid: true, value: Number(val.toFixed(2)) };
  }
};

