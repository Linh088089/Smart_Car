/**
 * Data Formatting Helpers for Telemetry Display
 */

export const Formatters = {
  speed(valMps, unit = 'm/s') {
    if (unit === 'km/h') {
      return (valMps * 3.6).toFixed(1);
    }
    return valMps.toFixed(2);
  },

  distance(meters) {
    if (!Number.isFinite(meters)) return '—';
    if (meters >= 1000) {
      return (meters / 1000).toFixed(3) + ' km';
    }
    return meters.toFixed(2) + ' m';
  },

  angle(deg) {
    if (!Number.isFinite(deg)) return '—';
    const sign = deg > 0 ? '+' : '';
    return `${sign}${deg.toFixed(1)}°`;
  },

  voltage(volts) {
    if (!Number.isFinite(volts)) return 'Chưa đo';
    return `${volts.toFixed(1)} V`;
  },

  rpm(val) {
    if (!Number.isFinite(val)) return '—';
    return Math.round(val).toLocaleString();
  }
};

