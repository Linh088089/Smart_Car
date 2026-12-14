export const CONTROL_DIAGNOSTIC_REASON = Object.freeze({
  USER_DISARM: 'USER_DISARM',
  WEBSOCKET_DISCONNECT: 'WEBSOCKET_DISCONNECT',
  WEBSOCKET_RECONNECT: 'WEBSOCKET_RECONNECT',
  WEBSOCKET_CONNECTED: 'WEBSOCKET_CONNECTED',
  WEBSOCKET_ERROR: 'WEBSOCKET_ERROR',
  WINDOW_BLUR: 'WINDOW_BLUR',
  WINDOW_FOCUS: 'WINDOW_FOCUS',
  TAB_HIDDEN: 'TAB_HIDDEN',
  TAB_VISIBLE: 'TAB_VISIBLE',
  PAGEHIDE: 'PAGEHIDE',
  TELEMETRY_TIMEOUT: 'TELEMETRY_TIMEOUT',
  ARM_ACK_TIMEOUT: 'ARM_ACK_TIMEOUT',
  OWNER_SESSION_REVOKED: 'OWNER_SESSION_REVOKED',
  WEB_DISARM_WS_TX: 'WEB_DISARM_WS_TX',
  STM32_ARM_LOST: 'STM32_ARM_LOST',
  DRIVE_FRESHNESS_WATCHDOG: 'DRIVE_FRESHNESS_WATCHDOG',
  CAN_FAULT: 'CAN_FAULT',
  TELEMETRY_FAULT: 'TELEMETRY_FAULT',
  TELEMETRY_STALE: 'TELEMETRY_STALE',
  ARM_REQUEST: 'ARM_REQUEST',
  DRIVE_HOLD_START: 'DRIVE_HOLD_START',
  DRIVE_HOLD_END: 'DRIVE_HOLD_END',
  POINTER_DOWN: 'POINTER_DOWN',
  POINTER_UP: 'POINTER_UP',
  POINTER_CANCEL: 'POINTER_CANCEL',
  POINTER_LOST_CAPTURE: 'POINTER_LOST_CAPTURE',
  DRIVE_FIRST_TX: 'DRIVE_FIRST_TX',
  STOP_TX: 'STOP_TX',
  STM32_ARM_CONFIRMED: 'STM32_ARM_CONFIRMED',
  ESP32_STATUS_REASON: 'ESP32_STATUS_REASON',
  ESP32_COMMAND_REJECT: 'ESP32_COMMAND_REJECT',
  OWNER_SESSION_CONFIRMED: 'OWNER_SESSION_CONFIRMED',
  RELEASE_CONTROL: 'RELEASE_CONTROL',
  CONTROL_GATE_DISARM: 'CONTROL_GATE_DISARM',
  WEBSOCKET_BACKPRESSURE: 'WEBSOCKET_BACKPRESSURE',
  RECONNECT_CLAIM_SENT: 'RECONNECT_CLAIM_SENT'
});

export function createControlDiagnosticEvent(eventId, code, details = {}, monotonicMs = 0) {
  return {
    event_id: eventId >>> 0,
    code,
    monotonic_ms: Number.isFinite(monotonicMs) ? monotonicMs : 0,
    details: details && typeof details === 'object' ? { ...details } : {}
  };
}

export function appendControlDiagnosticEvent(events, event, capacity = 48) {
  const next = Array.isArray(events) ? events.slice() : [];
  next.push(event);
  if (next.length > capacity) next.splice(0, next.length - capacity);
  return next;
}

const PRIVATE_DETAIL_KEY = /(token|secret|password|authorization|cookie|credential|api.?key|url|host|ssid|ip|address)/i;

export function createDiagnosticExport(events, exportedAt = new Date().toISOString()) {
  const safeEvents = (Array.isArray(events) ? events : []).slice(-48).map(event => {
    const details = {};
    for (const [key, value] of Object.entries(event?.details || {})) {
      if (PRIVATE_DETAIL_KEY.test(key)) continue;
      if (typeof value === 'string' && /(https?:\/\/|wss?:\/\/|\b\d{1,3}(?:\.\d{1,3}){3}\b)/i.test(value)) continue;
      if (value == null || typeof value === 'number' || typeof value === 'boolean') details[key] = value;
      else if (typeof value === 'string' && value.length <= 256) details[key] = value;
      else if (Array.isArray(value)) details[key] = value.slice(0, 32).filter(item =>
        item == null || typeof item === 'number' || typeof item === 'boolean' ||
        (typeof item === 'string' && item.length <= 64 && !/(https?:\/\/|wss?:\/\/|\b\d{1,3}(?:\.\d{1,3}){3}\b)/i.test(item)));
    }
    return { event_id: event?.event_id ?? 0, code: event?.code ?? 'UNKNOWN',
      monotonic_ms: Number.isFinite(event?.monotonic_ms) ? event.monotonic_ms : 0, details };
  });
  return { schema: 'smart-car-control-diagnostics-v1', exported_at: exportedAt, events: safeEvents };
}
