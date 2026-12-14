/** Task 08 transport: explicit ARM, no queued/replayed motion, physical hold only. */
import { store } from '../state/store.js';
import { NativeSocket, nativeWsAvailable } from './native-socket.js';
import { CONTROL_DIAGNOSTIC_REASON, createControlDiagnosticEvent, appendControlDiagnosticEvent } from './control-diagnostics.js';
import { pwmToVelocity, velocityToPwm, PI_DUTY_CEILING_PCT } from './speed-lut.js';

const WS_BACKPRESSURE_HIGH_WATER_BYTES = 1024;
const WS_DRIVE_BACKPRESSURE_TIMEOUT_MS = 120;
const WS_IDLE_BACKPRESSURE_TIMEOUT_MS = 350;
const DRIVE_REFRESH_MS = 40;
const VOICE_REFRESH_TIMEOUT_MS = 150;
/**
 * ESP32 REJECT reasons that only mean "this single command was not applied" (late, duplicate, superseded, ordering).
 * They never indicate a safety condition, so they must NOT revoke control ownership, ARM or the voice authorisation.
 * Anything not listed here (CAN_*, TELEMETRY_STALE, *_FAULT, ESTOP_*, NOT_ARMED_READY, NOT_CONTROLLER, ...) keeps the
 * original behaviour: cancel control.
 */
/** Vietnamese, human-readable reason for every way the operator authorisation can be withdrawn. */
// Duty CEILING sent with a VELOCITY request (aligned with shared/velocity_envelope.h VELOCITY_DUTY_CEILING_PCT = 95%).
export const VELOCITY_DUTY_CEILING_PCT = 95;

export const REVOKE_REASON_VI = Object.freeze({
  STOP:'Dừng thủ công',VOICE_VELOCITY_LOST:'Bộ điều tốc không còn sẵn sàng',MANUAL_OVERRIDE:'Điều khiển tay',VOICE_LIVE_DISABLED:'Thu hồi quyền',
  VOICE_INTERLOCK_LOST:'Mất điều kiện an toàn',VOICE_PRESENCE_LOST:'Mất tín hiệu hiện diện',
  VOICE_PRESENCE_REQUIRED:'Cần tín hiệu hiện diện',VOICE_REFRESH_TIMEOUT:'Gián đoạn >150 ms',
  TRANSPORT_RESET:'Reconnect WebSocket',WEBSOCKET_ERROR:'Lỗi WebSocket',DISCONNECTED:'Mất kết nối',
  STALE:'Telemetry cũ',OWNER_LOST:'Mất quyền CLAIM',TELEMETRY_STALE:'Telemetry cũ',
  VEHICLE_FAULT:'Xe báo lỗi',VEHICLE_NOT_READY:'Xe không ARM',VOICE_RECOGNITION_ERROR:'Lỗi ASR',
  VOICE_PAGE_HIDDEN:'App bị ẩn',VOICE_MODE_CHANGED:'Đổi chế độ',VOICE_SESSION_STOPPED:'Tắt micro',
  ESP32_COMMAND_REJECTED:'ESP32 từ chối',websocket_disconnect:'Mất kết nối',
  web_telemetry_timeout:'Telemetry timeout 350 ms',arm_ack_timeout:'ARM không xác nhận'
});
export const DISTANCE_SPEED_REJECT_VI = Object.freeze({
  NOT_ACTIVE: 'Tác vụ không còn hoạt động',
  SEQ_MISMATCH: 'Lệch mã tác vụ',
  CUTOFF_LATCHED: 'Đã cắt động cơ (cutoff)',
  INVALID_PARAM: 'Thông số ngoài giới hạn',
  STOPPING_BOUNDARY: 'Gần điểm dừng an toàn',
  NOT_CALIBRATED: 'Chưa đủ điều kiện điều tốc'
});
const DISTANCE_SPEED_ACK_TIMEOUT_MS = 1000;
const BENIGN_SINGLE_COMMAND_REJECTS = new Set([
  'COMMAND_EXPIRED', 'STALE_SEQUENCE', 'VOICE_COMMAND_EXPIRED', 'VOICE_SESSION_MISMATCH',
  'VOICE_NEW_CONFIRMATION_REQUIRED', 'VOICE_STOP_REQUIRED', 'OPPOSITE_DIRECTION_STOPPED',
  'NO_ACTIVE_DISTANCE_MISSION', 'STALE_MOTION_SEQUENCE',
  'DRIVE_TIMEOUT' // v5: ESP32 already stopped the burst with keep-ARM; treat as normal burst end, not a safety event
]);

export class WebSocketAdapter {
  constructor({ voiceCommissioning = {}, monotonicNow = () => performance.now() } = {}) {
    this.ws = null;
    this.url = typeof location !== 'undefined' && location.protocol.startsWith('http')
      ? `${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws` : 'ws://192.168.4.1/ws';
    this.reconnectTimer = null; this.pingInterval = null; this.driveInterval = null;
    this.lastTelemetry = 0; this.lastPingSent = 0; this.isManualClosed = false;
    this.clientId = 0; this.seq = 0; this.holdActive = false; this.armRequested = false;
    this.armedByUser = false; this.armRequestTime = 0; this.lastSteer = 0;
    this.firstArmLossCause = null; this._armCtx = null;
    // armIntent: operator wants ARM (persists through rejects/jitter); armInhibit: why it's blocked.
    this.armIntent = false; this.armInhibit = null;
    // P0-B: snapshot whether operator held CLAIM before an unexpected disconnect, so CONN_STATUS
    // can re-send CLAIM_CONTROL on reconnect. Never auto re-arms. Only set for non-manual disconnects.
    this._hadControlBeforeReconnect = false;
    this.backpressureSince = 0;
    this.lastDriveSentAt = 0;
    this.firstWebDisarmDiagnostic = null;
    this.lastObservedFaultFlags = null;
    this.lastObservedTelemetryState = null;
    this.lastObservedTelemetryFresh = false;
    this.lastObservedStatusError = '';
    this.pendingFaultClear = null;
    this.controlDiagnosticSeq = 0;
    this.driveTxLoggedForHold = false;
    this.lastDriveMonotonicMs = null;
    this.everConnected = false;
    this.voiceDrive = null;
    this.activeDistanceMission = null;
    this.pendingDistanceSpeedUpdate = null;
    this.voiceEpoch = 0;
    this.monotonicNow = monotonicNow;
    // Group B v3: an ordinary voice session is LATCHED - it has no fixed total duration. It lives as long as fresh frames can be
    // sent under valid authorisation (ownership, ARM, telemetry/CAN freshness, no fault). durationMs is only the legacy
    // single-burst length used when latched mode is off; sustainedMs is accepted for compatibility but no longer a cap.
    // rampUp/rampDown: duty % change per 40 ms frame (0 = no ramp).
    const { approved = false, pwmLimit = null, durationMs = 1000, latched = true, rampUp = 0, rampDown = 0 } = voiceCommissioning;
    this.voiceCommissioning = Object.freeze({ approved, pwmLimit, durationMs, latched: latched === true, rampUp, rampDown });
  }
  /**
   * ARM Stability v2: the ONLY writer of armIntent / armedByUser / armInhibit and of the session ARM fields.
   * event.type: HARDWARE_ARMED | ARM_REQUEST | ARM_ACK_TIMEOUT | ALL_CLEAR | FAULT_CLEARED |
   *   USER_DISARM | ESTOP | HARDWARE_DISARMED | OWNERSHIP_LOST | COMM_LOST | MOTION_INHIBITED | DRIVE_TIMEOUT | CAN_FAULT | RECONNECT
   * event.reason: armInhibit label (omit to leave it unchanged); event.clearIntent: genuine latching safety condition.
   * The first loss cause of an episode is recorded once and never overwritten by downstream consequences.
   */
  _applyArmTransition(event) {
    const { type, reason, clearIntent = false, ctx } = event;
    const wasArmed = this.armedByUser, wasIntent = this.armIntent;
    const user = type === 'USER_DISARM' || type === 'ESTOP';
    const loss = ['USER_DISARM', 'ESTOP', 'HARDWARE_DISARMED', 'OWNERSHIP_LOST', 'COMM_LOST', 'MOTION_INHIBITED', 'DRIVE_TIMEOUT', 'CAN_FAULT'].includes(type);
    if (type === 'HARDWARE_ARMED') { this.armedByUser = true; this.armInhibit = null; this.firstArmLossCause = null; }
    else if (type === 'ARM_REQUEST') { this.armIntent = true; this.armInhibit = null; this.armedByUser = false; this.firstArmLossCause = null; }
    else if (type === 'ARM_ACK_TIMEOUT') { if (this.armIntent) this.armInhibit = 'arm_ack_timeout'; }
    else if (type === 'ALL_CLEAR' || type === 'FAULT_CLEARED') { if (this.armIntent) this.armInhibit = null; }
    else if (user) { this.armIntent = false; this.armInhibit = null; this.armedByUser = false; }
    else {   // inhibiting events: motion authority ends, operator intent is preserved unless a latching safety condition says otherwise
      this.armedByUser = false;
      if (clearIntent) this.armIntent = false;
      if (reason !== undefined && this.armIntent) this.armInhibit = reason;
    }
    if (loss && (wasArmed || wasIntent) && !this.firstArmLossCause)
      this.firstArmLossCause = { type, reason: reason ?? null, source: event.source ?? null, t: Date.now() };
    if (type === 'USER_DISARM' && event.source === 'user_disarm') this.firstArmLossCause = null;
    if (ctx) this._armCtx = ctx;
    const c = this._armCtx || {};
    const armState = c.estop ? 'EMERGENCY_STOP' : c.fault ? 'FAULT'
      : this.armedByUser ? 'ARMED_READY' : this.armIntent ? 'ARM_INHIBITED' : 'DISARMED';
    const patch = { armIntent: this.armIntent, armInhibit: this.armIntent ? this.armInhibit : null, armState,
      firstArmLossCause: this.firstArmLossCause };
    if (loss) { patch.disarmSource = user ? 'user_explicit' : type === 'HARDWARE_DISARMED' || type === 'CAN_FAULT' || type === 'DRIVE_TIMEOUT' ? 'hardware_fault' : type === 'OWNERSHIP_LOST' ? 'ownership_lost' : 'comm_lost'; }
    if (type === 'HARDWARE_ARMED') { patch.armSource = 'hardware'; patch.disarmSource = ''; }
    else if (type === 'ARM_REQUEST') patch.armSource = 'user';
    else if (loss) patch.armSource = user ? 'user' : type === 'MOTION_INHIBITED' || type === 'COMM_LOST' ? 'timeout' : 'fault';
    store.update('session', patch);
  }
  armCause() { return this.firstArmLossCause; }
  recordControlDiagnostic(code, details = {}) {
    const state = store.getState();
    const last = state.session.controlDiagnostics || [];
    const monotonic = typeof performance !== 'undefined' && Number.isFinite(performance.now())
      ? performance.now() : Date.now();
    const event = createControlDiagnosticEvent(++this.controlDiagnosticSeq, code, {
      controller_id: state.session.controllerId || this.clientId || 0,
      websocket_state: this.ws?.readyState ?? -1,
      buffered_amount: Number(this.ws?.bufferedAmount) || 0,
      can_state: state.connection.canBus,
      vehicle_state: state.telemetry.vehicleState,
      armed_ui: !!state.session.isArmed,
      drive_hold_active: !!this.holdActive,
      last_drive_monotonic_ms: this.lastDriveMonotonicMs,
      last_drive_age_ms: this.lastDriveMonotonicMs == null ? null : Math.max(0, monotonic - this.lastDriveMonotonicMs),
      ...details
    }, monotonic);
    store.update('session', { controlDiagnostics: appendControlDiagnosticEvent(last, event, 48) });
    const safeDetails = JSON.stringify(event.details).replace(/[&<>"']/g, ch => ({
      '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
    })[ch]);
    store.addLog('INFO', 'CONTROL-DIAG', `#${event.event_id} +${Math.round(event.monotonic_ms)}ms ${code} ${safeDetails}`);
    return event;
  }
  connect(url = null) {
    if (store.getState().isDemoMode) return false;
    const reconnecting = this.everConnected || !!this.ws;
    if (reconnecting) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_RECONNECT, { url: url || this.url });
    if (url) this.url = url;
    this.disconnect(false); this.isManualClosed = false;
    store.update('connection', { websocket: 'CONNECTING', esp32Wifi: 'OFFLINE', dataState: 'DISCONNECTED' });
    try {
      // Inside the Android app the WebView cannot reach the Internet-less ESP32 AP; use the restricted native socket.
      const socket = nativeWsAvailable() ? new NativeSocket() : new WebSocket(this.url); this.ws = socket;
      socket.onopen = () => { if (this.ws === socket) this.handleOpen(); };
      socket.onmessage = e => { if (this.ws === socket) this.handleMessage(e); };
      socket.onclose = e => { if (this.ws === socket) this.handleClose(e); };
      socket.onerror = () => { if (this.ws === socket) this.handleError(); };
      return true;
    } catch { this.handleError(); return false; }
  }
  clearTimers() {
    this.cancelVoiceDrive('TRANSPORT_RESET', false);
    clearTimeout(this.reconnectTimer); clearInterval(this.pingInterval); clearInterval(this.driveInterval);
    this.reconnectTimer = this.pingInterval = this.driveInterval = null;
  }
  disconnect(sendSafety = true) {
    if (this.ws) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_DISCONNECT, { source: sendSafety ? 'explicit_close' : 'reconnect_replace' });
    if (sendSafety) this.cancelControl(true, 'websocket_disconnect');
    this.isManualClosed = true; this.clearTimers();
    if (this.pendingFaultClear) this.setFaultClearStatus('INTERRUPTED', this.pendingFaultClear.mask, 'WebSocket closed before STM32 confirmation');
    this.pendingFaultClear = null;
    const old = this.ws; this.ws = null; if (old) old.close();
    this.clientId = 0; this.armRequested = this.holdActive = false;
    this._hadControlBeforeReconnect = false;  // P0-B: user-initiated close never triggers auto-reclaim
    this._applyArmTransition({ type: 'COMM_LOST', source: 'disconnect' });
    this.invalidateData('DISCONNECTED');
    store.update('connection', { websocket: 'DISCONNECTED', esp32Wifi: 'OFFLINE' });
  }
  handleOpen() {
    this.clearTimers();
    // Reconnect: armedByUser must be re-derived from fresh telemetry (never assumed). The operator's ARM INTENT is kept;
    // if STM32 is still armed and ownership returns, the confirm block re-arms without a new user tap.
    this.armRequested = this.holdActive = false;
    this._applyArmTransition({ type: 'RECONNECT', reason: 'reconnect_pending' });
    this.lastTelemetry = 0;
    this.backpressureSince = 0;
    this.lastObservedTelemetryFresh = false;
    this.lastObservedStatusError = '';
    this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_CONNECTED, { url: this.url });
    this.everConnected = true;
    store.update('connection', { websocket: 'CONNECTED', esp32Wifi: 'ONLINE', dataState: 'STALE' });
    this.pingInterval = setInterval(() => {
      this.lastPingSent = Date.now(); this.sendPacket({ type: 'PING', tick: this.lastPingSent >>> 0 });
      this.checkFreshness();
    }, 60);
  }
  handleMessage(event) {
    try { if (typeof event.data === 'string') this.processIncomingPayload(JSON.parse(event.data)); }
    catch (error) { store.addLog('WARN', 'WIFI', `Gói tin không hợp lệ: ${error.message}`); }
  }
  processIncomingPayload(p) {
    if (store.getState().isDemoMode) return;
    if (p.type === 'CONN_STATUS') {
      const prevClientId = this.clientId;
      this.clientId = p.clientId;
      store.update('session', { clientId: this.clientId });
      // P0-B: after an unexpected disconnect, the server gave us a NEW client_id and the
      // previous lease is gone (ESP32 already revoked it via DISCONNECT/CLIENT_TIMEOUT).
      // Re-establish ownership ONLY through the existing authorized CLAIM_CONTROL command;
      // the server may still reject it (CONTROLLER_OWNED). This never re-arms STM32 and
      // never resumes motion; the operator must explicitly ARM again.
      if (this._hadControlBeforeReconnect && this.clientId !== 0 && this.ws && this.ws.readyState === WebSocket.OPEN) {
        this._hadControlBeforeReconnect = false;
        this.claimControl();
        this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.RECONNECT_CLAIM_SENT, {
          prev_client_id: prevClientId, new_client_id: this.clientId, reason: 'auto_reclaim_post_reconnect'
        });
        store.addLog('INFO', 'WIFI', `Kết nối lại: đã gửi CLAIM_CONTROL (client ${prevClientId} → ${this.clientId}). STM32 đã DISARM — cần ARM lại thủ công.`);
      }
      return;
    }
    if (p.type === 'PONG') { store.update('connection', { latencyMs: Date.now() - this.lastPingSent }); return; }
    if (p.type === 'ACK') {
      const pendingDistUpd = this.pendingDistanceSpeedUpdate;
      if (pendingDistUpd && p.seq === pendingDistUpd.seq && p.clientId === this.clientId) {
        pendingDistUpd.esp32CanTx = true;
        if (Number.isInteger(p.speed_req_id) && p.speed_req_id > 0) {
          pendingDistUpd.reqId = p.speed_req_id;
        }
      }
      const velocity = this.voiceDrive;
      if (velocity?.speedMode === 'VELOCITY' && p.seq === velocity.id && p.clientId === this.clientId && p.reason === 'ACCEPTED') {
        this.recordControlDiagnostic('VOICE_VELOCITY_ACK', { seq: velocity.id, target_cmps: velocity.targetCmps });
        if (!velocity.stm32RunningConfirmed) store.update('voice', { commandStatus: 'VELOCITY: ESP32 đã nhận, chờ STM32 xác nhận PI chạy.' });
      }
      const pending = this.pendingFaultClear;
      if (pending && p.seq === pending.seq && p.clientId === this.clientId && p.reason === 'ACCEPTED') {
        // ACK only proves ESP32 queued the command. Require a later STM32
        // system rolling counter before reporting any clear result.
        pending.ackSeen = true;
        pending.baselineCounter = store.getState().telemetry.systemCounter;
      }
      if (p.reason === 'ACCEPTED' && p.clientId === this.clientId && this.clientId !== 0 && p.controller_id === this.clientId) {
        if (!store.getState().session.isController) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.OWNER_SESSION_CONFIRMED, {
          client_id: p.clientId, controller_id: p.controller_id, ack_reason: p.reason
        });
        store.update('session', { controllerId: p.controller_id, isController: true, lastError: '' });
      }
      return;
    }
    // CLAIM authority comes from the server's processed ACK. Telemetry remains
    // the ongoing source of truth and will revoke this state if the lease ends.
    if (p.type === 'REJECT' || p.type === 'ERROR') {
      const reason = typeof p.reason === 'string' ? p.reason : '';
      const benign = p.type === 'REJECT' && BENIGN_SINGLE_COMMAND_REJECTS.has(reason);
      if (this.voiceDrive) {
        // Stop the running burst always; revoke the operator authorisation only for a genuine (non-benign) reject.
        this.cancelVoiceDrive(reason || 'ESP32_COMMAND_REJECTED', true, !benign);
      }
      this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.ESP32_COMMAND_REJECT, { message_type: p.type,
        reason: reason || 'unspecified', seq: p.seq ?? null, benign });
      if (p.type === 'REJECT' && reason.startsWith('OPPOSITE_DIRECTION')) {
        clearInterval(this.driveInterval);
        this.driveInterval = null;
        this.holdActive = false;
        store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false });
        store.update('session', { lastError: reason });
        store.addLog('WARN', 'DRIVE', `${reason}; motion stopped, ARM retained`);
        return;
      }
      if (this.pendingDistanceSpeedUpdate && p.seq === this.pendingDistanceSpeedUpdate.seq) {
        this.pendingDistanceSpeedUpdate = null;
        const confirmed = this.activeDistanceMission;
        const label = confirmed
          ? (confirmed.mode === 'PWM' ? `PWM ${confirmed.dutyPct}%` : `${(confirmed.speedMms / 1000).toFixed(2)} m/s`)
          : 'mục tiêu cũ';
        store.update('voice', { commandStatus: `ESP32 từ chối đổi tốc độ (${reason || 'REJECT'}) — giữ nguyên ${label}` });
      }
      if (this.pendingFaultClear && p.seq === this.pendingFaultClear.seq) {
        this.setFaultClearStatus('REJECTED', this.pendingFaultClear.mask, reason || 'ESP32 rejected CLEAR_FAULT');
        this.pendingFaultClear = null;
      }
      store.update('session', { lastError: reason }); store.addLog('WARN', 'DRIVE', reason);
      if (benign) return; // one command was not applied; ownership, ARM and authorisation are untouched
      this.cancelControl(false); return;
    }
    if (p.type !== 'TELEMETRY') return;
    this.lastTelemetry = Date.now();
    const fresh = p.stm32_status === 1 && p.drive_fresh && p.odom_fresh && p.system_fresh;
    const freshSystem = p.stm32_status === 1 && p.system_fresh && Number.isInteger(p.system_counter) && Number.isInteger(p.fault_flags);
    this.observeFaultClearTelemetry(p, freshSystem);
    const previousFaultFlags = this.lastObservedFaultFlags;
    const previousTelemetryState = this.lastObservedTelemetryState;
    const previouslyOwned = !!store.getState().session.isController;
    const previouslyFresh = this.lastObservedTelemetryFresh;
    this.lastObservedTelemetryFresh = fresh;
    const previousStatusError = this.lastObservedStatusError;
    this.lastObservedStatusError = typeof p.last_error === 'string' ? p.last_error : '';
    this.lastObservedFaultFlags = Number.isInteger(p.fault_flags) ? p.fault_flags : null;
    this.lastObservedTelemetryState = {
      vehicle_state: p.vehicle_state ?? null,
      is_estop: !!p.is_estop,
      is_armed: !!p.is_armed,
      control_armed: !!p.control_armed
    };
    const owner = this.clientId !== 0 && p.controller_id === this.clientId;
    const fault = p.is_estop || p.vehicle_state === 'FAULT' || ((p.fault_flags ?? 0) & ~2) !== 0;
    const armCtx = { estop: !!p.is_estop, fault: !!(fault || p.vehicle_state === 'FAULT') };
    if (!owner || !fresh || fault || !Number.isInteger(p.fault_flags) || !p.control_armed || !p.is_armed || p.can_status !== 1) {
      this.pendingAuthContext = { fault_flags: Number.isInteger(p.fault_flags) ? p.fault_flags : null, telemetry_fresh: !!fresh, last_error: p.last_error || '' };
      this.cancelVoiceDrive(p.last_error && p.last_error !== 'OK' ? p.last_error :
        !owner ? 'OWNER_LOST' : !fresh ? 'TELEMETRY_STALE' : fault ? 'VEHICLE_FAULT' : 'VEHICLE_NOT_READY');
    } else if (this.voiceDrive && ['VOICE_DEADLINE_EXPIRED', 'DRIVE_TIMEOUT'].includes(p.last_error)) {
      // Web still has an open burst but ESP32 says it already expired — stop the frame loop without revoking authorisation.
      this.cancelVoiceDrive(p.last_error, true, false);
    }
    // Deliberately ignore last_error='VOICE_DEADLINE_EXPIRED'/'DRIVE_TIMEOUT' when voiceDrive is null:
    // that means Web already processed the deadline client-side (revoke=false in voiceDriveTick),
    // so the subsequent telemetry frame carrying the stale last_error must NOT revoke authorisation again.
    if (previouslyOwned && !owner) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.OWNER_SESSION_REVOKED, {
      previous_controller_id: store.getState().session.controllerId, telemetry_controller_id: p.controller_id,
      last_error: p.last_error || ''
    });
    if (this.lastObservedStatusError && this.lastObservedStatusError !== 'OK' &&
        this.lastObservedStatusError !== previousStatusError) {
      this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.ESP32_STATUS_REASON, { reason: this.lastObservedStatusError,
        telemetry_vehicle_state: p.vehicle_state, fault_flags: p.fault_flags ?? null });
    }
    if (previouslyFresh && !fresh) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.TELEMETRY_STALE, {
      drive_fresh: !!p.drive_fresh, odom_fresh: !!p.odom_fresh, system_fresh: !!p.system_fresh,
      stm32_status: p.stm32_status, fault_flags: p.fault_flags ?? null
    });
    if (previousTelemetryState?.is_armed && !p.is_armed) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.STM32_ARM_LOST, {
      telemetry_vehicle_state: p.vehicle_state, fault_flags: p.fault_flags ?? null,
      last_error: p.last_error || '', control_armed: !!p.control_armed,
      drive_age_ms: this.lastDriveSentAt ? Math.max(0, Date.now() - this.lastDriveSentAt) : null
    });
    if (Number.isInteger(p.fault_flags) && (p.fault_flags & 0x02) !== 0 &&
        (!(previousFaultFlags & 0x02) || previousFaultFlags === null) && (this.holdActive || this.armedByUser)) {
      this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.DRIVE_FRESHNESS_WATCHDOG, { fault_flags: p.fault_flags,
        telemetry_vehicle_state: p.vehicle_state, last_error: p.last_error || '' });
    }
    if (Number.isInteger(p.fault_flags) && (p.fault_flags & 0x04) !== 0 &&
        (!(previousFaultFlags & 0x04) || previousFaultFlags === null)) {
      this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.CAN_FAULT, { fault_flags: p.fault_flags,
        telemetry_vehicle_state: p.vehicle_state, last_error: p.last_error || '' });
    }
    if (fault && (!previousTelemetryState || (!previousTelemetryState.is_estop && previousTelemetryState.vehicle_state !== 'FAULT')))
      this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.TELEMETRY_FAULT, { fault_flags: p.fault_flags ?? null,
        telemetry_vehicle_state: p.vehicle_state, is_estop: !!p.is_estop });
    if (previousTelemetryState?.is_armed !== true && p.is_armed && owner)
      this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.STM32_ARM_CONFIRMED, { telemetry_vehicle_state: p.vehicle_state });
    if (this.armRequested && owner && fresh && p.control_armed && p.is_armed && !fault) {
      this._applyArmTransition({ type: 'HARDWARE_ARMED' });
      this.firstWebDisarmDiagnostic = null;
      store.update('session', { lastWebDisarmDiagnostic: null, lastWebDisarmSource: '' });
    }
    if (!owner || !fresh || fault || !p.control_armed || !p.is_armed) {
      const wasAuthorised = this.holdActive || this.armedByUser;   // captured BEFORE the transition clears armedByUser
      const lossType = !owner ? 'OWNERSHIP_LOST' : !fresh ? 'COMM_LOST' : p.is_estop ? 'ESTOP_LATCHED' : fault ? 'CAN_FAULT' : 'HARDWARE_DISARMED';
      this._applyArmTransition({ type: lossType === 'ESTOP_LATCHED' ? 'CAN_FAULT' : lossType, source: 'telemetry', ctx: armCtx,
        clearIntent: !!(fault || !p.is_armed && p.vehicle_state === 'FAULT' || p.is_estop),
        reason: !owner ? 'controller_ownership_lost' : !fresh ? 'telemetry_stale' : fault ? (p.is_estop ? 'estop_active' : 'telemetry_fault') : 'stm32_not_armed' });
      if (wasAuthorised) {
        const reason = !owner ? 'controller_ownership_lost' : !fresh ? 'telemetry_stale' : fault ? 'telemetry_fault' : 'stm32_not_armed';
        // ESP32/STM32 already enforce the remote safety action here (lost ownership, stale, fault, or a disarmed STM32);
        // a second STOP/DISARM from Web is not sent. The OPERATOR'S ARM INTENT (this.armIntent) is PRESERVED so an
        // ARM is not silently lost; it stays ARM_INHIBITED until the condition clears (owner returns, telemetry fresh,
        // fault cleared) and STM32 reports armed again, which re-confirms through the block above.
        this.recordWebDisarmDiagnostic(reason);
        this.cancelControl(false, reason);
      }
      // The pending handshake (armRequested) stays open while the 1.5 s ARM window runs; only genuine safety conditions close it.
      if (fault || p.is_estop || !owner) this.armRequested = false;
    } else {
      this._applyArmTransition({ type: 'ALL_CLEAR', ctx: armCtx });   // all clear again: intent intact, STM32 armed
    }
    const num = v => Number.isFinite(v) ? v : null;
    store.update('telemetry', {
      speedMps: num(p.speed_mps), speedKmh: Number.isFinite(p.speed_mps) ? p.speed_mps * 3.6 : null,
      rpm: num(p.rpm), distanceM: num(p.distance_m), encoderTicks: num(p.encoder_ticks),
      batteryVoltage: p.battery_valid ? num(p.battery_v) : null,
      batteryPercent: p.battery_valid ? num(p.battery_pct) : null, batteryValid: !!p.battery_valid,
      activeDuty: num(p.active_duty), pwmDutyPermille: Number.isFinite(p.active_duty) ? p.active_duty * 10 : null,
      motorState: p.motor_state, servoState: p.servo_state, vehicleState: p.vehicle_state,
      steeringCommandDeg: Number.isFinite(p.steer_cmd_ddeg) ? p.steer_cmd_ddeg / 10 : null,
      faultFlags: p.fault_flags, systemCounter: freshSystem ? p.system_counter : null,
      isStationary: p.odom_fresh && typeof p.is_stationary === 'boolean' ? p.is_stationary : null,
      encoderCalibrated: p.odom_fresh ? !!(p.calib_status & 1) : null,
      // Group C (0x201 byte 7): bit1 velocity mode supported, bit2 regulator calibrated+enabled, bit3 running, bit4 inhibited (latched).
      velocityCapable: p.odom_fresh && Number.isInteger(p.calib_status) ? (p.calib_status & 0x02) !== 0 : null,
      velocityWide: p.odom_fresh === true && Number.isInteger(p.calib_status) && (p.calib_status & 0x80) !== 0,
      velocityEngineering: p.odom_fresh === true && Number.isInteger(p.calib_status) && (p.calib_status & 0xe4) === 0xa0,
      velocityNominal: p.odom_fresh === true && Number.isInteger(p.calib_status) && (p.calib_status & 0xe5) === 0xc0,
      velocityForwardLimits: p.odom_fresh === true ? p.vel_fwd : null,
      velocityReverseLimits: p.odom_fresh === true ? p.vel_rev : null,
      velocityReady: p.odom_fresh && Number.isInteger(p.calib_status) ? (p.calib_status & 0x06) === 0x06 : null,
      velocityState: p.odom_fresh && Number.isInteger(p.calib_status)
        ? ((p.calib_status & 0x10) ? 'INHIBITED' : (p.calib_status & 0x08) ? 'RUNNING' : (p.calib_status & 0x02) ? 'IDLE' : 'UNSUPPORTED') : null,
      fresh
    });
    const motionFresh = p.motion_status_fresh === true && p.motion_status_source === 'STM32';
    const motionStateStr = motionFresh && typeof p.motion_state === 'string' ? p.motion_state : 'STALE';
    const isTerminalMotion = ['COMPLETED', 'CANCELLED', 'FAULT', 'REJECTED'].includes(motionStateStr);
    const inStartGrace = !!this.activeDistanceMission &&
      !isTerminalMotion &&
      (motionStateStr === 'IDLE' || motionStateStr === 'STALE') &&
      Number.isFinite(this.activeDistanceMission.startedAt) &&
      (Date.now() - this.activeDistanceMission.startedAt < 600);
    if (!inStartGrace && (!motionFresh || !['ACCEPTED', 'RUNNING'].includes(motionStateStr))) {
      this.activeDistanceMission = null;
      this.pendingDistanceSpeedUpdate = null;
    } else if (motionFresh && ['ACCEPTED', 'RUNNING'].includes(motionStateStr) &&
               p.motion_speed_fresh === true && Number.isInteger(p.motion_speed_seq) &&
               (!Number.isInteger(p.motion_sequence) || p.motion_speed_seq === p.motion_sequence)) {
      const activeMode = p.motion_active_mode === 'PWM' || p.motion_active_mode === 'VELOCITY' ? p.motion_active_mode : null;
      const activeTarget = Number.isInteger(p.motion_active_target) ? p.motion_active_target : null;
      if (activeMode && activeTarget != null) {
        // Always hydrate/resync activeDistanceMission from authoritative STM32 0x204 telemetry
        // even if an early IDLE/STALE frame arrived during startup or after reconnect.
        const fallbackDir = p.vehicle_state === 'MANUAL_REVERSE' ? 'REVERSE'
          : p.vehicle_state === 'MANUAL_FORWARD' ? 'FORWARD' : null;
        this.activeDistanceMission = {
          ...(this.activeDistanceMission || {}),
          dir: this.activeDistanceMission?.dir || fallbackDir,
          sequence: p.motion_speed_seq,
          mode: activeMode,
          dutyPct: activeMode === 'PWM' ? activeTarget : null,
          speedMms: activeMode === 'VELOCITY' ? activeTarget : null,
          cutoffLatched: p.motion_speed_cutoff === true,
          startedAt: this.activeDistanceMission?.startedAt ?? Date.now()
        };
      }
      const pending = this.pendingDistanceSpeedUpdate;
      if (pending) {
        const matched = pending.reqId != null && Number.isInteger(p.motion_speed_req_id) && p.motion_speed_req_id === pending.reqId;
        const physDir = this.activeDistanceMission?.dir === 'REVERSE' ? 'FORWARD'
          : this.activeDistanceMission?.dir === 'FORWARD' ? 'REVERSE' : null;
        if (matched && p.motion_speed_result === 'ACCEPTED') {
          this.pendingDistanceSpeedUpdate = null;
          if (activeMode === 'PWM' && activeTarget != null) {
            const est = pwmToVelocity(activeTarget, physDir);
            store.update('controls', {
              configuredSpeedMode: 'PWM',
              throttlePercent: activeTarget,
              targetVelocityMps: est.sliderVelocityMps,
              estimatedVelocityMps: est.velocityMps,
              estimatedPwmPct: activeTarget,
              speedEstimateDir: physDir,
              speedSyncWarning: est.deadZone ? 'REVERSE_DEAD_ZONE' : ''
            });
            store.update('voice', { speedMode: 'PWM', speedSource: 'VOICE', requestedPwm: activeTarget,
              commandStatus: `DISTANCE PWM ${activeTarget}%: STM32 đã xác nhận` });
          } else if (activeMode === 'VELOCITY' && activeTarget != null) {
            const velMps = activeTarget / 1000;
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
            store.update('voice', { speedMode: 'VELOCITY', speedSource: 'VOICE', targetSpeedMps: velMps,
              commandStatus: `DISTANCE VELOCITY ${velMps.toFixed(2)} m/s: STM32 đã xác nhận` });
          }
        } else if (matched && p.motion_speed_result === 'REJECTED') {
          this.pendingDistanceSpeedUpdate = null;
          const confirmed = this.activeDistanceMission;
          if (confirmed?.mode === 'PWM' && confirmed.dutyPct != null) {
            const est = pwmToVelocity(confirmed.dutyPct, physDir);
            store.update('controls', {
              configuredSpeedMode: 'PWM',
              throttlePercent: confirmed.dutyPct,
              targetVelocityMps: est.sliderVelocityMps,
              estimatedVelocityMps: est.velocityMps,
              estimatedPwmPct: confirmed.dutyPct,
              speedEstimateDir: physDir,
              speedSyncWarning: est.deadZone ? 'REVERSE_DEAD_ZONE' : ''
            });
          } else if (confirmed?.mode === 'VELOCITY' && confirmed.speedMms != null) {
            const velMps = confirmed.speedMms / 1000;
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
            store.update('voice', { targetSpeedMps: velMps });
          }
          const rejVi = DISTANCE_SPEED_REJECT_VI[p.motion_speed_reject_reason] || p.motion_speed_reject_reason || 'Không hợp lệ';
          const kept = confirmed
            ? (confirmed.mode === 'PWM' ? `PWM ${confirmed.dutyPct}%` : `${(confirmed.speedMms / 1000).toFixed(2)} m/s`)
            : 'mục tiêu hiện tại';
          store.update('voice', { commandStatus: `STM32 từ chối đổi tốc độ (${rejVi}) — giữ nguyên ${kept}` });
        } else if (Date.now() - pending.sentAt >= DISTANCE_SPEED_ACK_TIMEOUT_MS) {
          this.pendingDistanceSpeedUpdate = null;
          const confirmed = this.activeDistanceMission;
          const kept = confirmed
            ? (confirmed.mode === 'PWM' ? `PWM ${confirmed.dutyPct}%` : `${(confirmed.speedMms / 1000).toFixed(2)} m/s`)
            : 'mục tiêu hiện tại';
          store.update('voice', { commandStatus: `Chưa nhận được xác nhận từ STM32 — giữ nguyên ${kept}` });
        }
      }
    } else if (this.pendingDistanceSpeedUpdate && Date.now() - this.pendingDistanceSpeedUpdate.sentAt >= DISTANCE_SPEED_ACK_TIMEOUT_MS) {
      this.pendingDistanceSpeedUpdate = null;
      store.update('voice', { commandStatus: 'Chưa nhận được xác nhận từ STM32 — giữ nguyên tốc độ hiện tại' });
    }
    store.update('motionTask', {
      source: motionFresh ? 'STM32' : 'STALE',
      state: motionStateStr,
      sequence: motionFresh && Number.isInteger(p.motion_sequence) ? p.motion_sequence : null,
      reason: motionFresh && Number.isInteger(p.motion_reason) ? p.motion_reason : null,
      progressPermille: motionFresh && Number.isInteger(p.motion_progress_permille) ? p.motion_progress_permille : null,
      speedMms: motionFresh && Number.isInteger(p.motion_speed_mms) ? p.motion_speed_mms : null,
      fresh: motionFresh
    });
    if (p.motion_speed_fresh === true) {
      store.update('voice', {
        distanceConfirmedMode: p.motion_active_mode || null,
        distanceConfirmedTarget: Number.isInteger(p.motion_active_target) ? p.motion_active_target : null,
        distanceSpeedResult: p.motion_speed_result || null,
        distanceSpeedRejectReason: p.motion_speed_reject_reason || null,
        distanceCutoffLatched: p.motion_speed_cutoff === true
      });
    }
    store.update('session', { controllerId: p.controller_id, isController: owner,
      armPending: owner && p.arm_pending, isArmed: this.armedByUser, lastError: p.last_error === 'OK' ? '' : p.last_error,
      armIntent: this.armIntent, armInhibit: this.armIntent ? this.armInhibit : null,
      armState: p.is_estop ? 'EMERGENCY_STOP' : (fault || p.vehicle_state === 'FAULT') ? 'FAULT'
        : this.armedByUser ? 'ARMED_READY' : this.armIntent ? 'ARM_INHIBITED' : 'DISARMED' });
    store.update('safety', { isEstopActive: !!p.is_estop, faultReason: fault ? `${p.vehicle_state} / faults=0x${(p.fault_flags ?? 0).toString(16)}` : null });
    const canOnline = p.can_status === 1;
    const safetyFaultFlags = Number.isInteger(p.fault_flags) ? p.fault_flags : null;
    let motionReadinessReason = '';
    if (!canOnline) motionReadinessReason = 'CAN LINK OFFLINE';
    else if (!fresh) motionReadinessReason = 'STM32 TELEMETRY STALE';
    else if (safetyFaultFlags === null || safetyFaultFlags !== 0 || p.is_estop) motionReadinessReason = `STM32 FAULT 0x${(safetyFaultFlags ?? 0).toString(16)}`;
    else if (!Number.isInteger(p.calib_status) || (p.calib_status & 1) === 0) motionReadinessReason = 'ENCODER UNCALIBRATED';
    else if (p.vehicle_state !== 'READY') motionReadinessReason = `VEHICLE ${p.vehicle_state || 'UNKNOWN'}`;
    else if (!owner || !p.control_armed || !p.is_armed) motionReadinessReason = 'CONTROLLER ARM REQUIRED';
    const motionReady = motionReadinessReason === '';
    store.update('connection', { canBus: canOnline ? 'ONLINE' : 'OFFLINE',
      stm32: fresh ? 'ONLINE' : 'STALE',
      safetyStatus: p.is_estop ? 'E-STOP' : safetyFaultFlags === null ? 'UNKNOWN' : safetyFaultFlags === 0 ? 'CLEAR' : `FAULT 0x${safetyFaultFlags.toString(16).padStart(2, '0')}`,
      motionReadiness: motionReady ? 'READY' : 'NOT READY',
      motionReadinessReason: motionReady ? '' : motionReadinessReason,
      dataState: !fresh ? 'STALE' : fault ? 'FAULT' : 'CONNECTED' });
  }
  invalidateData(status = 'STALE') {
    this.cancelVoiceDrive(status);
    const voiceModeWasActive = store.getState().commandMode === 'VOICE';
    const pendingVoiceCommand = store.getState().voice.pendingSafetyCommand;
    if (voiceModeWasActive) store.update('commandMode', 'MANUAL');
    if (voiceModeWasActive || pendingVoiceCommand) {
      store.update('voice', {
        pendingSafetyCommand: null,
        commandStatus: `${pendingVoiceCommand || 'VOICE MODE'}: INTERRUPTED (${status}); reconnect requires explicit mode enable`
      });
    }
    store.update('session', { isArmed: false, armPending: false, isController: false });
    store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false, steeringAngleDeg: 0 });
    store.update('telemetry', { speedMps: null, speedKmh: null, rpm: null, distanceM: null, encoderTicks: null,
      batteryVoltage: null, batteryPercent: null, batteryValid: false, activeDuty: null, pwmDutyPermille: null,
      motorState: status, servoState: status, vehicleState: status, steeringCommandDeg: null, systemCounter: null, encoderCalibrated: null, fresh: false });
    store.update('motionTask', { source: 'STALE', state: 'STALE', sequence: null, reason: null, progressPermille: null, speedMms: null, fresh: false });
    store.update('connection', { canBus: 'OFFLINE', stm32: status, safetyStatus: 'UNKNOWN',
      motionReadiness: 'NOT READY', motionReadinessReason: 'STM32 TELEMETRY STALE', dataState: status });
  }
  checkFreshness() {
    if (this.pendingFaultClear && Date.now() - this.pendingFaultClear.requestAt > 2000) {
      const s = store.getState();
      const persistent = s.telemetry.fresh && (s.telemetry.faultFlags & this.pendingFaultClear.mask) !== 0;
      const status = !this.pendingFaultClear.ackSeen ? 'UNCONFIRMED' : persistent ? 'PERSISTING' : 'UNCONFIRMED';
      const reason = !this.pendingFaultClear.ackSeen ? 'No ESP32 acknowledgement or STM32 confirmation'
        : persistent ? 'STM32 still reports the requested fault bits' : 'No fresh STM32 telemetry confirmed the clear';
      this.setFaultClearStatus(status, this.pendingFaultClear.mask, reason);
      this.pendingFaultClear = null;
    }
    if (this.armRequested && !this.armedByUser && Date.now() - this.armRequestTime > 1500) {
      // ARM not confirmed in 1.5 s: the handshake failed, NOT the operator's intent. Clear only the pending flag;
      // armIntent stays so the operator can re-trigger ARM with one tap (the STM32 never confirmed, nothing armed).
      this.armRequested = false;
      this._applyArmTransition({ type: 'ARM_ACK_TIMEOUT', source: 'arm_timeout' });
      store.update('session', { lastError: 'ARM_ACK_TIMEOUT' });
    }
    if (!this.lastTelemetry || Date.now() - this.lastTelemetry > 350) {
      if (this.holdActive || this.armedByUser) {
        // A 350 ms telemetry gap on a WebView is usually Wi-Fi jitter or Android scheduling, not a vehicle fault.
        // Stop motion authority locally, but DO NOT send DISARM: the operator's ARM intent survives; when telemetry
        // returns and STM32 still reports armed, the block in processIncomingPayload re-confirms immediately.
        this.cancelControl(false, 'web_telemetry_timeout');
        this._applyArmTransition({ type: 'MOTION_INHIBITED', reason: 'telemetry_stale', source: 'check_freshness' });
      }
      this.invalidateData('STALE');
    }
  }
  handleClose(event = null) {
    this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_DISCONNECT, {
      source: 'close_event', close_code: event?.code ?? null, close_reason: event?.reason ?? ''
    });
    this.clearTimers(); this.armRequested = this.holdActive = false;
    this._applyArmTransition({ type: 'COMM_LOST', reason: 'websocket_closed', source: 'close_event' });   // unexpected close: intent kept, never assume armed
    this.clientId = 0;
    if (this.pendingFaultClear) this.setFaultClearStatus('INTERRUPTED', this.pendingFaultClear.mask, 'WebSocket disconnected before STM32 confirmation');
    this.pendingFaultClear = null;
    // P0-B: snapshot CLAIM ownership before invalidateData() clears isController.
    // CONN_STATUS handler uses this to re-send CLAIM_CONTROL on reconnect (never auto re-arms).
    // OR-semantics: if a previous reconnect attempt failed before CONN_STATUS arrived, the flag
    // is already true and must not be overwritten with false (isController was cleared by the
    // first invalidateData call).
    this._hadControlBeforeReconnect = this._hadControlBeforeReconnect ||
      (!this.isManualClosed && !!store.getState().session.isController);
    this.invalidateData('DISCONNECTED'); store.update('connection', { websocket: 'DISCONNECTED', esp32Wifi: 'OFFLINE' });
    if (!this.isManualClosed && !store.getState().isDemoMode) this.reconnectTimer = setTimeout(() => this.connect(), 2000);
  }
  handleError() {
    this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_ERROR, { source: 'socket_error' });
    this.cancelVoiceDrive('WEBSOCKET_ERROR');
    this.cancelControl(false);
    if (this.pendingFaultClear) this.setFaultClearStatus('INTERRUPTED', this.pendingFaultClear.mask, 'WebSocket error before STM32 confirmation');
    this.pendingFaultClear = null;
    this.invalidateData('DISCONNECTED');
  }
  sendPacket(packet, safety = false) {
    if (store.getState().isDemoMode && !safety) return false;
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return false;
    const isLiveCommand = packet.cmd === 'DRIVE' || packet.cmd === 'VOICE_DRIVE' || packet.type === 'PING';
    if (isLiveCommand && this.ws.bufferedAmount > 0) {
      this.checkBackpressure();
      return false; // Never add another stale DRIVE/PING behind bytes not yet sent.
    }
    if (this.ws.bufferedAmount === 0) this.backpressureSince = 0;
    try {
      this.ws.send(JSON.stringify(packet));
      if (packet.cmd === 'DRIVE') {
        this.lastDriveSentAt = Date.now();
        this.lastDriveMonotonicMs = typeof performance !== 'undefined' && Number.isFinite(performance.now())
          ? performance.now() : Date.now();
      }
      if (packet.cmd === 'DISARM') this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEB_DISARM_WS_TX, {
        sent: true, cmd: packet.cmd, seq: packet.seq ?? null
      });
      else if (packet.cmd === 'STOP') this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.STOP_TX, {
        sent: true, seq: packet.seq ?? null
      });
      else if (packet.cmd === 'DRIVE' && this.holdActive && !this.driveTxLoggedForHold) {
        this.driveTxLoggedForHold = true;
        this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.DRIVE_FIRST_TX, { direction: packet.dir, seq: packet.seq,
          throttle: packet.throttle, steer_ddeg: packet.steer_ddeg });
      }
      return true;
    }
    catch {
      if (isLiveCommand) this.tripBackpressure();
      return false;
    }
  }
  checkBackpressure() {
    const socket = this.ws;
    if (!socket || socket.readyState !== WebSocket.OPEN) return false;
    const queuedBytes = Number(socket.bufferedAmount) || 0;
    if (queuedBytes <= 0) { this.backpressureSince = 0; return false; }
    const now = Date.now();
    if (!this.backpressureSince) this.backpressureSince = now;
    const activeDrive = this.holdActive || !!this.voiceDrive;
    const timeout = activeDrive ? WS_DRIVE_BACKPRESSURE_TIMEOUT_MS : WS_IDLE_BACKPRESSURE_TIMEOUT_MS;
    if (queuedBytes >= WS_BACKPRESSURE_HIGH_WATER_BYTES || now - this.backpressureSince >= timeout) {
      this.tripBackpressure();
    }
    return true;
  }
  tripBackpressure() {
    const socket = this.ws;
    if (!socket) return;
    const wasActive = this.holdActive || this.armedByUser || this.armRequested;
    this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_BACKPRESSURE, {
      active: wasActive, buffered_amount: Number(socket.bufferedAmount) || 0,
      duration_ms: this.backpressureSince ? Math.max(0, Date.now() - this.backpressureSince) : 0
    });
    this.clearTimers();
    if (this.armedByUser || this.holdActive || store.getState().session.isArmed)
      this.recordWebDisarmDiagnostic('websocket_backpressure');
    this.cancelControl(false);
    if (wasActive) store.update('session', { lastWebDisarmSource: 'websocket_backpressure' });
    // Closing forces ESP32's disconnect safety path; do not enqueue STOP/DISARM
    // behind a congested socket where stale motion could arrive first.
    try { socket.close(4000, 'backpressure'); } catch {}
  }
  canDrive() {
    const s = store.getState();
    return !s.isDemoMode && this.armedByUser && s.session.isController && s.session.isArmed &&
      s.connection.websocket === 'CONNECTED' && s.connection.dataState === 'CONNECTED' && !s.safety.isEstopActive;
  }
  claimControl() { return this.sendPacket({ cmd: 'CLAIM_CONTROL' }); }
  setFaultClearStatus(status, mask, reason = '') {
    store.update('safety', { faultClearStatus: status, faultClearMask: mask >>> 0, faultClearReason: reason });
  }
  canRequestFaultClear() {
    const s = store.getState();
    const mask = (s.telemetry.faultFlags ?? 0) & 0xfc; // Exclude E-STOP and normal DISARMED command timeout.
    return !s.isDemoMode && !!mask && !s.safety.isEstopActive &&
      s.connection.websocket === 'CONNECTED' && s.connection.canBus === 'ONLINE' &&
      s.session.isController && this.clientId !== 0 && s.session.controllerId === this.clientId &&
      !s.session.isArmed && !s.session.armPending && s.telemetry.fresh &&
      s.telemetry.vehicleState === 'DISARMED' && Number.isInteger(s.telemetry.systemCounter) &&
      !this.pendingFaultClear;
  }
  requestFaultClear(confirmed = false) {
    if (!confirmed || !this.canRequestFaultClear()) return false;
    const s = store.getState();
    const mask = (s.telemetry.faultFlags ?? 0) & 0xfc;
    const seq = this.seq++ >>> 0;
    this.pendingFaultClear = { mask, seq, baselineCounter: s.telemetry.systemCounter, ackSeen: false, requestAt: Date.now() };
    this.setFaultClearStatus('PENDING', mask, 'Waiting for a new STM32 system telemetry frame');
    this.cancelControl(false);
    if (!this.sendPacket({ cmd: 'CLEAR_FAULT', seq })) {
      this.pendingFaultClear = null;
      this.setFaultClearStatus('SEND_FAILED', mask, 'CLEAR_FAULT was not sent');
      return false;
    }
    return true;
  }
  observeFaultClearTelemetry(p, freshSystem) {
    const pending = this.pendingFaultClear;
    const flags = Number.isInteger(p.fault_flags) ? p.fault_flags : 0;
    if (pending && pending.ackSeen && freshSystem && p.system_counter !== pending.baselineCounter) {
      pending.baselineCounter = p.system_counter;
      if ((flags & pending.mask) === 0) {
        this.setFaultClearStatus('CLEARED', pending.mask, 'Fresh STM32 telemetry confirms the requested bits cleared');
        this.pendingFaultClear = null;
      }
    }
    if (!this.pendingFaultClear && freshSystem) {
      const s = store.getState();
      if (s.safety.faultClearStatus === 'CLEARED' && (flags & s.safety.faultClearMask) !== 0) {
        this.setFaultClearStatus('REAPPEARED', s.safety.faultClearMask, 'STM32 telemetry reports the fault again');
      }
    }
  }
  getArmReadiness() {
    const s = store.getState();
    const reasons = [];
    if (s.isDemoMode) reasons.push('HARDWARE REAL chưa bật');
    if (s.connection.websocket !== 'CONNECTED' || !this.ws || this.ws.readyState !== WebSocket.OPEN) reasons.push('WebSocket chưa sẵn sàng');
    if (!s.session.isController || this.clientId === 0 || s.session.controllerId !== this.clientId) reasons.push('Chưa có Controller Ownership');
    if (!s.telemetry.fresh) reasons.push('Telemetry chưa mới');
    if (s.connection.canBus !== 'ONLINE') reasons.push('CAN chưa ONLINE');
    if (s.telemetry.vehicleState !== 'DISARMED') reasons.push('STM32 chưa ở DISARMED');
    if (s.telemetry.servoState !== 'DISABLED') reasons.push('Servo chưa ở DISABLED');
    if (s.telemetry.isStationary !== true) reasons.push('Chưa xác nhận xe đứng yên');
    if (s.safety.isEstopActive) reasons.push('E-STOP đang latch');
    if (((s.telemetry.faultFlags ?? 0) & ~2) !== 0) reasons.push(`Fault 0x${(s.telemetry.faultFlags ?? 0).toString(16)}`);
    if (s.session.isArmed || s.session.armPending || this.armRequested) reasons.push('ARM đã hoạt động hoặc đang chờ');
    return { eligible: reasons.length === 0, reason: reasons.join('; ') };
  }
  requestArm() {
    const readiness = this.getArmReadiness();
    if (!readiness.eligible) { store.update('session', { lastError: readiness.reason }); return false; }
    this._applyArmTransition({ type: 'ARM_REQUEST', source: 'user' });
    this.armRequested = true; this.armRequestTime = Date.now();
    this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.ARM_REQUEST, { source: 'user', request_time_epoch_ms: this.armRequestTime });
    store.update('session', { armPending: true, isArmed: false, lastError: '' });
    if (!this.sendPacket({ cmd: 'ARM' })) {
      this.armRequested = false;
      this.armRequestTime = 0;
      store.update('session', { armPending: false, isArmed: false, lastError: 'ARM_SEND_FAILED' });
      return false;
    }
    return true;
  }
  startHold(direction) {
    if (this.overrideVoiceDrive()) return false; // Require a fresh manual press after STOP.
    if (store.getState().commandMode !== 'MANUAL' || !this.canDrive() || !['FORWARD', 'REVERSE'].includes(direction)) return false;
    const currentDirection = store.getState().controls.activeDriveCmd;
    if (this.holdActive) {
      if (currentDirection === direction) return true; // Duplicate pointer/key start; one timer only.
      this.stop(); // Opposite directions at once resolve to STOP and require a fresh press.
      return false;
    }
    this.holdActive = true;
    this.driveTxLoggedForHold = false;
    this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.DRIVE_HOLD_START, { direction });
    store.update('controls', { activeDriveCmd: direction, isPointerHolding: true });
    // Schedule the first repeat relative to this physical press, not socket-open time.
    clearInterval(this.driveInterval);
    this.driveTick();
    if (this.holdActive) this.driveInterval = setInterval(() => this.driveTick(), DRIVE_REFRESH_MS);
    return true;
  }
  driveTick() {
    if (!this.holdActive) return;
    if (!this.canDrive() || !store.getState().controls.isPointerHolding) { this.cancelControl(true, 'hold_watchdog_gate'); return; }
    const c = store.getState().controls;
    if (!['FORWARD', 'REVERSE'].includes(c.activeDriveCmd)) { this.stop(); return; }
    this.sendDriveCommand(c.throttlePercent, c.steeringAngleDeg, c.activeDriveCmd);
  }
  sendDriveCommand(throttle, angle, dir) {
    if (!this.canDrive()) return false;
    if (dir !== 'STOP' && !this.holdActive) return false;
    const duty = dir === 'STOP' ? 0 : Math.max(10, Math.min(100, Math.round(throttle)));
    return this.sendPacket({ cmd: 'DRIVE', throttle: duty,
      steer_ddeg: Math.max(-450, Math.min(450, Math.round(angle * 10))), dir, seq: this.seq++ >>> 0 });
  }
  voiceCommissioningReady() {
    const { approved, pwmLimit, durationMs } = this.voiceCommissioning;
    return approved === true && Number.isInteger(pwmLimit) && pwmLimit >= 1 && pwmLimit <= 100 &&
      Number.isInteger(durationMs) && durationMs >= DRIVE_REFRESH_MS && durationMs <= 1000; // base envelope; sustained window comes only from ESP32 presence
  }
  canVoiceDrive() {
    return store.getState().commandMode === 'VOICE' && this.canEnableVoiceDrive();
  }
  // Hardware authority to accept an explicit UI grant, even before the mic selects VOICE.
  canEnableVoiceDrive() {
    const s = store.getState();
    return this.voiceCommissioningReady() &&
      this.canDrive() && !s.session.armPending && !this.holdActive && this.clientId !== 0 &&
      s.session.controllerId === this.clientId && s.telemetry.fresh === true &&
      Number.isInteger(s.telemetry.faultFlags) && (s.telemetry.faultFlags & ~2) === 0 &&
      s.connection.canBus === 'ONLINE' && !!this.lastTelemetry && Date.now() - this.lastTelemetry <= 350 &&
      this.ws?.readyState === WebSocket.OPEN;
  }
  /** VELOCITY mode may only be requested when the STM32 advertises a calibrated/enabled regulator in fresh telemetry. */
  velocityReady() {
    const tel = store.getState().telemetry;
    return tel.fresh === true && tel.velocityReady === true && tel.velocityState !== 'INHIBITED';
  }
  velocityEngineeringReady() {
    const tel = store.getState().telemetry;
    return tel.fresh === true && tel.velocityWide === true && tel.velocityEngineering === true &&
      tel.velocityReady !== true && tel.velocityState !== 'INHIBITED' &&
      Number.isInteger(tel.faultFlags) && (tel.faultFlags & ~2) === 0;
  }
  velocityNominalReady() {
    const tel = store.getState().telemetry;
    return tel.fresh === true && tel.velocityWide === true && tel.velocityNominal === true &&
      tel.velocityReady !== true && tel.velocityState !== 'INHIBITED' &&
      Number.isInteger(tel.faultFlags) && (tel.faultFlags & ~2) === 0;
  }
  distanceNominalReady() {
    const tel = store.getState().telemetry;
    return tel.fresh === true &&
      (tel.velocityNominal === true || tel.encoderCalibrated === true) &&
      tel.isStationary === true &&
      Number.isInteger(tel.faultFlags) && (tel.faultFlags & ~2) === 0;
  }
  startDistanceRun(dir, distanceMm, options = {}) {
    const s = store.getState();
    const mm = Math.round(distanceMm);
    const isLegacyNumber = typeof options === 'number';
    const mode = isLegacyNumber ? 'VELOCITY' : options?.mode;
    if (this.voiceDrive || this.driveInterval !== null || !this.canVoiceDrive() ||
        !this.distanceNominalReady() || s.voice.executionMode !== 'SUPERVISED_LIVE' || !s.voice.liveConfirmed) return false;
    if (!['FORWARD', 'REVERSE'].includes(dir) || !Number.isInteger(mm) || mm < 100 || mm > 5000) return false;
    const seq = this.seq++ >>> 0;
    if (mode === 'PWM') {
      const dutyPct = Math.round(options.dutyPct);
      if (!Number.isInteger(dutyPct) || dutyPct < 10 || dutyPct > 100) return false;
      const sent = this.sendPacket({ cmd: 'DISTANCE_RUN', dir, distance_mm: mm, mode: 'PWM', duty_pct: dutyPct, seq });
      if (sent) {
        this.activeDistanceMission = { dir, mode: 'PWM', dutyPct, speedMms: null, distanceMm: mm, sequence: null, cutoffLatched: false, startedAt: Date.now() };
        this.pendingDistanceSpeedUpdate = null;
        store.update('voice', { commandStatus: `DISTANCE_RUN ${(mm / 1000).toFixed(2)} m (PWM ${dutyPct}%): ĐÃ GỬI` });
      }
      return sent;
    }
    if (mode === 'VELOCITY') {
      const spd = Math.round(isLegacyNumber ? options : options.speedMms);
      const cmps = Math.round(spd / 10);
      if (!Number.isInteger(spd) || spd < 70 || spd > 900 || spd !== cmps * 10) return false;
      if (this.velocityTargetRejection(dir, cmps) !== null) return false;
      const sent = this.sendPacket({ cmd: 'DISTANCE_RUN', dir, distance_mm: mm, mode: 'VELOCITY', speed_mms: spd, seq });
      if (sent) {
        this.activeDistanceMission = { dir, mode: 'VELOCITY', dutyPct: null, speedMms: spd, distanceMm: mm, sequence: null, cutoffLatched: false, startedAt: Date.now() };
        this.pendingDistanceSpeedUpdate = null;
        store.update('voice', { commandStatus: `DISTANCE_RUN ${(mm / 1000).toFixed(2)} m (${(spd / 1000).toFixed(2)} m/s): ĐÃ GỬI` });
      }
      return sent;
    }
    return false;
  }
  updateDistanceSpeed({ mode, dutyPct = null, speedMms = null }) {
    const s = store.getState();
    const st = s.motionTask?.state;
    const mission = this.activeDistanceMission;
    if (!mission || !['ACCEPTED', 'RUNNING'].includes(st) || !this.canVoiceDrive() ||
        s.voice.executionMode !== 'SUPERVISED_LIVE' || !s.voice.liveConfirmed) return false;
    const seq = this.seq++ >>> 0;
    if (mode === 'PWM') {
      const duty = Math.round(dutyPct);
      if (!Number.isInteger(duty) || duty < 10 || duty > 100) return false;
      const sent = this.sendPacket({ cmd: 'DISTANCE_UPDATE_SPEED', mode: 'PWM', duty_pct: duty, seq });
      if (sent) {
        this.pendingDistanceSpeedUpdate = { seq, reqId: null, esp32CanTx: false, mode: 'PWM', dutyPct: duty, speedMms: null, sentAt: Date.now() };
      }
      return sent;
    }
    if (mode === 'VELOCITY') {
      const spd = Math.round(speedMms);
      const cmps = Math.round(spd / 10);
      if (!Number.isInteger(spd) || spd < 70 || spd > 900 || spd !== cmps * 10) return false;
      if (this.velocityTargetRejection(mission.dir, cmps) !== null) return false;
      const sent = this.sendPacket({ cmd: 'DISTANCE_UPDATE_SPEED', mode: 'VELOCITY', speed_mms: spd, seq });
      if (sent) {
        this.pendingDistanceSpeedUpdate = { seq, reqId: null, esp32CanTx: false, mode: 'VELOCITY', dutyPct: null, speedMms: spd, sentAt: Date.now() };
      }
      return sent;
    }
    return false;
  }
  velocityTargetRejection(dir, cmps) {
    if (!Number.isInteger(cmps) || cmps < 5 || cmps > 400)
      return { code: 'VOICE_VELOCITY_OUT_OF_RANGE', message: 'CAN v2 hỗ trợ số 0,05–4,00 m/s, bước 0,01 m/s.' };
    const engineering = this.velocityEngineeringReady();
    const nominal = !engineering && this.velocityNominalReady();
    if (!engineering && !nominal && !this.velocityReady())
      return { code: 'VOICE_VELOCITY_CONTROL_NOT_AVAILABLE', message: 'VELOCITY chưa được phép: cần telemetry STM32 mới và quyền thử kỹ thuật, danh định hoặc hiệu chuẩn production.' };
    const t = store.getState().telemetry;
    const limits = dir === 'REVERSE' ? t.velocityForwardLimits : dir === 'FORWARD' ? t.velocityReverseLimits : null;
    const lo = t.velocityWide ? limits >>> 16 : limits >>> 8, hi = t.velocityWide ? limits & 0xffff : limits & 0xff;
    if (!Number.isInteger(limits) || lo < 5 || hi > (t.velocityWide ? 400 : 100) || hi < lo)
      return { code: 'VOICE_VELOCITY_DIRECTION_UNVALIDATED', message: 'Chưa có dải vận tốc được phép cho chiều yêu cầu.' };
    if (cmps < lo || cmps > hi)
      return { code: 'VOICE_VELOCITY_OUTSIDE_VALIDATED_ENVELOPE', message: `Target ${(cmps / 100).toFixed(2)} m/s ngoài dải ${nominal ? 'danh định có giới hạn' : engineering ? 'xác minh encoder danh định' : 'đã nghiệm thu'} ${(lo / 100).toFixed(2)}–${(hi / 100).toFixed(2)} m/s.` };
    return null;
  }
  startVoiceDrive({ throttle, steerDdeg, dir, isCurrent, speedMode = 'PWM', targetCmps = 0 }) {
    const s = store.getState();
    if (this.voiceDrive || this.driveInterval !== null || !this.canVoiceDrive() ||
        s.voice.executionMode !== 'SUPERVISED_LIVE' || !s.voice.liveConfirmed ||
        typeof isCurrent !== 'function' || !isCurrent()) return false;
    if (!Number.isInteger(throttle) || !Number.isInteger(steerDdeg) || Math.abs(steerDdeg) > 350 ||
        !['FORWARD', 'REVERSE', 'STOP'].includes(dir) ||
        (dir === 'STOP' ? throttle !== 0 : throttle < 1 || throttle > this.voiceCommissioning.pwmLimit)) return false;
    if (speedMode !== 'PWM' && speedMode !== 'VELOCITY') return false;

    const start = this.monotonicNow();
    const { latched, rampUp } = this.voiceCommissioning;
    // latched: no total duration (0 on the wire = "until changed"; the ESP32 still demands a fresh frame every 150 ms).
      const engineering = speedMode === 'VELOCITY' && this.velocityEngineeringReady();
      const nominal = speedMode === 'VELOCITY' && this.velocityNominalReady();
      const durationMs = engineering ? 8000 : speedMode === 'VELOCITY' || latched ? 0 : this.voiceCommissioning.durationMs;
      const id = this.seq++ >>> 0;
      const target = throttle;
      if (speedMode === 'VELOCITY') {
        if (this.velocityTargetRejection(dir, targetCmps) || (engineering &&
            (s.telemetry.isStationary !== true || s.telemetry.activeDuty !== 0))) return false;
        throttle = VELOCITY_DUTY_CEILING_PCT; // ceiling only; independent of configured PWM
      } else if (rampUp > 0 && dir !== 'STOP') throttle = Math.min(target, Math.max(1, rampUp));
      const session = { id, throttle, target, decel: false, onDecelDone: null, steerDdeg, dir, durationMs, isCurrent, socket: this.ws,
        speedMode: speedMode === 'VELOCITY' ? 'VELOCITY' : 'PWM', targetCmps: speedMode === 'VELOCITY' ? targetCmps : 0,
        engineering, nominal, owner: this.clientId, deadline: durationMs > 0 ? start + durationMs : Infinity, lastSent: start };
    this.voiceDrive = session;
    this.voiceGap = { last: start, max: 0 };
    if (!this.sendVoiceFrame(session, id, true)) {
      this.cancelVoiceDrive('VOICE_SEND_FAILED', false);
      return false;
    }
    if (this.voiceDrive !== session) return false;
    store.update('voice', { requestedSteerDdeg: steerDdeg, lastDriveEnd: null,
    liveDeadlineAt: durationMs > 0 ? Date.now() + durationMs : Number.MAX_SAFE_INTEGER,   // latched: no deadline, shown as "active"
      commandStatus: 'VOICE_DRIVE: ĐÃ GỬI, CHƯA XÁC NHẬN CHUYỂN ĐỘNG' });
    if (this.voiceDrive !== session) return false;
    this.driveInterval = setInterval(() => this.voiceDriveTick(session), DRIVE_REFRESH_MS);
    return true;
  }
  /** Controlled stop inside the running session: duty ramps down, then STOP is sent. `done` runs after the motor command is STOP. */
  decelerateVoiceDrive(reason, done) {
    const session = this.voiceDrive;
    if (!session) return false;
    session.decel = true; session.decelReason = reason; session.onDecelDone = done || null;
    if (session.speedMode === 'VELOCITY' || !(this.voiceCommissioning.rampDown > 0)) {
      this.cancelVoiceDrive(reason, true, false);
      if (done) done();
    }
    return true;
  }
  /**
   * Group B: update the steering target of the RUNNING voice session WITHOUT starting a new session.
   * The session id, direction, throttle and deadline remain intact; only steerDdeg changes.
   * Returns false if there is no active session.
   */
  updateVoiceSteer(steerDdeg) {
    const session = this.voiceDrive;
    if (!session) return false;
    if (!Number.isInteger(steerDdeg) || Math.abs(steerDdeg) > 350) return false;
    session.steerDdeg = steerDdeg;
    store.update('voice', { requestedSteerDdeg: steerDdeg });
    return true;
  }

  /**
   * Group C live speed change INSIDE the running session (no STOP/restart, same id/direction/steering/ownership).
   * mode 'VELOCITY': targetCmps 5..100. mode 'PWM': the Web slider (store.controls.throttlePercent) is already updated by the caller.
   * Returns false (and changes nothing) when there is no session, it is decelerating, or the request is not currently valid.
   */
  setVoiceSpeed({ mode, targetCmps = 0 }) {
    const session = this.voiceDrive;
    if (!session || session.decel || session.dir === 'STOP' || mode !== session.speedMode) return false;
    if (mode === 'VELOCITY') {
      if (this.velocityTargetRejection(session.dir, targetCmps)) return false;
      if (session.targetCmps !== targetCmps) this.recordControlDiagnostic('VOICE_VELOCITY_TARGET_UPDATED', {
        voice_session_id: session.id, previous_target_cmps: session.targetCmps, target_cmps: targetCmps,
        direction: session.dir, steer_ddeg: session.steerDdeg, deadline_ms: session.durationMs
      });
      session.targetCmps = targetCmps;
    } else if (mode !== 'PWM') return false;
    store.update('voice', { speedMode: session.speedMode, speedSource: 'VOICE',
      targetSpeedMps: session.speedMode === 'VELOCITY' ? session.targetCmps / 100 : store.getState().voice.targetSpeedMps });
    return true;
  }

  /** A same-direction command arrived while decelerating: go back to the target duty without any STOP. */
  resumeVoiceAccel() {
    const session = this.voiceDrive;
    if (!session || !session.decel) return false;
    session.decel = false; session.onDecelDone = null;
    return true;
  }
  sendVoiceFrame(session, seq, begin) {
    const frame = { cmd: 'VOICE_DRIVE', throttle: session.throttle, steer_ddeg: session.steerDdeg,
      dir: session.dir, seq, voice_begin: begin, voice_session_id: session.id,
      voice_deadline_ms: session.durationMs };
    if (session.speedMode === 'VELOCITY') {
      frame.speed_mode = 'VELOCITY'; frame.target_cmps = session.targetCmps;
    }
    const sent = this.sendPacket(frame);
    if (session.speedMode === 'VELOCITY' && begin) this.recordControlDiagnostic('VOICE_VELOCITY_TX', {
      seq, dir: frame.dir, speed_mode: frame.speed_mode, target_cmps: frame.target_cmps, sent
    });
    return sent;
  }
  voiceDriveTick(session) {
    if (this.voiceDrive !== session) return;
    const now = this.monotonicNow();
    if (Number.isFinite(session.deadline) && now >= session.deadline) return this.cancelVoiceDrive('VOICE_DEADLINE_EXPIRED', true, false);
    const voice = store.getState().voice;
    if (!this.canVoiceDrive() || this.ws !== session.socket || this.clientId !== session.owner ||
        voice.executionMode !== 'SUPERVISED_LIVE' || !voice.liveConfirmed || !session.isCurrent()) {
      return this.cancelVoiceDrive('VOICE_INTERLOCK_LOST');
    }
    if (now - session.lastSent >= VOICE_REFRESH_TIMEOUT_MS) {
      this.recordControlDiagnostic('VOICE_REFRESH_LATE', { gap_ms: Math.round(now - session.lastSent),
        voice_session_id: session.id, mode: session.speedMode, target_cmps: session.targetCmps });
      return this.cancelVoiceDrive('VOICE_REFRESH_TIMEOUT');
    }
    // Smooth duty ramp inside the one kept-alive session (no STOP/restart).
    const { rampUp, rampDown } = this.voiceCommissioning;
    if (session.speedMode === 'VELOCITY') {
      // Closed-loop: STM32 regulates speed (smooth setpoint ramp, anti-windup). The Web only refreshes the frame.
      // A spoken STOP ends the session at once (STOP frame) - no open-loop duty ramp, no PWM fallback.
      if (session.decel) {
        const done = session.onDecelDone, why = session.decelReason;
        this.cancelVoiceDrive(why, true, false);
        if (done) done();
        return;
      }
      if (session.engineering !== this.velocityEngineeringReady() ||
          session.nominal !== this.velocityNominalReady() ||
          this.velocityTargetRejection(session.dir, session.targetCmps)) {
        // V6.3 P0: if STM32 only entered SPEED_STATE_INHIBITED (e.g. insufficient starting torque / stall)
        // while ARM, ownership, CAN and safety interlocks remain healthy, stop the motor cleanly (which
        // resets STM32 SpeedController to IDLE) WITHOUT revoking operator voice authorisation.
        const tel = store.getState().telemetry;
        const recoverableInhibit = tel.velocityState === 'INHIBITED' && this.canVoiceDrive();
        return this.cancelVoiceDrive('VOICE_VELOCITY_LOST', true, !recoverableInhibit);
      }
      if (this.voiceGap) this.voiceGap.max = Math.max(this.voiceGap.max, now - this.voiceGap.last);
      if (this.sendVoiceFrame(session, this.seq++ >>> 0, false)) { session.lastSent = now; if (this.voiceGap) this.voiceGap.last = now; }
      return;
    }
    if (session.decel) {
      const next = session.throttle - Math.max(1, rampDown);
      if (next < 1) {
        const done = session.onDecelDone, why = session.decelReason;
        this.cancelVoiceDrive(why, true, false);
        if (done) done();
        return;
      }
      session.throttle = next;
    } else if (session.dir !== 'STOP') {
      // Live slider tracking (FORWARD/REVERSE only; a steering-only session keeps throttle 0): re-read the user's PWM every tick.
      const raw = Math.round(Number(store.getState().controls.throttlePercent));
      const liveTarget = Number.isFinite(raw) ? Math.max(0, Math.min(this.voiceCommissioning.pwmLimit, raw)) : 0;
      session.target = liveTarget;
      if (liveTarget < 1) {
        // Slider at 0: ramp the output to zero and end THIS session. Raising the slider later never restarts it.
        session.decel = true; session.decelReason = 'VOICE_PWM_ZERO'; session.onDecelDone = () => this.onVoiceDriveEnded?.('VOICE_PWM_ZERO', false);
      } else if (session.throttle < liveTarget) session.throttle = Math.min(liveTarget, session.throttle + (rampUp || 1));
      else if (session.throttle > liveTarget) session.throttle = Math.max(liveTarget, session.throttle - (rampDown || 1));
    }
    // Transmit the refresh before notifying UI subscribers; those may do
    // expensive rendering on the same WebView thread.
    if (this.voiceGap) this.voiceGap.max = Math.max(this.voiceGap.max, now - this.voiceGap.last);
    if (this.sendVoiceFrame(session, this.seq++ >>> 0, false)) { session.lastSent = now; if (this.voiceGap) this.voiceGap.last = now; }
    if (this.voiceDrive === session && (this.voiceTelemetryPwm !== session.throttle || this.voiceTelemetryTarget !== session.target)) {
      this.voiceTelemetryPwm = session.throttle; this.voiceTelemetryTarget = session.target;
      store.update('voice', { requestedPwm: session.target, appliedPwmCommand: session.throttle });
    }
  }
  /**
   * End the running voice drive burst.
   * `revoke` = true  : operator authorisation is withdrawn (link/interlock/safety/manual) -> back to PREVIEW_ONLY.
   * `revoke` = false : the burst simply finished (deadline) -> authorisation stays, next utterance may drive again.
   * Every path that is NOT a plain deadline expiry revokes, so reconnects/faults/mode changes never resume motion.
   */
  cancelVoiceDrive(reason, sendStop = true, revoke = true) {
    const session = this.voiceDrive;
    const voice = store.getState().voice;
    if (!session && voice.executionMode !== 'SUPERVISED_LIVE') return;
    this.voiceEpoch++;
    this.voiceDrive = null;
    const gapNote = session && this.voiceGap ? ` · khoảng cách khung tối đa ${Math.round(this.voiceGap.max)} ms (giới hạn ESP32 150 ms)` : '';
    if (session) {
      clearInterval(this.driveInterval);
      this.driveInterval = null;
      if (sendStop && this.ws === session.socket) this.sendPacket({ cmd: 'STOP' }, true);
    }
    if (revoke) {
      const was = voice.executionMode;
      const vi = REVOKE_REASON_VI[reason] || `ESP32/hệ thống: ${reason}`;
      store.update('voice', { executionMode: 'PREVIEW_ONLY', liveConfirmed: false, liveDeadlineAt: 0,
        liveRejectReason: reason,
        commandStatus: `Quyền lái bằng giọng nói đã bị THU HỒI: ${vi}${gapNote}` });
      if (was === 'SUPERVISED_LIVE') this.recordVoiceAuthTransition('REVOKED', reason, vi);
    } else {
      const msg = session?.engineering && reason === 'VOICE_DEADLINE_EXPIRED'
        ? 'VELOCITY: đã hết cửa sổ xác minh danh định 8 giây — đã yêu cầu dừng. Cần lệnh tiến mới để chạy lại.'
        : reason === 'VOICE_VELOCITY_LOST'
        ? 'VELOCITY: bộ điều tốc dừng an toàn (thiếu mô-men khởi động/kẹt) — xe vẫn ARM và giữ quyền giọng nói.'
        : `VOICE: ${reason}`;
      store.update('voice', { liveDeadlineAt: 0, activeMotionMode: 'STOPPED',
        commandStatus: `${msg}${gapNote}`, lastDriveEnd: reason });
    }
    // Controller bookkeeping only (desired state / resume eligibility). It can NEVER start motion.
    if (session) this.onVoiceDriveEnded?.(reason, revoke);
  }
  /** One structured record per authorisation transition (also kept in store.voice.authLog for the Dashboard). */
  recordVoiceAuthTransition(to, reason, reasonVi = '') {
    const s = store.getState();
    const entry = { at: Date.now(), from: to === 'REVOKED' ? 'SUPERVISED_LIVE' : 'PREVIEW_ONLY',
      to: to === 'REVOKED' ? 'PREVIEW_ONLY' : 'SUPERVISED_LIVE', reason, reason_vi: reasonVi,
      caller: (new Error().stack || '').split('\n').slice(2, 4).map(l => l.trim().replace(/^at\s+/, '').slice(0, 80)).join(' <- '),
      arm: !!s.session.isArmed, ws: this.ws?.readyState ?? -1, ws_state: s.connection.websocket,
      owner: !!s.session.isController, listening: s.voice.status,
      fault_flags: this.pendingAuthContext?.fault_flags ?? s.telemetry.faultFlags ?? null,
      telemetry_fresh: this.pendingAuthContext?.telemetry_fresh ?? (s.telemetry.fresh === true),
      last_error: this.pendingAuthContext?.last_error ?? (this.lastObservedStatusError || '') };
    this.pendingAuthContext = null;
    const log = [...(s.voice.authLog || []), entry].slice(-20);
    store.update('voice', { authLog: log });
    this.recordControlDiagnostic?.(CONTROL_DIAGNOSTIC_REASON.ESP32_STATUS_REASON, { voice_auth: entry.to, reason, ws: entry.ws, arm: entry.arm });
    try { console.info('[VOICE-AUTH]', JSON.stringify(entry)); } catch { /* logging only */ }
  }
  overrideVoiceDrive() {
    if (!this.voiceDrive) return false;
    this.cancelVoiceDrive('MANUAL_OVERRIDE');
    store.update('commandMode', 'MANUAL');
    return true;
  }
  stop(keepVoiceAuthorisation = false) {
    this.activeDistanceMission = null;
    this.pendingDistanceSpeedUpdate = null;
    this.cancelVoiceDrive('STOP', false, !keepVoiceAuthorisation);
    const wasHolding = this.holdActive;
    clearInterval(this.driveInterval);
    this.driveInterval = null;
    this.holdActive = false;
    if (wasHolding) this.recordControlDiagnostic(CONTROL_DIAGNOSTIC_REASON.DRIVE_HOLD_END, { source: 'stop', direction: store.getState().controls.activeDriveCmd });
    this.backpressureSince = this.ws?.bufferedAmount > 0 ? this.backpressureSince : 0;
    const sent = this.sendPacket({ cmd: 'STOP' });
    store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false });
    return sent;
  }
  setCommandMode(mode) {
    if (!['MANUAL', 'VOICE'].includes(mode)) return false;
    if (store.getState().isDemoMode && mode === 'VOICE') return false;
    const current = store.getState().commandMode;
    if (current === mode) return true;
    // A mode switch is a STOP barrier. It never arms or resumes a command.
    this.stop();
    store.update('commandMode', mode);
    store.addLog('INFO', 'VOICE', `Nguồn lệnh chuyển sang ${mode}`);
    return true;
  }
  static get INTENT_CLEARING_SOURCES() { return ['user_disarm', 'release_control', 'window_blur', 'document_hidden', 'pagehide', 'websocket_disconnect_user']; }
  cancelControl(send = true, source = 'user_disarm') {
    this.activeDistanceMission = null;
    this.pendingDistanceSpeedUpdate = null;
    if (WebSocketAdapter.INTENT_CLEARING_SOURCES.includes(source)) { this._applyArmTransition({ type: 'USER_DISARM', source }); }
    this.cancelVoiceDrive(source, false);
    const wasActive = this.armedByUser || this.armRequested || this.holdActive || store.getState().session.isArmed || store.getState().session.armPending;
    const wasArmed = this.armedByUser || this.holdActive || store.getState().session.isArmed;
    if (wasActive && send) {
      const reason = source === 'window_blur' ? CONTROL_DIAGNOSTIC_REASON.WINDOW_BLUR :
        source === 'document_hidden' ? CONTROL_DIAGNOSTIC_REASON.TAB_HIDDEN :
        source === 'pagehide' ? CONTROL_DIAGNOSTIC_REASON.PAGEHIDE :
        source === 'websocket_disconnect' ? CONTROL_DIAGNOSTIC_REASON.WEBSOCKET_DISCONNECT :
        source === 'web_telemetry_timeout' ? CONTROL_DIAGNOSTIC_REASON.TELEMETRY_TIMEOUT :
        source === 'arm_ack_timeout' ? CONTROL_DIAGNOSTIC_REASON.ARM_ACK_TIMEOUT :
        source === 'release_control' ? CONTROL_DIAGNOSTIC_REASON.RELEASE_CONTROL :
        source === 'hold_watchdog_gate' ? CONTROL_DIAGNOSTIC_REASON.CONTROL_GATE_DISARM : CONTROL_DIAGNOSTIC_REASON.USER_DISARM;
      if (!['window_blur', 'document_hidden', 'pagehide', 'websocket_disconnect'].includes(source)) {
        this.recordControlDiagnostic(reason, { source, was_armed: wasArmed, was_holding: this.holdActive,
          timeout_age_ms: source === 'web_telemetry_timeout' && this.lastTelemetry ? Date.now() - this.lastTelemetry : null,
          timeout_limit_ms: source === 'web_telemetry_timeout' ? 350 : source === 'arm_ack_timeout' ? 1500 : null,
          last_drive_age_ms: this.lastDriveSentAt ? Math.max(0, Date.now() - this.lastDriveSentAt) : null });
      }
    }
    if (send && wasArmed) this.recordWebDisarmDiagnostic(source);
    this.holdActive = this.armRequested = false;
    if (this.armedByUser) this._applyArmTransition({ type: 'MOTION_INHIBITED', source });   // local motion cancel: intent kept unless cleared above
    if (send) { this.sendPacket({ cmd: 'STOP' }, true); this.sendPacket({ cmd: 'DISARM' }, true); }
    store.update('session', { isArmed: false, armPending: false, ...(send && wasActive ? { lastWebDisarmSource: source } : {}) });
    store.update('controls', { activeDriveCmd: 'STOP', isPointerHolding: false, steeringAngleDeg: 0 });
  }
  recordWebDisarmDiagnostic(reason) {
    if (this.firstWebDisarmDiagnostic) return;
    const state = store.getState();
    const now = Date.now();
    this.firstWebDisarmDiagnostic = {
      timestamp_epoch_ms: now,
      monotonic_ms: typeof performance !== 'undefined' && Number.isFinite(performance.now()) ? performance.now() : now,
      event_id: this.controlDiagnosticSeq,
      reason, source: 'web',
      controller_id: state.session.controllerId || this.clientId || 0,
      websocket_state: this.ws?.readyState ?? -1,
      buffered_amount: Number(this.ws?.bufferedAmount) || 0,
      backpressure_age_ms: this.backpressureSince ? Math.max(0, now - this.backpressureSince) : 0,
      last_drive_age_ms: this.lastDriveSentAt ? Math.max(0, now - this.lastDriveSentAt) : null,
      fault_flags: this.lastObservedFaultFlags ?? state.telemetry.faultFlags ?? null,
      can_state: state.connection.canBus,
      vehicle_state: this.lastObservedTelemetryState?.vehicle_state ?? state.telemetry.vehicleState ?? null,
      is_estop: this.lastObservedTelemetryState?.is_estop ?? state.safety.isEstopActive,
      stm32_is_armed: this.lastObservedTelemetryState?.is_armed ?? null,
      esp32_control_armed: this.lastObservedTelemetryState?.control_armed ?? null
    };
    store.update('session', { lastWebDisarmSource: reason, lastWebDisarmDiagnostic: this.firstWebDisarmDiagnostic });
  }
  releaseControl() { this.cancelControl(true, 'release_control'); this.sendPacket({ cmd: 'RELEASE_CONTROL' }); }
  sendEmergencyStop() { this._applyArmTransition({ type: 'ESTOP', source: 'estop' }); this.cancelControl(false); return this.sendPacket({ cmd: 'ESTOP', action: 'HALT_NOW' }); }
  clearFault() { this.cancelControl(false); return this.sendPacket({ cmd: 'CLEAR_FAULT' }); }
}
export const wsAdapter = new WebSocketAdapter({
  voiceCommissioning: {
    // Commissioning 2026-11-26: open-loop PWM voice drive enabled, 25% PWM cap.
    // Group A: ONE voice session is kept alive by 40 ms frames (same mechanism as the manual D-pad); the ESP32
    // stops it on a >150 ms frame gap, E-STOP, ARM/ownership/fault loss, and at the sustainedMs ceiling (never renewed).
    approved: true,
    // pwmLimit removed in v4: the Web PWM slider is the single source of truth.
    // ESP32 caps at CMD_THROTTLE_TEST_LIMIT_PCT (100%); slider is clamped to 100 on the way out.
    pwmLimit: 100,    // application PWM ceiling; slider selects the actual target below this
    durationMs: 1000,
    latched: true,   // no fixed total movement duration; safety = 150 ms frame freshness + ownership/ARM/fault checks
    rampUp: 2,        // % per 40 ms frame  (~2.0 s to 100%)
    rampDown: 4       // % per 40 ms frame  (~1.0 s from 100% to 0)
  }
});
store.subscribe('controls', c => {
  if (store.getState().isDemoMode) return;
  if (store.getState().commandMode !== 'MANUAL') return;
  if (wsAdapter.holdActive && c.activeDriveCmd === 'STOP') { wsAdapter.stop(); return; }
  if (c.steeringAngleDeg === wsAdapter.lastSteer) return;
  wsAdapter.lastSteer = c.steeringAngleDeg;
  if (wsAdapter.canDrive()) wsAdapter.sendDriveCommand(wsAdapter.holdActive ? c.throttlePercent : 0, c.steeringAngleDeg, wsAdapter.holdActive ? c.activeDriveCmd : 'STOP');
});
