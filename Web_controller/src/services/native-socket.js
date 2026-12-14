/**
 * WebSocket-compatible facade over the Android restricted bridge `SmartCarNativeWs`.
 * Used only when the page runs inside com.smartcar.controller, whose WebView cannot open sockets on the
 * Internet-less ESP32 AP. The adapter keeps its exact logic: same JSON frames, same readyState/bufferedAmount rules.
 *
 * Safety properties:
 *  - every event carries the native connection generation; events of any other generation are dropped, so a
 *    late frame from an old connection can never reach a newer adapter session;
 *  - send() returns nothing and queues nothing unless the socket is OPEN (no replay after reconnect);
 *  - there is no URL parameter: the endpoint is fixed natively.
 */
const CONNECTING = 0, OPEN = 1, CLOSING = 2, CLOSED = 3;

export function nativeWsAvailable(win = globalThis.window) {
  const b = win?.SmartCarNativeWs;
  return !!b && typeof b.connect === 'function' && typeof b.send === 'function';
}

export class NativeSocket {
  static CONNECTING = CONNECTING; static OPEN = OPEN; static CLOSING = CLOSING; static CLOSED = CLOSED;

  constructor(win = globalThis.window) {
    this.win = win;
    this.bridge = win.SmartCarNativeWs;
    this.readyState = CONNECTING;
    this.onopen = this.onmessage = this.onclose = this.onerror = null;
    this.generation = null;
    // One dispatcher per window; the newest NativeSocket owns it, older ones are inert.
    win.__scWsEvent = (type, gen, payload) => this._event(type, gen, payload);
    this.generation = Number(this.bridge.connect());
  }

  get bufferedAmount() { try { return Number(this.bridge.bufferedAmount()) || 0; } catch { return 0; } }

  _event(type, gen, payload) {
    if (this.readyState === CLOSED) return;
    if (this.generation === null || Number(gen) !== this.generation) return; // stale connection: drop
    if (type === 'open') {
      this.readyState = OPEN;
      this.onopen?.({});
    } else if (type === 'message') {
      if (this.readyState === OPEN) this.onmessage?.({ data: payload });
    } else if (type === 'close') {
      const wasConnecting = this.readyState === CONNECTING;
      this.readyState = CLOSED;
      const [code, ...rest] = String(payload ?? '1006:').split(':');
      if (wasConnecting) this.onerror?.({});
      this.onclose?.({ code: Number(code) || 1006, reason: rest.join(':'), wasClean: Number(code) === 1000 });
    }
  }

  send(text) {
    if (this.readyState !== OPEN) throw new Error('NativeSocket not open');
    if (!this.bridge.send(String(text))) throw new Error('NativeSocket send failed');
  }

  close(code = 1000, reason = '') {
    if (this.readyState === CLOSED || this.readyState === CLOSING) return;
    this.readyState = CLOSING;
    try { this.bridge.close(code, String(reason)); } catch { /* bridge gone */ }
  }
}
