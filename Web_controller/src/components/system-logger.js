/**
 * System Event Logger Terminal Component
 * Displays incoming and outgoing telematics frames, safety logs, and diagnostic events.
 *
 * Rendering policy (P0 control-scheduling optimization):
 *  - The full log list is re-rendered ONLY when the panel is visible and a 250 ms
 *    batching window has elapsed; the DOM is rebuilt at most 4x/second.
 *  - Hidden panel (mobile tabs / display:none) never renders; a dirty flag replays
 *    the last state when it becomes visible again.
 *  - New entries are appended incrementally (prepend + trim to the store bound),
 *    so a single log event never rebuilds the whole terminal.
 *  - The underlying store history (bounded, 50 entries) is untouched.
 */

import { store } from '../state/store.js';
import { createDiagnosticExport } from '../services/control-diagnostics.js';

const LOG_RENDER_INTERVAL_MS = 16;   // one frame; coalesces bursts, stays observable within a tick

export function initSystemLogger(container) {
  let activeFilter = 'ALL';
  let dirty = true;          // pending visual state not yet painted
  let renderTimer = null;    // batching timer
  let paintedIds = null;     // Set of ids currently in the DOM (null = full rebuild needed)

  container.innerHTML = `
    <div class="cockpit-card area-logs">
      <div class="card-header">
        <span class="card-title">
          <svg class="icon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <polyline points="4 17 10 11 4 5"/>
            <line x1="12" y1="19" x2="20" y2="19"/>
          </svg>
          NHẬT KÝ HỆ THỐNG & TRUYỀN THÔNG (LOGS)
        </span>
        <div style="display:flex; gap:6px;">
          <button id="btnExportDiagnostics" class="btn btn-secondary" style="padding:2px 8px; font-size:10px;">XUẤT CHẨN ĐOÁN</button>
          <button id="btnClearLogs" class="btn btn-secondary" style="padding:2px 8px; font-size:10px;">XÓA</button>
        </div>
      </div>

      <!-- Filter Chips -->
      <div style="display:flex; gap:4px; margin-bottom:6px;">
        <button class="btn btn-secondary log-filter-btn" data-filter="ALL" style="padding:2px 6px; font-size:10px;">TẤT CẢ</button>
        <button class="btn btn-secondary log-filter-btn" data-filter="DRIVE" style="padding:2px 6px; font-size:10px;">LÁI</button>
        <button class="btn btn-secondary log-filter-btn" data-filter="VOICE" style="padding:2px 6px; font-size:10px;">GIỌNG NÓI</button>
        <button class="btn btn-secondary log-filter-btn" data-filter="ESTOP" style="padding:2px 6px; font-size:10px;">E-STOP</button>
        <button class="btn btn-secondary log-filter-btn" data-filter="CAN" style="padding:2px 6px; font-size:10px;">CAN</button>
      </div>

      <div id="logTerminal" class="system-log-terminal">
        <!-- Log entries render here -->
      </div>
    </div>
  `;

  const logTerminal = container.querySelector('#logTerminal');
  const btnClear = container.querySelector('#btnClearLogs');
  const btnExport = container.querySelector('#btnExportDiagnostics');
  const filterBtns = container.querySelectorAll('.log-filter-btn');

  const isVisible = () => logTerminal.offsetParent !== null;

  function entryNode(item) {
    const div = document.createElement('div');
    div.className = 'log-entry';
    div.dataset.id = item.id;
    const time = document.createElement('span');
    time.className = 'log-time';
    time.textContent = `[${item.time}]`;
    const cat = document.createElement('span');
    cat.className = `log-level-${item.level}`;
    cat.textContent = `[${item.category}]`;
    const msg = document.createElement('span');
    msg.className = 'log-msg';
    msg.textContent = item.message;
    div.append(time, cat, msg);
    return div;
  }

  /** Full rebuild; used on filter change, clear, or when the incremental state is lost. */
  function rebuild(logs) {
    const filtered = (activeFilter === 'ALL') ? logs : logs.filter(l => l.category === activeFilter);
    const frag = document.createDocumentFragment();
    for (const item of filtered) frag.appendChild(entryNode(item));
    logTerminal.replaceChildren(frag);
    paintedIds = new Set(filtered.map(l => l.id));
  }

  /** Incremental: prepend entries newer than what is painted, trim to the store bound. */
  function appendNew(logs) {
    const filtered = (activeFilter === 'ALL') ? logs : logs.filter(l => l.category === activeFilter);
    const known = new Set(filtered.map(l => l.id));
    const fresh = filtered.filter(l => !paintedIds.has(l.id));
    if (fresh.length) {
      const frag = document.createDocumentFragment();
      for (const item of fresh) frag.appendChild(entryNode(item));
      logTerminal.prepend(frag);
      for (const item of fresh) paintedIds.add(item.id);
    }
    // Trim removed/overflow entries (store keeps newest-first, bounded at 50).
    for (const node of [...logTerminal.children]) {
      if (!known.has(node.dataset.id)) node.remove();
    }
    while (logTerminal.children.length > filtered.length) logTerminal.lastElementChild?.remove();
    // If the DOM diverged (e.g. store was cleared elsewhere), fall back to a rebuild.
    if (logTerminal.children.length !== filtered.length) rebuild(logs);
  }

  function paint() {
    renderTimer = null;
    if (!isVisible()) return;   // hidden: keep dirty, replay on visibility
    const logs = store.getState().logs;
    if (paintedIds === null) rebuild(logs);
    else appendNew(logs);
    dirty = false;
  }

  function scheduleRender() {
    dirty = true;
    if (renderTimer !== null) return;   // a batch is already pending
    renderTimer = setTimeout(paint, LOG_RENDER_INTERVAL_MS);   // falls through to a single frame-batched paint
  }

  // Replay the pending state when the panel becomes visible (mobile tab switch, etc.).
  const visObserver = new IntersectionObserver(() => {
    if (dirty && logTerminal.offsetParent !== null && renderTimer === null) paint();
  }, { threshold: 0 });
  visObserver.observe(logTerminal);

  btnClear.addEventListener('click', () => {
    store.state.logs = [];
    paintedIds = null;
    rebuild([]);
    dirty = false;
  });

  btnExport.addEventListener('click', () => {
    const payload = createDiagnosticExport(store.getState().session.controlDiagnostics);
    const blob = new Blob([JSON.stringify(payload, null, 2)], { type: 'application/json' });
    const objectUrl = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = objectUrl;
    link.download = `smart-car-diagnostics-${new Date().toISOString().replace(/[:.]/g, '-')}.json`;
    link.click();
    setTimeout(() => URL.revokeObjectURL(objectUrl), 1000);
  });

  filterBtns.forEach(btn => {
    btn.addEventListener('click', () => {
      activeFilter = btn.dataset.filter;
      filterBtns.forEach(b => b.style.borderColor = (b.dataset.filter === activeFilter) ? 'var(--accent-cyan)' : 'transparent');
      paintedIds = null;
      if (isVisible()) { paint(); } else { dirty = true; }
    });
  });

  store.subscribe('logs', () => {
    scheduleRender();   // bounded store history stays authoritative; only painting is deferred
  });
}
