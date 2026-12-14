/**
 * Coalesce purely visual renders: however many store updates arrive, paint at most once per animation frame,
 * always reading the LATEST state at paint time. Never use for safety/authorisation logic.
 */
export function coalesceVisual(render) {
  let pending = false;
  const raf = (typeof requestAnimationFrame === 'function') ? requestAnimationFrame : (fn => setTimeout(fn, 16));
  const run = () => { pending = false; render(); };
  const scheduled = () => { if (pending) return; pending = true; raf(run); };
  scheduled.flush = () => { pending = false; render(); };
  return scheduled;
}
