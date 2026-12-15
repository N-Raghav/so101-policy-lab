import { useRef } from 'react';
import { useBeforePhysicsStep } from 'mujoco-react';

// SHAPE's first browser-side integration: a final position/rate gate around
// whatever controller wrote data.ctrl (expert, ACT, or teleop).
const LIMITS: Array<[number, number]> = [
  [-1.91986, 1.91986],
  [-1.74533, 1.74533],
  [-1.69, 1.69],
  [-1.65806, 1.65806],
  [-2.74385, 2.84121],
  [-0.17453, 1.74533],
];
const MAX_RATE = [2.0, 2.0, 2.0, 2.5, 3.0, 4.0];

export function ShapeSafetyGate() {
  const previous = useRef<number[] | null>(null);
  const previousTime = useRef<number | null>(null);
  const stats = useRef({ execute: 0, retime: 0, reject: 0, steps: 0, lastReport: 0 });
  const lastPublish = useRef(0);
  useBeforePhysicsStep(({ data }) => {
    const now = Number(data.time);
    const dt = previousTime.current == null ? 0.002 : Math.max(1e-4, now - previousTime.current);
    const before = previous.current ?? Array.from(data.ctrl.subarray(0, 6));
    let changed = false;
    for (let i = 0; i < 6; i++) {
      const lo = Math.max(LIMITS[i][0], before[i] - MAX_RATE[i] * dt);
      const hi = Math.min(LIMITS[i][1], before[i] + MAX_RATE[i] * dt);
      const raw = data.ctrl[i];
      data.ctrl[i] = Math.min(hi, Math.max(lo, raw));
      changed ||= Math.abs(data.ctrl[i] - raw) > 1e-8;
    }
    stats.current.steps++;
    stats.current[changed ? 'retime' : 'execute']++;
    if (now - stats.current.lastReport >= 1.0) {
      stats.current.lastReport = now;
      (window as unknown as { __shapeStats?: unknown }).__shapeStats = {
        execute: stats.current.execute,
        retime: stats.current.retime,
        reject: stats.current.reject,
        steps: stats.current.steps,
        rate_hz: stats.current.steps / Math.max(now, 1e-6),
      };
      console.info('[SHAPE]', (window as unknown as { __shapeStats?: unknown }).__shapeStats);
    }
    // Optional local bridge: the browser never receives the Cyberwave key.
    if (now - lastPublish.current >= 0.05) {
      lastPublish.current = now;
      void fetch('http://127.0.0.1:8765/action', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ timestamp: Date.now() / 1000, positions: Array.from(data.ctrl.subarray(0, 6)), shape: {
          decision: changed ? 'retime' : 'execute', safety_clamp_active: changed,
          stats: { ...stats.current },
        }}),
      }).catch(() => undefined);
    }
    previous.current = Array.from(data.ctrl.subarray(0, 6));
    previousTime.current = now;
  });
  return null;
}
