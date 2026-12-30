import { useRef } from 'react';
import { useBeforePhysicsStep } from 'mujoco-react';

// SHAPE browser gate: the final position/rate check on whatever controller wrote
// data.ctrl (expert, ACT, or teleop). Limits come from
// configs/safety_limits_calibrated.yaml (scripts/calibrate_shape.py):
//   * position: intersection of safety_limits.yaml and the model ctrlrange
//   * rate: 4 rad/s for arm joints, 7 rad/s for the gripper. The old 1.0 rad/s gripper
//     limit made every clean grasp fail; 2 rad/s arm limits slowed clean runs 25%.
// Rates are enforced every physics step with path-preserving scaling (all arm joints
// slowed by the same factor), but decisions are counted once per 35 ms
// policy tick (as in the Python benchmark), so retime % is per action, not per step.
// A non-finite command is rejected: the previous safe command is held.
//
// This gate is the static part of SHAPE only. The residual health monitor and
// per-joint capability need a healthy reference model and run in the Python path
// (scripts/shape_benchmark.py, scripts/stream_to_cyberwave.py).
const LIMITS: Array<[number, number]> = [
  [-1.91986, 1.91986],
  [-1.74533, 1.74533],
  [-1.69, 1.5708],
  [-1.65806, 1.65806],
  [-2.74385, 2.79253],
  [-0.17453, 1.74533],
];
const MAX_RATE = [4.0, 4.0, 4.0, 4.0, 4.0, 7.0];
const TICK_S = 0.035;

type Decision = 'execute' | 'retime' | 'reject';

export function ShapeSafetyGate() {
  const previous = useRef<number[] | null>(null);
  const previousTime = useRef<number | null>(null);
  const tick = useRef<{ start: number; worst: Decision }>({ start: 0, worst: 'execute' });
  const stats = useRef({ execute: 0, retime: 0, reject: 0, steps: 0, decisions: 0, lastReport: 0 });
  const lastPublish = useRef(0);
  useBeforePhysicsStep(({ data }) => {
    const now = Number(data.time);
    if (previousTime.current != null && now < previousTime.current) {
      // Simulation reset (new episode): start fresh.
      previous.current = null;
      tick.current = { start: now, worst: 'execute' };
    }
    const dt = previousTime.current == null ? 0.002 : Math.max(1e-4, now - previousTime.current);
    const before = previous.current ?? Array.from(data.ctrl.subarray(0, 6));
    let decision: Decision = 'execute';
    let finite = true;
    for (let i = 0; i < 6; i++) finite &&= Number.isFinite(data.ctrl[i]);
    if (!finite) {
      for (let i = 0; i < 6; i++) data.ctrl[i] = before[i];
      decision = 'reject';
    } else {
      // Path-preserving retime: scale the whole arm step (joints 0-4) by the factor the
      // most-limited joint needs, so the gripper path keeps its shape. The gripper (5) is
      // scaled by the same factor and also limited by its own rate.
      const raw = Array.from(data.ctrl.subarray(0, 6));
      const target = raw.map((v, i) => Math.min(LIMITS[i][1], Math.max(LIMITS[i][0], v)));
      let scale = 1;
      for (let i = 0; i < 5; i++) {
        const delta = Math.abs(target[i] - before[i]);
        if (delta > 1e-12) scale = Math.min(scale, (MAX_RATE[i] * dt) / delta);
      }
      for (let i = 0; i < 6; i++) {
        const delta = target[i] - before[i];
        // The gripper is slowed by the same factor so it stays in step with the arm: a chunking
        // policy (ACT) encodes timing, and an unscaled gripper opened before the arm arrived.
        const step = i < 5 ? delta * scale : Math.max(-MAX_RATE[i] * dt, Math.min(MAX_RATE[i] * dt, delta * scale));
        data.ctrl[i] = before[i] + step;
        if (Math.abs(data.ctrl[i] - raw[i]) > 1e-8) decision = 'retime';
      }
    }
    stats.current.steps++;
    const rank = { execute: 0, retime: 1, reject: 2 } as const;
    if (rank[decision] > rank[tick.current.worst]) tick.current.worst = decision;
    if (now - tick.current.start >= TICK_S) {
      stats.current[tick.current.worst]++;
      stats.current.decisions++;
      tick.current = { start: now, worst: 'execute' };
    }
    if (now - stats.current.lastReport >= 1.0) {
      stats.current.lastReport = now;
      (window as unknown as { __shapeStats?: unknown }).__shapeStats = {
        execute: stats.current.execute,
        retime: stats.current.retime,
        reject: stats.current.reject,
        steps: stats.current.decisions,
        physics_steps: stats.current.steps,
        rate_hz: stats.current.decisions / Math.max(now, 1e-6),
      };
      console.info('[SHAPE]', (window as unknown as { __shapeStats?: unknown }).__shapeStats);
    }
    // Optional local bridge: the browser never receives the Cyberwave key.
    if (now - lastPublish.current >= 0.05) {
      lastPublish.current = now;
      void fetch('http://127.0.0.1:8765/action', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ timestamp: Date.now() / 1000, positions: Array.from(data.ctrl.subarray(0, 6)), shape: {
          decision, safety_clamp_active: decision !== 'execute',
          stats: { ...stats.current },
        }}),
      }).catch(() => undefined);
    }
    previous.current = Array.from(data.ctrl.subarray(0, 6));
    previousTime.current = now;
  });
  return null;
}
