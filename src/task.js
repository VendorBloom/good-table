// One attempt: stand, try to walk, get a mark. Also the honest exam that is never used for learning.
import { Sim } from './sim.js'; import { Gait } from './gait.js'; import { Rng } from './dmath.js';
export const WEIGHTS = { go: 14, cap: 0.6, side: 3, yaw: 3, stay: 0.5, step: 0.6, tilt: 10, low: 1.6, slip: 0.8, shake: 0.0008, bump: 0.005, effort: 0.02, keep: 0 };
// after a cut the old trick of throwing itself forwards must not pay: the way counts less the sooner it falls
export const CUT_WEIGHTS = { ...WEIGHTS, keep: 1, stay: 1.5 };
// Short attempts first, longer ones when it can stand.
export function lengthAt(gen) { return gen < 12 ? 4 : gen < 45 ? 6 : 8; }
export function makeAttempt(model, opt = {}) { const sim = new Sim(model, opt), gait = new Gait(model); return { sim, gait, feet: model.pk.filter(k => k === 'foot' || k === 'stump').length }; }
export function attempt(A, genes, { T = 6, seed = 0, noise = 1, W = WEIGHTS, onStep, exam = 0 } = {}) {
  const { sim, gait } = A, m = sim.m, r = new Rng(seed * 7919 + 17), dt = sim.dt; gait.setGenes(genes); gait.reset(); gait.goal = 0; gait.line = 0;
  sim.mu = noise ? 0.62 + 0.3 * r.u() : 0.8; sim.stand(0, 0, noise * 0.4 * (r.u() - 0.5), 0.002); sim.kin(); const h0 = sim.p[1];
  if (noise) { sim.u[3] = 0.15 * (r.u() - 0.5); sim.u[5] = 0.15 * (r.u() - 0.5); }
  const N = Math.round(T / dt), every = Math.round(1 / (60 * dt)); let i = 0, low = 0, air = 0, side = 0, yaw = 0, tilt = 0, slip = 0, shake = 0, bump = 0, eff = 0, high = 0, k = 0, down = 0, fell = false, w0 = 0, w1 = 0, w2 = 0, v1 = 0, x5 = -1, maxz = 0;
  for (; i < N; i++) {
    gait.drive(sim); sim.step(); if (onStep) onStep(sim, i);
    for (let c = 0; c < sim.nc; c++) { const p = sim.row.pt[c]; if (sim.hit[p]) slip += dt * Math.sqrt(sim.cv[3 * p + 1] ** 2 + sim.cv[3 * p + 2] ** 2); }
    if (i % every === every - 1) {
      const u = sim.u, R = sim.R, q = dt * every; k++; for (let c = 0; c < m.np; c++) if (m.pk[c] === 'foot' || m.pk[c] === 'stump') { const g = sim.gap[c]; high += g > 0 ? g : 0; air += g > 0.03 ? 1 : g > 0.004 ? g / 0.03 : 0; } low += Math.max(0, 1 - sim.p[1] / h0); side += Math.abs(sim.p[2]); yaw += gait.yaw * gait.yaw; tilt += R[1] * R[1] + R[7] * R[7];
      const a = (u[0] - w0) / q, b = (u[1] - w1) / q, c = (u[2] - w2) / q, d = (u[4] - v1) / q; shake += a * a + b * b + c * c; bump += d * d; w0 = u[0]; w1 = u[1]; w2 = u[2]; v1 = u[4];
      for (let j = 1; j < m.n; j++) eff += Math.abs(sim.tau[j] * u[5 + j]) * q;
      if (Math.abs(sim.p[2]) > maxz) maxz = Math.abs(sim.p[2]); if (x5 < 0 && sim.p[0] >= 5) { x5 = sim.t; A.z5 = sim.p[2]; if (exam) { i++; break; } }
      if (R[4] < 0.55 || sim.p[1] < h0 * 0.55) { if (++down > 6) { fell = true; break; } } else down = 0;
    }
  }
  const time = i * dt, x = sim.p[0]; if (exam && x5 > 0) T = time; const s = Math.min(x / T, W.cap), alive = time / T, km = 1 / k;
  const drag = slip / (slip + Math.max(0, x) + 0.05), bad = W.tilt * tilt * km + W.low * low * km + W.slip * drag + W.shake * Math.min(3000, shake * km) + W.bump * Math.min(400, bump * km) + W.effort * eff / (m.total * T);
  // go: metres per second, worth less when it is ugly. step: feet that leave the floor (a third of the time is enough). stay: time on its feet.
  const lift = Math.min(1, air * every * dt / (A.feet * T) / 0.3), hold = W.keep ? (W.keep === 1 ? alive : alive * alive) : 1, f = (s > 0 ? W.go * s * hold / (1 + bad) : W.go * s) + W.step * lift + W.stay * alive - W.side * Math.min(1.2, 2 * side * km) - W.yaw * Math.min(1, yaw * km);
  return { f, pass: x5 > 0 && Math.abs(A.z5) < 0.6, x, z: sim.p[2], fell, time, x5, z5: x5 > 0 ? A.z5 : 0, maxz, tilt: Math.sqrt(tilt * km), low: low * km, lift, high: high * km / A.feet, slip: slip / Math.max(0.3, Math.abs(x)), shake: shake * km, bump: bump * km, effort: eff / (m.total * T) };
}
// Exam: other floor, other push, 20 seconds. Pass = five metres, never fallen before that, not more than 0.6 m off the line.
export function exam(A, genes, seed = 1) { const r = attempt(A, genes, { T: 20, seed: 100000 + seed }); return r; }
