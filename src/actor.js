// One piece of furniture on the stage: tries, falls, kicks a little, is set on its feet again by an unseen hand, tries again.
import { compile, compilePiece, cutSpec } from './body.js'; import { Sim } from './sim.js'; import { Gait } from './gait.js'; import { dcos, dsin } from './dmath.js';
export class Actor {
  constructor(data, { x = 0, z = 0, yaw = 0, opt = {} } = {}) { this.data = data; this.cuts = {}; this.opt = opt; this.line = z; this.pieces = []; this.fresh(); this.sim.stand(x, z, yaw); this.state = 'walk'; this.t = 0; this.falls = 0; this.start = x; this.genes = null; this.acc = 0; }
  fresh() { this.hold = this.halt = null; this.model = compile(this.data, this.cuts); this.sim = new Sim(this.model, this.opt); this.gait = new Gait(this.model); this.gait.line = this.line; const s = new Sim(this.model); s.stand(); this.h0 = s.p[1]; this.dirty = true; if (this.genes) this.gait.setGenes(this.genes); }
  brain(g) { this.genes = Float64Array.from(g); this.gait.setGenes(this.genes); }
  try(g) { if (g) this.brain(g); this.gait.reset(); this.hold = this.halt = null; this.state = 'walk'; this.t = 0; this.start = this.sim.p[0]; this.down = 0; this.sim.wrench.fill(0); this.ontry?.(this); }
  // learn while walking: glide towards a newer brain instead of jumping
  toward(g, k) { for (let i = 0; i < g.length; i++) this.genes[i] += (g[i] - this.genes[i]) * k; this.gait.setGenes(this.genes); }
  step() {
    const s = this.sim, dt = s.dt, m = this.model; this.t += dt;
    if (this.state === 'walk' || this.state === 'down') {
      this.gait.drive(s); const kick = this.kick ?? 0.9; if (this.state === 'down' && this.t > kick) for (let i = 1; i < m.n; i++) s.target[i] *= Math.max(0, 1 - (this.t - kick) * 3); // kick = how long it goes on trying while it lies there
      s.step(); if (this.halt && this.state === 'walk' && --this.halt.n <= 0) { this.hold = this.halt.way ? Float64Array.from(s.target) : null; this.halt = null; this.state = 'ready'; this.t = 0; return; } const low = s.R[4] < 0.5 || s.p[1] < this.h0 * 0.5; this.down = low ? (this.down || 0) + 1 : 0;
      if (this.state === 'walk' && this.down > 40) { this.state = 'down'; this.t = 0; this.falls++; this.onfall && this.onfall(this); }
      else if (this.state === 'down' && this.t > (this.rest ?? 1.5)) { this.state = 'help'; this.t = 0; }
    } else if (this.state === 'help') { // springs on the seat, nothing else
      for (let i = 1; i < m.n; i++) s.target[i] = 0; s.kin(); const R = s.R, u = s.u, M = m.total, W = s.wrench, k = Math.min(1, this.t / 0.5), hy = this.h0 + (this.upT === undefined || this.t < this.upT + 0.35 ? 0.05 : 0);
      // turn the up axis back to up: axis = up x world up, full strength when it lies on its back; strength follows the real inertia
      let ax = -R[7], az = R[1]; const sn = Math.sqrt(ax * ax + az * az), yaw = Math.atan2(-R[6], R[0]), I = Math.max(s.J[0], s.J[2], 0.05);
      if (R[4] < 0) { if (sn < 0.15) { ax = R[0]; az = R[6]; } else { ax /= sn; az /= sn; } }
      W[0] = I * (60 * k * ax - 12 * u[0]); W[1] = Math.max(s.J[1], 0.05) * ((R[4] > 0.8 ? -30 * k * yaw : 0) - 9 * u[1]); W[2] = I * (60 * k * az - 12 * u[2]);
      const up = R[4] > 0.9 ? hy : this.h0 * 1.15; // lift it clear of the floor while it turns
      W[3] = M * (-6 * u[3]); W[4] = M * (9.81 * k + 46 * k * (up - s.p[1]) - 11 * u[4]); W[5] = M * (12 * k * (this.line - s.p[2]) - 7 * u[5]);
      s.step(); if (R[4] > 0.9 && this.upT === undefined) this.upT = this.t; if (this.upT !== undefined && this.t > this.upT + 0.7 && R[4] > 0.985 || this.t > 4) { W.fill(0); this.upT = undefined; this.state = 'ready'; this.t = 0; }
    } else { for (let i = 1; i < m.n; i++) s.target[i] = this.hold ? this.hold[i] : 0; s.step(); }
    if (!(Math.abs(s.p[1]) < 20 && Math.abs(s.u[4]) < 1e3)) { this.fresh(); this.sim.stand(this.safe || this.start, this.line); this.state = 'ready'; this.t = 0; this.rescued = (this.rescued || 0) + 1; } else this.safe = s.p[0]; // last net, should never be needed
    for (const p of this.pieces) if (p.t < 5) { p.t += dt; p.sim.step(); }
  }
  // saw: linkName and how much of it stays. The rest falls off as a body of its own.
  cut(link, keep) {
    const old = this.sim, om = this.model, li = om.names.indexOf(link); if (li < 1) return null; old.kin();
    const pm = compilePiece(this.data, link, keep, this.cuts); let piece = null;
    if (pm) { const ps = new Sim(pm, this.opt), a = 9 * li, b = 3 * li, R = old.R; for (let k = 0; k < 3; k++) ps.p[k] = old.p[k] + old.r[b + k] - R[a + 3 * k + 1] * keep; ps.q.set(quat(R, a)); const w = [old.w[b], old.w[b + 1], old.w[b + 2]]; ps.u.set([w[0], w[1], w[2], old.u[3], old.u[4], old.u[5]]); const out = Math.sign(om.anchor[3 * li + 2] || 1); ps.u[5] += 0.5 * (om.side[li] || out); ps.u[0] += 2.2 * (om.side[li] || out); for (let i = 1; i < pm.n; i++) { const j = om.names.indexOf(pm.names[i]); if (j > 0) ps.th[i] = old.th[j]; } piece = { sim: ps, model: pm, t: 0 }; this.pieces.push(piece); }
    this.cuts = { ...this.cuts, [link]: keep }; const was = { p: Float64Array.from(old.p), q: Float64Array.from(old.q), u: Float64Array.from(old.u), th: Float64Array.from(old.th) }, ph = this.gait.phase, gt = this.gait.t; this.fresh(); const s = this.sim, m = this.model;
    s.p.set(was.p); s.q.set(was.q); for (let i = 0; i < 6; i++) s.u[i] = was.u[i]; for (let i = 1; i < m.n; i++) { const j = om.names.indexOf(m.names[i]); s.th[i] = was.th[j]; s.u[5 + i] = was.u[5 + j]; } this.gait.phase = ph; this.gait.t = gt; this.down = 0; return piece;
  }
  cutAt(leg, f) { const c = cutSpec(this.data, leg, f); return this.cut(c.link, c.keep); }
}
export function quat(R, a = 0) { const m = k => R[a + k], t = m(0) + m(4) + m(8); let w, x, y, z, s; if (t > 0) { s = Math.sqrt(t + 1) * 2; w = s / 4; x = (m(7) - m(5)) / s; y = (m(2) - m(6)) / s; z = (m(3) - m(1)) / s; } else if (m(0) > m(4) && m(0) > m(8)) { s = Math.sqrt(1 + m(0) - m(4) - m(8)) * 2; w = (m(7) - m(5)) / s; x = s / 4; y = (m(1) + m(3)) / s; z = (m(2) + m(6)) / s; } else if (m(4) > m(8)) { s = Math.sqrt(1 + m(4) - m(0) - m(8)) * 2; w = (m(2) - m(6)) / s; x = (m(1) + m(3)) / s; y = s / 4; z = (m(5) + m(7)) / s; } else { s = Math.sqrt(1 + m(8) - m(0) - m(4)) * 2; w = (m(3) - m(1)) / s; x = (m(2) + m(6)) / s; y = (m(5) + m(7)) / s; z = s / 4; } return [w, x, y, z]; }
