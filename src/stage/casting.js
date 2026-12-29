// The editor of the opening. It never invents a movement: it looks through the attempts that the learning has REALLY made in this generation
// and picks the one worth watching (the first one ends on its back, the next ones fall in ways not seen yet, and stay up a little longer each time, so that the tune gets further). The body on the stage then performs exactly that attempt again.
import { Actor } from '../actor.js';
export const H = 1 / 180;
// one attempt on a private stage: how does it fall, and when?
export function perform(actor, g, max = 3.2, rest = 0.9) {
  actor.fresh(); actor.sim.stand(0, 0, 0); actor.try(g); actor.rest = 99; let t = 0; while (actor.state === 'walk' && t < max) { actor.step(); t += H; } const fell = actor.state !== 'walk', tf = t - 40 * H; if (fell) for (let i = 0; i < rest / H; i++) actor.step();
  const { R, p } = actor.sim, yaw = Math.atan2(-R[6], R[0]), side = Math.atan2(R[2], R[8]); let kind = 'stands';
  if (fell) kind = R[4] < -0.75 ? (R[0] < -0.55 ? 'back' : 'roll') : R[4] < 0.45 ? (Math.abs(R[3]) > Math.abs(R[5]) ? (R[3] < 0 ? 'nose' : 'tail') : R[5] > 0 ? 'left' : 'right') : 'split';
  return { g, t: tf, fell, kind, up: R[4], turn: kind === 'back' ? Math.atan2(R[6], -R[0]) : yaw, x: p[0], z: p[2], side };
}
export class Casting {
  constructor(data) { this.lastT = 0; this.a = new Actor(data, { opt: { dt: H } }); this.seen = []; this.want = [1.5, 1.9, 2.3]; this.todo = []; this.got = []; }
  look(kids) { this.todo = [...kids]; this.got = []; }
  get ready() { return !this.todo.length && this.got.length > 0; }
  work(ms) { const t0 = performance.now(); while (this.todo.length && performance.now() - t0 < ms) this.got.push(perform(this.a, this.todo.shift())); }
  all() { while (this.todo.length) this.got.push(perform(this.a, this.todo.shift())); }
  // first = the one that ends flat on its back, straight, near the middle, neither too soon nor too late
  pick(first) {
    let best = null, bs = -1e9; const want = this.want[Math.max(0, this.seen.length - 1)] || 1.25; for (const r of this.got) { let s = 0; if (first) s = (r.kind === 'back' ? 10 : r.fell ? 2 : 0) - 6 * Math.abs(r.turn) - 5 * Math.abs(r.z) - 1.2 * Math.abs(r.t - 1.5) - (r.x < -0.9 || r.x > 0.8 ? 1 : 0); else s = (r.fell ? 6 : 0) - (this.seen.includes(r.kind) ? 3 : 0) - 1.6 * Math.abs(r.t - want) - 1.2 * Math.abs(r.z) - (r.kind === 'back' ? 1 : 0) - (r.t < this.lastT + 0.1 ? 1.2 : 0); if (s > bs) { bs = s; best = r; } }
    this.seen.push(best.kind); this.lastT = best.t; return best;
  }
}
