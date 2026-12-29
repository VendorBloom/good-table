// The learner without any thread: used by node tests and by the page (which hands the attempts to workers).
import { CMA } from './cma.js'; import { Rng, PI, TAU } from './dmath.js'; import { HEAD, Gait } from './gait.js';
// Which numbers are searched, and how far each may be thrown at first. This is all a body knows before it learns:
// its legs are alike (own habits start small) and left and right take turns.
export function searchSpace(model, { own = 0.3, phase = 0.5, reflex = 0.7 } = {}) {
  const an = model.an, act = [], scale = [], add = (i, s) => { act.push(i); scale.push(s); }; for (let i = 0; i < HEAD; i++) add(i, reflex);
  const legs = new Set(), floors = new Set(); for (let i = 1; i < model.n; i++) if (!model.passive[i]) { legs.add(an.leg[model.jid[i]]); floors.add(an.depth[model.jid[i]]); }
  for (const f of floors) for (let k = 0; k < 3; k++) if (f || k < 2) add(an.shared + 3 * f + k, 1);
  for (const l of legs) add(an.phase + l, phase);
  for (let i = 1; i < model.n; i++) if (!model.passive[i]) for (let k = 0; k < 3; k++) if (an.depth[model.jid[i]] || k < 2) add(an.own + 3 * model.jid[i] + k, own);
  return { act, scale };
}
export function birth(model, nGenes, rng, wild = 0.1) { // it swings its hips a little, legs get a random moment in the beat, left and right half a beat apart
  const g = new Float64Array(nGenes), an = model.an, G = new Gait(model); for (let l = 0; l < an.legs; l++) g[an.phase + l] = TAU * rng.u(); for (const [l, r] of G.pairs) g[an.phase + r] = g[an.phase + l] + PI; for (let f = 0; f < an.floors; f++) for (let k = 0; k < 3; k++) if (f || k < 2) g[an.shared + 3 * f + k] = (f === 0 && k === 1 ? 0.7 : 0) + wild * rng.n(); return g;
}
// The two situations of the show.
export const BIRTH = { wild: 0.8, sigma: 0.6 };
export const AFTER_CUT = { sigma: 0.5, own: 1, phase: 1 };
export class Learner {
  constructor(model, nGenes, seed, { from = null, sigma = 0.6, lambda = 32, wild = 0.1, own = 0.3, sep = 1, phase = 0.5 } = {}) {
    const S = searchSpace(model, { own, phase }); this.seed = seed; this.act = S.act; this.scale = S.scale; this.full = from ? Float64Array.from(from) : birth(model, nGenes, new Rng(seed + 5000), wild);
    this.cma = new CMA(this.act.map(i => this.full[i]), sigma, seed, lambda, S.scale, null, sep); this.gen = 0;
  }
  expand(x) { const g = Float64Array.from(this.full); this.act.forEach((i, k) => g[i] = x[k]); return g; }
  ask() { return this.cma.ask().map(x => this.expand(x)); }
  tell(F) { this.cma.tell(F); this.gen++; }
  get mean() { return this.expand(this.cma.mean); }
}
