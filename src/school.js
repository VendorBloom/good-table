// The rules of the school, without threads and without drawing: the page and the tests use exactly this.
// One generation = lambda attempts. Every second generation the present habit (the mean) sits a small exam: three other floors, one shared mark.
// The best habit that was ever examined is kept, so a good walk is never lost again. If nothing walks after a while: a fresh start.
// Fresh start = no better exam mark for `patience` generations. After a cut: first from the old walk, then again from the old walk but with a wide throw first (three generations of wild tries). The two fail on different cuts.
import { Learner, BIRTH, AFTER_CUT } from './learn.js'; import { Rng, TAU } from './dmath.js'; import { WEIGHTS, CUT_WEIGHTS } from './task.js';
export const EXAM_T = 12;
export class School {
  constructor(model, nGenes, seed, { from = null, lambda = 32, patience = from ? 24 : 14, polish = 16, len = null, wide = 3, examT = EXAM_T, W = from || model.steady ? CUT_WEIGHTS : WEIGHTS, birth: bo = BIRTH, cut: co = AFTER_CUT } = {}) {
    Object.assign(this, { model, nGenes, seed, from, lambda, patience, polish, bo, co, len, wide, examT, W }); this.gen = 0; this.round = 0; this.best = null; this.walks = false; this.walkGen = -1; this.done = false; this.fresh(); this.next();
  }
  fresh() {
    const s = this.seed + 1000 * this.round, r = new Rng(s + 31), k = this.round; this.g0 = this.gain = this.gen; this.high = -1e9; let from = null, o = { ...this.bo, lambda: this.lambda };
    if (this.from && k % 3 !== 2) { // first the old walk, then the old walk with the legs out of step, at last from nothing
      from = Float64Array.from(this.from); o = { ...this.co, lambda: this.lambda };
      if (k) { const an = this.model.an; for (let l = 0; l < an.legs; l++) from[an.phase + l] += 1.2 * r.n(); o.sigma = 0.7; }
      if (k > 1 && this.best && this.best.mark > 3) { from = Float64Array.from(this.best.genes); o.sigma = 0.5; }
    } else if (!this.from && k && this.best && this.best.mark > 3 && k % 2) { from = Float64Array.from(this.best.genes); o = { ...this.co, lambda: this.lambda, sigma: 0.5 }; }
    this.o = o; this.s = s; this.L = new Learner(this.model, this.nGenes, s, { ...o, from }); this.throw = this.from && k && this.wide ? { from: from || this.L.full, r: new Rng(s + 77), left: this.wide, best: null, bf: -1e9 } : null;
  }
  scatter() { const t = this.throw, an = this.model.an, S = this.L, out = []; for (let k = 0; k < this.lambda; k++) { const g = Float64Array.from(t.from), big = 0.3 + 0.9 * t.r.u(); S.act.forEach((i, q) => { g[i] += big * S.scale[q] * t.r.n(); }); if (k % 2) for (let l = 0; l < an.legs; l++) g[an.phase + l] = TAU * t.r.u(); out.push(g); } return out; }
  get age() { return this.gen - this.g0; }
  length(g) { return this.len ? this.len(g, this) : this.walks ? 8 : g < 10 ? 4 : 6; }
  next() { if (this.throw) { this.kids = this.scatter(); this.exam = null; return; } this.kids = this.L.ask(); this.exam = this.age % 2 === 1 || this.walks ? this.L.mean : null; }
  // what has to be tried now: a list of [genes, seconds, floor, exam?]
  jobs() { const s = this.seed * 1000 + this.gen + 1, T = this.length(this.age), J = this.kids.map(g => [g, T, s, 0]); if (this.exam) for (let k = 0; k < (this.walks ? 6 : 3); k++) J.push([this.exam, this.examT, 500000 + s * 6 + k, 1]); return J; }
  marks(R) { // R: results of the jobs in the same order: { f, x, fell, pass }
    const n = this.kids.length, E = R.slice(n); this.gen++;
    if (this.throw) { const t = this.throw; for (let i = 0; i < n; i++) if (R[i].f > t.bf) { t.bf = R[i].f; t.best = this.kids[i]; } if (--t.left <= 0) { this.throw = null; this.L = new Learner(this.model, this.nGenes, this.s, { ...this.o, from: t.best, sigma: this.wideSigma || 0.4 }); } this.next(); return; }
    this.L.tell(R.slice(0, n).map(r => r.f));
    if (this.exam) { const ok = E.filter(r => r.pass).length, n = E.length, mark = E.reduce((s, r) => s + r.f, 0) / n, all = 100 * ok / (n + 1) + mark; if (!this.best || all >= this.best.all) this.best = { genes: this.exam, mark, ok, n, all, gen: this.gen }; if (mark > this.high + 0.25) { this.high = mark; this.gain = this.gen; } if (ok === n && !this.walks) { this.walks = true; this.walkGen = this.gen; } }
    const since = this.gen - this.walkGen; if (this.walks && since >= this.polish && (this.best.n === 6 && this.best.ok === 6 || since >= 3 * this.polish)) this.done = true; // goes on until the best one has walked on six floors out of six
    if (!this.walks && this.gen - this.gain >= this.patience) { this.round++; this.fresh(); }
    this.next();
  }
}
