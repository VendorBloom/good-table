// The learning and its clock. The rules are in src/school.js. held: one generation for every attempt that is shown (allow). free: as many generations a second as `pace` lets it.
import { School } from '../school.js'; import { geneCount } from '../gait.js';
export class Lesson {
  constructor(pool, data, model, seed, { from = null, cuts = {}, pace = 8 } = {}) { this.pool = pool; this.S = new School(model, geneCount(data), seed, { from, lambda: 32 }); this.pace = pace; this.allow = 0; this.t = 0; this.free = false; this.busy = false; this.marks = null; pool.body(data, cuts); }
  get gen() { return this.S.gen; } get walks() { return this.S.walks; } get habit() { return this.S.best ? this.S.best.genes : this.S.L.mean; } get kids() { return this.S.kids; }
  release() { if (!this.free) { this.free = true; this.t = 0; this.g0 = this.S.gen; } }
  due() { return this.free ? this.g0 + Math.floor(this.t * this.pace) : this.allow; }
  tick(dt) { this.t += dt; this.go(); }
  go() { if (this.busy || this.S.done || this.gen >= this.due()) return; this.busy = true; this.pool.run(this.S.jobs(), this.S.W, R => { this.busy = false; this.S.marks(R); if (this.wake) { const w = this.wake; this.wake = null; w(); } this.go(); }); }
  async catchUp() { while (!this.S.done && this.gen < this.due()) { this.go(); if (this.gen >= this.due()) break; await new Promise(r => { this.wake = r; }); } } // only for filming: the clock waits for the learning
}
