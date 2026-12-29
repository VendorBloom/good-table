// Spreads the attempts of one generation over a few workers. The result does not depend on how many there are.
export class Pool {
  constructor(n) { this.n = n; this.w = []; this.key = 0; this.id = 0; for (let i = 0; i < n; i++) { const w = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' }); w.onmessage = e => this.got(e.data); this.w.push(w); } this.falls = 0; this.tries = 0; this.simTime = 0; }
  body(data, cuts) { this.key++; this.cb = null; for (const w of this.w) w.postMessage({ body: data, cuts, key: this.key }); }
  run(jobs, W, cb) { this.cb = cb; this.left = jobs.length; this.R = new Array(jobs.length); this.id++; for (let i = 0; i < this.n; i++) { const mine = []; for (let k = i; k < jobs.length; k += this.n) mine.push(jobs[k]); if (mine.length) this.w[i].postMessage({ key: this.key, run: this.id, jobs: mine, W, from: i }); } }
  got(d) { if (d.key !== this.key || d.run !== this.id || !this.cb) return; d.out.forEach((r, k) => { this.R[d.from + k * this.n] = r; if (r.fell) this.falls++; this.simTime += r.time; }); this.tries += d.out.length; this.left -= d.out.length; if (this.left === 0) { const cb = this.cb; this.cb = null; cb(this.R); } }
}
