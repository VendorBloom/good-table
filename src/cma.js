// CMA evolution strategy (Hansen), full covariance, higher is better. Same bits everywhere for the same seed.
import { Rng, dexp, dlog } from './dmath.js';
export class CMA {
  constructor(mean, sigma, seed, lambda, scale, C0, sep) {
    const n = this.n = mean.length; this.rng = new Rng(seed); this.lambda = lambda || 4 + Math.floor(3 * dlog(n)); this.mean = Float64Array.from(mean); this.sigma = sigma; this.gen = 0;
    const mu = this.mu = this.lambda >> 1; let w = []; for (let i = 0; i < mu; i++) w.push(dlog(mu + 0.5) - dlog(i + 1)); const s = w.reduce((a, b) => a + b, 0); this.w = w.map(x => x / s); const me = this.mueff = 1 / this.w.reduce((a, b) => a + b * b, 0);
    this.cc = (4 + me / n) / (n + 4 + 2 * me / n); this.cs = (me + 2) / (n + me + 5); this.c1 = 2 / ((n + 1.3) ** 2 + me); this.cmu = Math.min(1 - this.c1, 2 * (me - 2 + 1 / me) / ((n + 2) ** 2 + me)); this.damps = 1 + 2 * Math.max(0, Math.sqrt((me - 1) / (n + 1)) - 1) + this.cs;
    this.pc = new Float64Array(n); this.ps = new Float64Array(n); this.C = []; this.B = []; for (let i = 0; i < n; i++) { this.C.push(new Float64Array(n)); this.B.push(new Float64Array(n)); this.C[i][i] = scale ? scale[i] * scale[i] : 1; this.B[i][i] = 1; } this.D = new Float64Array(n); for (let i = 0; i < n; i++) this.D[i] = scale ? scale[i] : 1;
    if (this.sep = !!sep) { const k = (n + 2) / 3; this.c1 = Math.min(0.5, this.c1 * k); this.cmu = Math.min(0.9 - this.c1, this.cmu * k); }
    this.chi = Math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n)); this.eig = 0; this.best = null; this.bestF = -1e9; if (C0) { for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) this.C[i][j] = C0[i][j]; this.eigen(); }
  }
  ask() {
    const { n, rng, B, D, mean, sigma } = this; this.X = []; this.Yv = []; this.Zv = [];
    for (let k = 0; k < this.lambda; k++) { const z = new Float64Array(n), y = new Float64Array(n), x = new Float64Array(n); for (let i = 0; i < n; i++) z[i] = D[i] * rng.n(); for (let i = 0; i < n; i++) { let s = 0; const b = B[i]; for (let j = 0; j < n; j++) s += b[j] * z[j]; y[i] = s; x[i] = mean[i] + sigma * s; } this.X.push(x); this.Yv.push(y); this.Zv.push(z); }
    return this.X;
  }
  tell(F) {
    const { n, mu, w, B, D, C, pc, ps } = this, ord = Array.from(F.keys()).sort((a, b) => F[b] - F[a] || a - b); this.gen++; this.order = ord;
    if (F[ord[0]] > this.bestF) { this.bestF = F[ord[0]]; } this.best = Float64Array.from(this.X[ord[0]]);
    const yw = new Float64Array(n); for (let k = 0; k < mu; k++) { const y = this.Yv[ord[k]]; for (let i = 0; i < n; i++) yw[i] += w[k] * y[i]; }
    for (let i = 0; i < n; i++) this.mean[i] += this.sigma * yw[i];
    const t = new Float64Array(n); for (let j = 0; j < n; j++) { let s = 0; for (let i = 0; i < n; i++) s += B[i][j] * yw[i]; t[j] = s / D[j]; }
    const cs = this.cs, k1 = Math.sqrt(cs * (2 - cs) * this.mueff); let nn = 0; for (let i = 0; i < n; i++) { let s = 0; for (let j = 0; j < n; j++) s += B[i][j] * t[j]; ps[i] = (1 - cs) * ps[i] + k1 * s; nn += ps[i] * ps[i]; } nn = Math.sqrt(nn);
    let pw = 1; for (let i = 0; i < 2 * Math.min(this.gen, 400); i++) pw *= 1 - cs; const hs = nn / Math.sqrt(1 - pw) / this.chi < 1.4 + 2 / (n + 1) ? 1 : 0, cc = this.cc, k2 = hs * Math.sqrt(cc * (2 - cc) * this.mueff);
    for (let i = 0; i < n; i++) pc[i] = (1 - cc) * pc[i] + k2 * yw[i];
    const { c1, cmu } = this, keep = 1 - c1 - cmu + (1 - hs) * c1 * cc * (2 - cc);
    if (this.sep) { // only the stretch along the first axes is learned (Ros and Hansen 2008): coarse, but ten times quicker
      for (let j = 0; j < n; j++) { let p = 0, s = 0; for (let i = 0; i < n; i++) p += B[i][j] * pc[i]; for (let k = 0; k < mu; k++) { const z = this.Zv[ord[k]][j]; s += w[k] * z * z; } D[j] = Math.sqrt(Math.max(1e-10, keep * D[j] * D[j] + c1 * p * p + cmu * s)); }
    } else for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) { let s = 0; for (let k = 0; k < mu; k++) { const y = this.Yv[ord[k]]; s += w[k] * y[i] * y[j]; } C[i][j] = C[j][i] = keep * C[i][j] + c1 * pc[i] * pc[j] + cmu * s; }
    this.sigma *= dexp(Math.max(-0.6, Math.min(0.6, (cs / this.damps) * (nn / this.chi - 1))));
    if (!this.sep && ++this.eig >= 2) { this.eig = 0; this.eigen(); }
  }
  eigen() { // Jacobi rotations
    const n = this.n, A = this.C.map(r => Float64Array.from(r)), V = this.B; for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) V[i][j] = i === j ? 1 : 0;
    for (let sweep = 0; sweep < 12; sweep++) {
      let off = 0, dia = 0; for (let i = 0; i < n; i++) { dia += A[i][i] * A[i][i]; for (let j = 0; j < i; j++) off += A[i][j] * A[i][j]; } if (off < 1e-14 * dia) break;
      for (let p = 0; p < n - 1; p++) for (let q = p + 1; q < n; q++) {
        const apq = A[p][q]; if (apq * apq < 1e-22 * A[p][p] * A[q][q]) continue; const th = (A[q][q] - A[p][p]) / (2 * apq), t = (th >= 0 ? 1 : -1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < n; k++) { const x = A[k][p], y = A[k][q]; A[k][p] = c * x - s * y; A[k][q] = s * x + c * y; } const Ap = A[p], Aq = A[q]; for (let k = 0; k < n; k++) { const x = Ap[k], y = Aq[k]; Ap[k] = c * x - s * y; Aq[k] = s * x + c * y; }
        for (let k = 0; k < n; k++) { const v = V[k], x = v[p], y = v[q]; v[p] = c * x - s * y; v[q] = s * x + c * y; }
      }
    }
    for (let i = 0; i < n; i++) this.D[i] = Math.sqrt(Math.max(1e-12, A[i][i]));
  }
}
