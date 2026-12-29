// Mathematics that gives the same bits in every browser: only + - * / sqrt floor and integer steps.
export const PI = 3.141592653589793, TAU = 6.283185307179586, HALF = 1.5707963267948966;
export function dsin(x) {
  x -= TAU * Math.floor(x / TAU + 0.5);
  if (x > HALF) x = PI - x; else if (x < -HALF) x = -PI - x;
  const y = x * x;
  return x * (1 + y * (-1 / 6 + y * (1 / 120 + y * (-1 / 5040 + y * (1 / 362880 - y / 39916800)))));
}
export function dcos(x) { return dsin(x + HALF); }
export function dexp(x) {
  if (x < -700) return 0; if (x > 700) x = 700;
  const k = Math.floor(x / 0.6931471805599453 + 0.5), r = x - k * 0.6931471805599453;
  let s = 1, t = 1; for (let i = 1; i < 14; i++) { t *= r / i; s += t; }
  for (let i = 0; i < k; i++) s *= 2; for (let i = 0; i > k; i--) s *= 0.5;
  return s;
}
export function dlog(x) {
  let k = 0; while (x > 1.42) { x *= 0.5; k++; } while (x < 0.7) { x *= 2; k--; }
  const z = (x - 1) / (x + 1), y = z * z; let s = 0;
  for (let i = 19; i >= 1; i -= 2) s = s * y + 1 / i;
  return 2 * z * s + k * 0.6931471805599453;
}
export function datan2(y, x) { // good to about 1e-6
  const ax = Math.abs(x), ay = Math.abs(y); if (ax + ay === 0) return 0;
  let a = Math.min(ax, ay) / Math.max(ax, ay), add = 0;
  if (a > 0.41421356) { a = (a - 1) / (a + 1); add = PI / 4; }
  const s = a * a; let r = a * (1 + s * (-1 / 3 + s * (1 / 5 + s * (-1 / 7 + s * (1 / 9 - s / 11))))) + add;
  if (ay > ax) r = HALF - r; if (x < 0) r = PI - r; return y < 0 ? -r : r;
}
export class Rng { // sfc32
  constructor(seed) { this.a = 0x9e3779b9 | 0; this.b = 0x243f6a88 | 0; this.c = seed | 0; this.d = 0xb7e15162 ^ (seed * 2654435761 | 0); this.has = false; this.g = 0; for (let i = 0; i < 20; i++) this.u(); }
  u() { let { a, b, c, d } = this; const t = (a + b | 0) + d | 0; this.d = d + 1 | 0; this.a = b ^ b >>> 9; this.b = c + (c << 3) | 0; c = c << 21 | c >>> 11; this.c = c + t | 0; return (t >>> 0) / 4294967296; }
  n() { if (this.has) { this.has = false; return this.g; } let x, y, s; do { x = 2 * this.u() - 1; y = 2 * this.u() - 1; s = x * x + y * y; } while (s >= 1 || s < 1e-12); const m = Math.sqrt(-2 * dlog(s) / s); this.g = y * m; this.has = true; return x * m; }
}
