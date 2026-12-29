// Small articulated body solver in reduced coordinates (joints can never pull apart).
// One tree of links with a free root, hinge joints with springy motors of limited torque (implicit, so stiff is stable),
// composite rigid body mass matrix, sparse L'DL factorisation, contacts with friction by projected Gauss Seidel.
// All vectors are in world axes, measured from the root origin.
import { dsin, dcos } from './dmath.js';
export const FLAT = { mu: 0.8, height: null };
export class Sim {
  constructor(model, opt = {}) {
    this.dt = opt.dt || 1 / 180; this.iters = opt.iters || 10; this.g = opt.g ?? 9.81; this.ground = opt.ground || FLAT; this.mu = opt.mu ?? 0.8;
    this.wrench = new Float64Array(6); this.load(model);
  }
  load(m) {
    this.m = m; const n = m.n, nv = m.nv, F = k => new Float64Array(k);
    this.rest = Float64Array.from(m.rest); this.turn = 0; this.p = F(3); this.q = Float64Array.of(1, 0, 0, 0); this.th = F(n); this.u = F(nv); this.target = F(n); this.tau = F(n);
    this.R = F(9 * n); this.r = F(3 * n); this.c = F(3 * n); this.a = F(3 * n); this.l = F(3 * n); this.w = F(3 * n); this.v = F(3 * n);
    this.J = F(6 * n); this.h = F(3 * n); this.mc = F(n); this.al = F(3 * n); this.ac = F(3 * n); this.fa = F(3 * n); this.fl = F(3 * n);
    this.M = F(nv * nv); this.D = F(nv); this.b = F(nv); this.sat = F(n);
    this.lam = new Int32Array(nv); for (let i = 0; i < nv; i++) this.lam[i] = i < 6 ? i - 1 : 5 + Math.max(0, m.parent[i - 5]);
    // ancestor lists for every degree of freedom
    this.as = new Int32Array(nv + 1); const al = []; for (let i = 0; i < nv; i++) { this.as[i] = al.length; for (let j = this.lam[i]; j >= 0; j = this.lam[j]) al.push(j); } this.as[nv] = al.length; this.an = Int32Array.from(al);
    // chain of joints that move each link
    this.cs = new Int32Array(n + 1); const cl = []; for (let i = 0; i < n; i++) { this.cs[i] = cl.length; for (let j = i; j > 0; j = m.parent[j]) cl.push(j); } this.cs[n] = cl.length; this.cl = Int32Array.from(cl);
    const N = m.np; this.lamN = F(3 * N); this.hit = new Uint8Array(N); this.gap = F(N); this.cp = F(3 * N); this.cv = F(3 * N);
    this.row = { pt: new Int32Array(N), J: F(3 * N * nv), Y: F(3 * N * nv), A: F(3 * N), bias: F(N) }; this.nc = 0; this.t = 0;
  }
  // put the body upright on the ground with its lowest point at height 0
  stand(x = 0, z = 0, yaw = 0, lift = 0) {
    this.th.fill(0); this.steer(0);
    this.p.fill(0); this.q.set([dcos(yaw / 2), 0, dsin(yaw / 2), 0]); this.u.fill(0); this.lamN.fill(0); this.t = 0;
    this.kin(); let lo = 1e9; const m = this.m; for (let k = 0; k < m.np; k++) { this.point(k); lo = Math.min(lo, this.cp[3 * k + 1]); }
    this.p[0] = x; this.p[1] = -lo + lift; this.p[2] = z; return this;
  }
  // The hips can turn a little about the upright: front legs one way, back legs the other, like a long car.
  // This turning is an ideal slow servo (no mass, no torque limit), the only joint that is not fully physical.
  steer(d) {
    const m = this.m; if (d === this.turn) return; this.turn = d; const c = dcos(d), s0 = dsin(d);
    for (let i = 1; i < m.n; i++) if (m.parent[i] === 0 && m.fore[i] !== 0) { const s = m.fore[i] * s0, o = 9 * i, S = m.rest, T = this.rest; for (let k = 0; k < 3; k++) { T[o + k] = c * S[o + k] + s * S[o + 6 + k]; T[o + 6 + k] = c * S[o + 6 + k] - s * S[o + k]; } }
  }
  kin() {
    const { m, R, r, c, a, l, q, th } = this, n = m.n;
    const w = q[0], x = q[1], y = q[2], z = q[3];
    R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z); R[2] = 2 * (x * z + w * y); R[3] = 2 * (x * y + w * z); R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x); R[6] = 2 * (x * z - w * y); R[7] = 2 * (y * z + w * x); R[8] = 1 - 2 * (x * x + y * y);
    r[0] = r[1] = r[2] = 0; const A = m.anchor, S = this.rest, C = m.com;
    c[0] = R[0] * C[0] + R[1] * C[1] + R[2] * C[2]; c[1] = R[3] * C[0] + R[4] * C[1] + R[5] * C[2]; c[2] = R[6] * C[0] + R[7] * C[1] + R[8] * C[2];
    for (let i = 1; i < n; i++) {
      const P = 9 * m.parent[i], p3 = 3 * m.parent[i], i3 = 3 * i, i9 = 9 * i, cs = dcos(th[i]), sn = dsin(th[i]);
      const ax = A[i3], ay = A[i3 + 1], az = A[i3 + 2];
      for (let k = 0; k < 3; k++) {
        const P0 = R[P + 3 * k], P1 = R[P + 3 * k + 1], P2 = R[P + 3 * k + 2];
        r[i3 + k] = r[p3 + k] + P0 * ax + P1 * ay + P2 * az;
        const X = P0 * S[i9] + P1 * S[i9 + 3] + P2 * S[i9 + 6], Y = P0 * S[i9 + 1] + P1 * S[i9 + 4] + P2 * S[i9 + 7], Z = P0 * S[i9 + 2] + P1 * S[i9 + 5] + P2 * S[i9 + 8];
        R[i9 + 3 * k] = cs * X + sn * Y; R[i9 + 3 * k + 1] = cs * Y - sn * X; R[i9 + 3 * k + 2] = Z; a[i3 + k] = Z;
      }
      const rx = r[i3], ry = r[i3 + 1], rz = r[i3 + 2], a0 = a[i3], a1 = a[i3 + 1], a2 = a[i3 + 2];
      l[i3] = ry * a2 - rz * a1; l[i3 + 1] = rz * a0 - rx * a2; l[i3 + 2] = rx * a1 - ry * a0;
      const c0 = C[i3], c1 = C[i3 + 1], c2 = C[i3 + 2];
      c[i3] = rx + R[i9] * c0 + R[i9 + 1] * c1 + R[i9 + 2] * c2; c[i3 + 1] = ry + R[i9 + 3] * c0 + R[i9 + 4] * c1 + R[i9 + 5] * c2; c[i3 + 2] = rz + R[i9 + 6] * c0 + R[i9 + 7] * c1 + R[i9 + 8] * c2;
    }
  }
  point(k) { // lowest point of the touch sphere, from the root origin
    const m = this.m, L = m.pl[k], R = this.R, r = this.r, k3 = 3 * k, x = m.pp[k3], y = m.pp[k3 + 1], z = m.pp[k3 + 2], b = 9 * L, l3 = 3 * L;
    this.cp[k3] = r[l3] + R[b] * x + R[b + 1] * y + R[b + 2] * z; this.cp[k3 + 1] = r[l3 + 1] + R[b + 3] * x + R[b + 4] * y + R[b + 5] * z - m.pr[k]; this.cp[k3 + 2] = r[l3 + 2] + R[b + 6] * x + R[b + 7] * y + R[b + 8] * z;
  }
  solve(b, o) { // M x = b in place, b starts at offset o
    const { M, D, as, an } = this, nv = this.m.nv;
    for (let i = nv - 1; i >= 0; i--) { const bi = b[o + i]; if (bi !== 0) { const e = as[i + 1], ro = i * nv; for (let s = as[i]; s < e; s++) b[o + an[s]] -= M[ro + an[s]] * bi; } }
    for (let i = 0; i < nv; i++) { let x = b[o + i] * D[i]; const e = as[i + 1], ro = i * nv; for (let s = as[i]; s < e; s++) x -= M[ro + an[s]] * b[o + an[s]]; b[o + i] = x; }
  }
  step() {
    const { m, dt, R, c, a, l, w, v, J, h, mc, al, ac, fa, fl, u, M, D, b, th, tau, target, as, an } = this, n = m.n, nv = m.nv, par = m.parent;
    this.kin();
    // velocities, inertias about the root origin, bias forces
    w[0] = u[0]; w[1] = u[1]; w[2] = u[2]; v[0] = u[3]; v[1] = u[4]; v[2] = u[5];
    al[0] = al[1] = al[2] = 0; ac[0] = -(w[1] * v[2] - w[2] * v[1]); ac[1] = this.g - (w[2] * v[0] - w[0] * v[2]); ac[2] = -(w[0] * v[1] - w[1] * v[0]);
    for (let i = 0; i < n; i++) {
      const i3 = 3 * i, i6 = 6 * i, i9 = 9 * i;
      if (i) {
        const p3 = 3 * par[i], qd = u[5 + i], sx = a[i3] * qd, sy = a[i3 + 1] * qd, sz = a[i3 + 2] * qd, lx = l[i3] * qd, ly = l[i3 + 1] * qd, lz = l[i3 + 2] * qd;
        const wx = w[i3] = w[p3] + sx, wy = w[i3 + 1] = w[p3 + 1] + sy, wz = w[i3 + 2] = w[p3 + 2] + sz, vx = v[i3] = v[p3] + lx, vy = v[i3 + 1] = v[p3 + 1] + ly, vz = v[i3 + 2] = v[p3 + 2] + lz;
        al[i3] = al[p3] + wy * sz - wz * sy; al[i3 + 1] = al[p3 + 1] + wz * sx - wx * sz; al[i3 + 2] = al[p3 + 2] + wx * sy - wy * sx;
        ac[i3] = ac[p3] + wy * lz - wz * ly + vy * sz - vz * sy; ac[i3 + 1] = ac[p3 + 1] + wz * lx - wx * lz + vz * sx - vx * sz; ac[i3 + 2] = ac[p3 + 2] + wx * ly - wy * lx + vx * sy - vy * sx;
      }
      const I = m.inertia, xx = I[i6], yy = I[i6 + 1], zz = I[i6 + 2], xy = I[i6 + 3], xz = I[i6 + 4], yz = I[i6 + 5];
      const r0 = R[i9], r1 = R[i9 + 1], r2 = R[i9 + 2], r3 = R[i9 + 3], r4 = R[i9 + 4], r5 = R[i9 + 5], r6 = R[i9 + 6], r7 = R[i9 + 7], r8 = R[i9 + 8];
      const t0 = r0 * xx + r1 * xy + r2 * xz, t1 = r0 * xy + r1 * yy + r2 * yz, t2 = r0 * xz + r1 * yz + r2 * zz, t3 = r3 * xx + r4 * xy + r5 * xz, t4 = r3 * xy + r4 * yy + r5 * yz, t5 = r3 * xz + r4 * yz + r5 * zz, t6 = r6 * xx + r7 * xy + r8 * xz, t7 = r6 * xy + r7 * yy + r8 * yz, t8 = r6 * xz + r7 * yz + r8 * zz;
      const mm = m.mass[i], cx = c[i3], cy = c[i3 + 1], cz = c[i3 + 2], hx = mm * cx, hy = mm * cy, hz = mm * cz;
      const Jxx = t0 * r0 + t1 * r1 + t2 * r2 + hy * cy + hz * cz, Jyy = t3 * r3 + t4 * r4 + t5 * r5 + hx * cx + hz * cz, Jzz = t6 * r6 + t7 * r7 + t8 * r8 + hx * cx + hy * cy, Jxy = t0 * r3 + t1 * r4 + t2 * r5 - hx * cy, Jxz = t0 * r6 + t1 * r7 + t2 * r8 - hx * cz, Jyz = t3 * r6 + t4 * r7 + t5 * r8 - hy * cz;
      J[i6] = Jxx; J[i6 + 1] = Jyy; J[i6 + 2] = Jzz; J[i6 + 3] = Jxy; J[i6 + 4] = Jxz; J[i6 + 5] = Jyz; h[i3] = hx; h[i3 + 1] = hy; h[i3 + 2] = hz; mc[i] = mm;
      const wx = w[i3], wy = w[i3 + 1], wz = w[i3 + 2], vx = v[i3], vy = v[i3 + 1], vz = v[i3 + 2];
      const Lx = Jxx * wx + Jxy * wy + Jxz * wz + hy * vz - hz * vy, Ly = Jxy * wx + Jyy * wy + Jyz * wz + hz * vx - hx * vz, Lz = Jxz * wx + Jyz * wy + Jzz * wz + hx * vy - hy * vx;
      const Px = mm * vx - hy * wz + hz * wy, Py = mm * vy - hz * wx + hx * wz, Pz = mm * vz - hx * wy + hy * wx;
      const ex = al[i3], ey = al[i3 + 1], ez = al[i3 + 2], gx = ac[i3], gy = ac[i3 + 1], gz = ac[i3 + 2];
      fa[i3] = Jxx * ex + Jxy * ey + Jxz * ez + hy * gz - hz * gy + wy * Lz - wz * Ly + vy * Pz - vz * Py;
      fa[i3 + 1] = Jxy * ex + Jyy * ey + Jyz * ez + hz * gx - hx * gz + wz * Lx - wx * Lz + vz * Px - vx * Pz;
      fa[i3 + 2] = Jxz * ex + Jyz * ey + Jzz * ez + hx * gy - hy * gx + wx * Ly - wy * Lx + vx * Py - vy * Px;
      fl[i3] = mm * gx - hy * ez + hz * ey + wy * Pz - wz * Py; fl[i3 + 1] = mm * gy - hz * ex + hx * ez + wz * Px - wx * Pz; fl[i3 + 2] = mm * gz - hx * ey + hy * ex + wx * Py - wy * Px;
    }
    // gather to the parents, mass matrix, motors
    for (let i = n - 1; i > 0; i--) {
      const i3 = 3 * i, i6 = 6 * i, d = 5 + i, ro = d * nv, a0 = a[i3], a1 = a[i3 + 1], a2 = a[i3 + 2], l0 = l[i3], l1 = l[i3 + 1], l2 = l[i3 + 2], hx = h[i3], hy = h[i3 + 1], hz = h[i3 + 2], mm = mc[i];
      const Fx = J[i6] * a0 + J[i6 + 3] * a1 + J[i6 + 4] * a2 + hy * l2 - hz * l1, Fy = J[i6 + 3] * a0 + J[i6 + 1] * a1 + J[i6 + 5] * a2 + hz * l0 - hx * l2, Fz = J[i6 + 4] * a0 + J[i6 + 5] * a1 + J[i6 + 2] * a2 + hx * l1 - hy * l0;
      const Gx = mm * l0 - hy * a2 + hz * a1, Gy = mm * l1 - hz * a0 + hx * a2, Gz = mm * l2 - hx * a1 + hy * a0;
      let diag = a0 * Fx + a1 * Fy + a2 * Fz + l0 * Gx + l1 * Gy + l2 * Gz;
      for (let k = par[i]; k > 0; k = par[k]) { const k3 = 3 * k; M[ro + 5 + k] = a[k3] * Fx + a[k3 + 1] * Fy + a[k3 + 2] * Fz + l[k3] * Gx + l[k3 + 1] * Gy + l[k3 + 2] * Gz; }
      M[ro] = Fx; M[ro + 1] = Fy; M[ro + 2] = Fz; M[ro + 3] = Gx; M[ro + 4] = Gy; M[ro + 5] = Gz;
      let rhs = -(a0 * fa[i3] + a1 * fa[i3 + 1] + a2 * fa[i3 + 2] + l0 * fl[i3] + l1 * fl[i3 + 1] + l2 * fl[i3 + 2]) * dt;
      // springy motor with a limit: beyond the limit both gains shrink, still implicit. (A plain constant torque T made light knees flip to and fro at every step and blew up.)
      const e = target[i] - th[i], T = m.tmax[i], est = m.kp[i] * e - m.kd[i] * u[d], s = est > T ? T / est : est < -T ? -T / est : 1, kp = s * m.kp[i], kd = s * m.kd[i], Dm = dt * (kd + dt * kp);
      diag += Dm; rhs += dt * kp * e - Dm * u[d]; this.sat[i] = s;
      const over = th[i] > m.qmax[i] ? m.qmax[i] - th[i] : th[i] < m.qmin[i] ? m.qmin[i] - th[i] : 0;
      if (over !== 0) { const kl = 400, Dd = dt * (6 + dt * kl); diag += Dd; rhs += dt * kl * over - Dd * u[d]; }
      diag += 0.0004; M[ro + d] = diag; b[d] = rhs;
      const p = par[i], p3 = 3 * p, p6 = 6 * p; mc[p] += mm; h[p3] += hx; h[p3 + 1] += hy; h[p3 + 2] += hz; for (let k = 0; k < 6; k++) J[p6 + k] += J[i6 + k];
      fa[p3] += fa[i3]; fa[p3 + 1] += fa[i3 + 1]; fa[p3 + 2] += fa[i3 + 2]; fl[p3] += fl[i3]; fl[p3 + 1] += fl[i3 + 1]; fl[p3 + 2] += fl[i3 + 2];
    }
    const W = this.wrench, hx = h[0], hy = h[1], hz = h[2];
    b[0] = (W[0] - fa[0]) * dt; b[1] = (W[1] - fa[1]) * dt; b[2] = (W[2] - fa[2]) * dt; b[3] = (W[3] - fl[0]) * dt; b[4] = (W[4] - fl[1]) * dt; b[5] = (W[5] - fl[2]) * dt;
    M[0] = J[0]; M[nv] = J[3]; M[nv + 1] = J[1]; M[2 * nv] = J[4]; M[2 * nv + 1] = J[5]; M[2 * nv + 2] = J[2];
    M[3 * nv] = 0; M[3 * nv + 1] = hz; M[3 * nv + 2] = -hy; M[3 * nv + 3] = mc[0]; M[4 * nv] = -hz; M[4 * nv + 1] = 0; M[4 * nv + 2] = hx; M[4 * nv + 3] = 0; M[4 * nv + 4] = mc[0]; M[5 * nv] = hy; M[5 * nv + 1] = -hx; M[5 * nv + 2] = 0; M[5 * nv + 3] = 0; M[5 * nv + 4] = 0; M[5 * nv + 5] = mc[0];
    // factorise M = L'DL, only along ancestors
    for (let k = nv - 1; k >= 0; k--) {
      const ko = k * nv, inv = 1 / M[ko + k], e = as[k + 1]; D[k] = inv;
      for (let s = as[k]; s < e; s++) { const i = an[s], f = M[ko + i] * inv, io = i * nv; for (let q2 = s; q2 < e; q2++) M[io + an[q2]] -= f * M[ko + an[q2]]; M[ko + i] = f; }
    }
    this.solve(b, 0); for (let i = 0; i < nv; i++) u[i] += b[i];
    this.contacts();
    // motor torque that was really used (for effort) and integration
    for (let i = 1; i < n; i++) { const d = 5 + i; tau[i] = this.sat[i] * (m.kp[i] * (target[i] - th[i] - dt * u[d]) - m.kd[i] * u[d]); let x = u[d]; if (x > 40) x = 40; else if (x < -40) x = -40; u[d] = x; th[i] += dt * x; }
    const P = this.p, q = this.q; P[0] += dt * u[3]; P[1] += dt * u[4]; P[2] += dt * u[5];
    const hx2 = 0.5 * dt * u[0], hy2 = 0.5 * dt * u[1], hz2 = 0.5 * dt * u[2], q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    q[0] = q0 - hx2 * q1 - hy2 * q2 - hz2 * q3; q[1] = q1 + hx2 * q0 + hy2 * q3 - hz2 * q2; q[2] = q2 + hy2 * q0 + hz2 * q1 - hx2 * q3; q[3] = q3 + hz2 * q0 + hx2 * q2 - hy2 * q1;
    const s = 1 / Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]); q[0] *= s; q[1] *= s; q[2] *= s; q[3] *= s; this.t += dt;
  }
  contacts() {
    const { m, dt, u, r, a, cp, lamN, hit, row, gap } = this, nv = m.nv, { J, Y, A, bias, pt } = row, G = this.ground, P = this.p, cs = this.cs, cl = this.cl; let nc = 0;
    for (let k = 0; k < m.np; k++) {
      this.point(k); const k3 = 3 * k, x = cp[k3], y = cp[k3 + 1], z = cp[k3 + 2];
      const g = y + P[1] - (G.height ? G.height(x + P[0], z + P[2]) : 0); gap[k] = g;
      if (g > 0.02) { hit[k] = 0; lamN[k3] = lamN[k3 + 1] = lamN[k3 + 2] = 0; continue; }
      let nx = 0, ny = 1, nz = 0; if (G.height) { const e = 0.01, X = x + P[0], Z = z + P[2]; nx = (G.height(X - e, Z) - G.height(X + e, Z)) / (2 * e); nz = (G.height(X, Z - e) - G.height(X, Z + e)) / (2 * e); const s = 1 / Math.sqrt(nx * nx + 1 + nz * nz); nx *= s; ny = s; nz *= s; }
      const L = m.pl[k], c0 = cs[L], c1 = cs[L + 1], l1 = 1 / Math.sqrt(nx * nx + ny * ny), t1x = ny * l1, t1y = -nx * l1;
      for (let d = 0; d < 3; d++) {
        const o = (3 * nc + d) * nv; let dx, dy, dz;
        if (d === 0) { dx = nx; dy = ny; dz = nz; } else if (d === 1) { dx = t1x; dy = t1y; dz = 0; } else { dx = -nz * t1y; dy = nz * t1x; dz = nx * t1y - ny * t1x; dz = -dz; dx = -dx; dy = -dy; }
        for (let i = 6; i < nv; i++) J[o + i] = 0;
        J[o] = y * dz - z * dy; J[o + 1] = z * dx - x * dz; J[o + 2] = x * dy - y * dx; J[o + 3] = dx; J[o + 4] = dy; J[o + 5] = dz;
        for (let s = c0; s < c1; s++) { const j = cl[s], j3 = 3 * j, X = x - r[j3], Yy = y - r[j3 + 1], Z = z - r[j3 + 2]; J[o + 5 + j] = a[j3] * (Yy * dz - Z * dy) + a[j3 + 1] * (Z * dx - X * dz) + a[j3 + 2] * (X * dy - Yy * dx); }
        for (let i = 0; i < nv; i++) Y[o + i] = J[o + i]; this.solve(Y, o);
        let q = 0; for (let i = 0; i < nv; i++) q += J[o + i] * Y[o + i]; A[3 * nc + d] = 1 / (q * 1.02 + 1e-6);
        const L0 = lamN[k3 + d] * 0.9; lamN[k3 + d] = L0; if (L0 !== 0) for (let i = 0; i < nv; i++) u[i] += Y[o + i] * L0;
      }
      bias[nc] = g > 0 ? g / dt : Math.max(-0.6, 0.12 * Math.min(0, g + 0.001) / dt); pt[nc++] = k;
    }
    this.nc = nc; const mu = this.mu;
    for (let it = 0; it < this.iters; it++) for (let c = 0; c < nc; c++) {
      const k = pt[c], k3 = 3 * k, L = m.pl[k], c0 = cs[L], c1 = cs[L + 1]; let o = 3 * c * nv;
      let vn = J[o] * u[0] + J[o + 1] * u[1] + J[o + 2] * u[2] + J[o + 3] * u[3] + J[o + 4] * u[4] + J[o + 5] * u[5]; for (let s = c0; s < c1; s++) { const j = 5 + cl[s]; vn += J[o + j] * u[j]; }
      let d = -(vn + bias[c]) * A[3 * c], old = lamN[k3], nw = old + d; if (nw < 0) nw = 0; d = nw - old; lamN[k3] = nw; if (d !== 0) for (let i = 0; i < nv; i++) u[i] += Y[o + i] * d;
      o += nv; const o2 = o + nv;
      let v1 = 0, v2 = 0; for (let i = 0; i < 6; i++) { v1 += J[o + i] * u[i]; v2 += J[o2 + i] * u[i]; } for (let s = c0; s < c1; s++) { const j = 5 + cl[s]; v1 += J[o + j] * u[j]; v2 += J[o2 + j] * u[j]; }
      const a1 = lamN[k3 + 1], a2 = lamN[k3 + 2]; let n1 = a1 - v1 * A[3 * c + 1], n2 = a2 - v2 * A[3 * c + 2]; const f = mu * nw, q = n1 * n1 + n2 * n2; if (q > f * f) { const s = f / Math.sqrt(q); n1 *= s; n2 *= s; }
      lamN[k3 + 1] = n1; lamN[k3 + 2] = n2; const d1 = n1 - a1, d2 = n2 - a2; if (d1 !== 0 || d2 !== 0) for (let i = 0; i < nv; i++) u[i] += Y[o + i] * d1 + Y[o2 + i] * d2;
    }
    const cv = this.cv; for (let c = 0; c < nc; c++) { const k = pt[c], k3 = 3 * k; hit[k] = lamN[k3] > 0 ? 1 : 0; for (let d = 0; d < 3; d++) { const o = (3 * c + d) * nv; let s = 0; for (let i = 0; i < nv; i++) s += J[o + i] * u[i]; cv[k3 + d] = s; } }
  }
  energy() { // kinetic and potential, for tests
    this.kin(); const { m, R, c, w, v, u } = this; let K = 0, V = 0;
    w[0] = u[0]; w[1] = u[1]; w[2] = u[2]; v[0] = u[3]; v[1] = u[4]; v[2] = u[5];
    for (let i = 0; i < m.n; i++) {
      const i3 = 3 * i; if (i) { const p3 = 3 * m.parent[i]; for (let k = 0; k < 3; k++) { w[i3 + k] = w[p3 + k] + this.a[i3 + k] * u[5 + i]; v[i3 + k] = v[p3 + k] + this.l[i3 + k] * u[5 + i]; } }
      const W = [0, 1, 2].map(k => w[i3 + k]), C = [0, 1, 2].map(k => c[i3 + k]), vc = [v[i3] + W[1] * C[2] - W[2] * C[1], v[i3 + 1] + W[2] * C[0] - W[0] * C[2], v[i3 + 2] + W[0] * C[1] - W[1] * C[0]];
      const wl = [0, 1, 2].map(k => R[9 * i + k] * W[0] + R[9 * i + 3 + k] * W[1] + R[9 * i + 6 + k] * W[2]), I = m.inertia.subarray(6 * i, 6 * i + 6);
      K += 0.5 * m.mass[i] * (vc[0] ** 2 + vc[1] ** 2 + vc[2] ** 2) + 0.5 * (I[0] * wl[0] ** 2 + I[1] * wl[1] ** 2 + I[2] * wl[2] ** 2) + I[3] * wl[0] * wl[1] + I[4] * wl[0] * wl[2] + I[5] * wl[1] * wl[2];
      V += m.mass[i] * this.g * (this.p[1] + c[i3 + 1]);
    }
    return { K, V, E: K + V };
  }
}
