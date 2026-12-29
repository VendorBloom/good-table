// Turns a body data file (bodies/*.json) plus a list of cuts into flat arrays for the solver.
// Axes: x forward, y up, z to the right. Every hinge turns about the z axis of its own link frame.
import { dsin, dcos } from './dmath.js'; import { anatomy } from './gait.js';
const D = Math.PI / 180;
function rotm(r) { // degrees, order: yaw (y), then roll (x), then pitch (z)
  const [x, y, z] = (r || [0, 0, 0]).map(v => v * D), cx = dcos(x), sx = dsin(x), cy = dcos(y), sy = dsin(y), cz = dcos(z), sz = dsin(z);
  // Ry * Rx * Rz
  return [cy * cz + sy * sx * sz, -cy * sz + sy * sx * cz, sy * cx, cx * sz, cx * cz, -sx, -sy * cz + cy * sx * sz, sy * sz + cy * sx * cz, cy * cx];
}
// A link: stick from its joint (0,0,0) down to (0,-len,0), plus extra boxes, plus touch points. A frame (ladder) has no stick: its boxes are sawn through.
export const lenOf = l => l.len || l.frame || 0;
function linkGeometry(l, density, keep) {
  const boxes = [], touch = [], full = lenOf(l), w = l.w || [0.04, 0.04], cut = keep !== undefined && keep < full, len = cut ? keep : full;
  if (l.len) {
    boxes.push({ size: [w[0], len, w[1]], at: [0, -len / 2, 0], density: l.density || density, look: 'leg', stick: 1 });
    touch.push([0, -len, 0, Math.min(w[0], w[1]) / 2, cut ? 'stump' : (l.tip || 'foot')]);
  }
  for (const b of l.boxes || []) {
    const hi = b.at[1] + b.size[1] / 2, lo = b.at[1] - b.size[1] / 2;
    if (!cut || lo >= -len - 1e-9) boxes.push({ density, look: 'wood', ...b });
    else if (l.frame && hi > -len + 0.01) { const h = hi + len; boxes.push({ density, look: 'wood', ...b, size: [b.size[0], h, b.size[2]], at: [b.at[0], hi - h / 2, b.at[2]] }); touch.push([b.at[0], -len, b.at[2], Math.min(0.02, b.size[0] / 2), 'stump']); }
  }
  for (const t of l.touch || []) if (!cut || t[1] > -len) touch.push([t[0], t[1], t[2], t[3], t[4] || 'body']);
  return { boxes, touch, len };
}
function massOf(boxes) {
  let m = 0, c = [0, 0, 0];
  for (const b of boxes) { b.m = b.mass || b.size[0] * b.size[1] * b.size[2] * b.density * (b.shape === 'disc' ? 0.7854 : 1); m += b.m; for (let k = 0; k < 3; k++) c[k] += b.m * b.at[k]; }
  c = c.map(v => v / m); const I = [0, 0, 0, 0, 0, 0]; // xx yy zz xy xz yz
  for (const b of boxes) {
    const [x, y, z] = b.size, d = b.at.map((v, k) => v - c[k]);
    I[0] += b.m * ((y * y + z * z) / 12 + d[1] * d[1] + d[2] * d[2]); I[1] += b.m * ((x * x + z * z) / 12 + d[0] * d[0] + d[2] * d[2]); I[2] += b.m * ((x * x + y * y) / 12 + d[0] * d[0] + d[1] * d[1]);
    I[3] -= b.m * d[0] * d[1]; I[4] -= b.m * d[0] * d[2]; I[5] -= b.m * d[1] * d[2];
  }
  return { m, c, I };
}
// cuts: { linkName: keepLength }. Everything below the cut is gone from this body.
export function compile(data, cuts = {}) {
  const den = data.density || 600, src = [{ name: 'root', boxes: data.root.boxes, touch: data.root.touch }, ...data.links];
  const idx = {}, L = [];
  src.forEach((l, k) => {
    if (k > 0) {
      if (!(l.parent in idx)) return; const p = L[idx[l.parent]];
      if (p.wasCut && (l.at ? -l.at[1] : 1e9) > p.g.len) return;       // it hung below the cut
      if (cuts[l.name] !== undefined && cuts[l.name] < 0.025) return;    // cut right at the joint
    }
    const g = linkGeometry(l, den, cuts[l.name]); idx[l.name] = L.length;
    L.push({ l, g, jid: k - 1, parent: k ? idx[l.parent] : -1, wasCut: cuts[l.name] !== undefined && cuts[l.name] < lenOf(l) });
  });
  const M = pack(data, L); M.cutAt = {}; for (const x of L) if (x.wasCut) M.cutAt[x.l.name] = cuts[x.l.name]; return M;
}
function pack(data, L) {
  const n = L.length, F = k => new Float64Array(k), mo = data.motor || {};
  const M = { id: data.id, an: anatomy(data), n, nv: n + 5, names: L.map(x => x.l.name), parent: new Int32Array(n), jid: new Int32Array(n), nj0: data.links.length, anchor: F(3 * n), rest: F(9 * n), mass: F(n), com: F(3 * n), inertia: F(6 * n), kp: F(n), kd: F(n), tmax: F(n), qmin: F(n), qmax: F(n), rangeA: F(n), side: F(n), fore: F(n), passive: new Uint8Array(n), stand: data.stand, tempo: data.tempo || 1.3, steady: data.steady ? 1 : 0, boxes: [], total: 0 };
  const pts = [];
  L.forEach((x, i) => {
    const l = x.l, j = l.joint || {}; M.parent[i] = x.parent; M.jid[i] = x.jid;
    if (i) { const pl = L[x.parent]; M.anchor.set(l.at || [0, -pl.g.len, 0], 3 * i); M.rest.set(rotm(l.rot), 9 * i); } else M.rest.set([1, 0, 0, 0, 1, 0, 0, 0, 1], 0);
    const q = massOf(x.g.boxes); M.mass[i] = q.m; M.com.set(q.c, 3 * i); M.inertia.set(q.I, 6 * i); M.total += q.m;
    M.kp[i] = j.kp ?? mo.kp ?? 120; M.kd[i] = j.kd ?? mo.kd ?? 4; M.tmax[i] = j.torque ?? mo.torque ?? 14; M.qmin[i] = (j.min ?? -45) * D; M.qmax[i] = (j.max ?? 45) * D; M.passive[i] = j.passive ? 1 : 0;
    M.rangeA[i] = (j.swing ?? 30) * D;
    if (i) { let r = i; while (M.parent[r] > 0) r = M.parent[r]; const z = M.anchor[3 * r + 2], xx = M.anchor[3 * r]; M.side[i] = l.side ?? (Math.abs(z) < 0.01 ? 0 : Math.sign(z)); M.fore[i] = Math.abs(xx) < 0.01 ? 0 : Math.sign(xx); }
    for (const b of x.g.boxes) M.boxes.push({ link: i, size: b.size, at: b.at, look: b.look, stick: b.stick, shape: b.shape, taper: l.taper });
    for (const t of x.g.touch) pts.push([i, ...t]);
  });
  M.np = pts.length; M.pl = Int32Array.from(pts, p => p[0]); M.pp = F(3 * pts.length); M.pr = Float64Array.from(pts, p => p[4]); M.pk = pts.map(p => p[5]);
  pts.forEach((p, k) => M.pp.set([p[1], p[2], p[3]], 3 * k));
  return M;
}
// Where along a leg is the cut? leg = name of the top link of the chain, f = 0 (at the hip) .. 1 (at the foot).
export function cutSpec(data, legTop, f) {
  if (data.whole) throw new Error(data.name + ' keeps all its legs');
  const chain = []; let cur = data.links.find(l => l.name === legTop);
  while (cur) { chain.push(cur); cur = data.links.find(l => l.parent === cur.name && (!l.at || l.frame)); }
  const total = chain.reduce((s, l) => s + lenOf(l), 0); let d = Math.max(0, Math.min(0.98, f)) * total;
  for (const l of chain) { if (d < lenOf(l)) return { link: l.name, keep: d }; d -= lenOf(l); }
}
// The part that falls off, as a limp body of its own (root = lower rest of the cut link).
export function compilePiece(data, link, keep, cuts = {}) {
  const den = data.density || 600, top = data.links.find(l => l.name === link), had = Math.min(cuts[link] ?? 1e9, lenOf(top));
  const g = linkGeometry(top, den, cuts[link]), rest = had - keep; if (rest < 0.02) return null;
  const w = top.w || [0.04, 0.04], boxes = top.len ? [{ size: [w[0], rest, w[1]], at: [0, -rest / 2, 0], density: top.density || den, look: 'leg', stick: 1 }] : [];
  const touch = top.len ? [[0, 0, 0, 0.018, 'stump'], [0, -rest, 0, 0.018, 'foot']] : [];
  for (const b of g.boxes) { if (b.stick) continue; const hi = b.at[1] + b.size[1] / 2, lo = b.at[1] - b.size[1] / 2; if (lo > -keep - 0.004) continue; const h = Math.min(hi, -keep) - lo, y = lo + h / 2 + keep; boxes.push({ ...b, size: [b.size[0], h, b.size[2]], at: [b.at[0], y, b.at[2]] }); if (top.frame && hi > -keep) touch.push([b.at[0], 0, b.at[2], 0.015, 'stump'], [b.at[0], -rest, b.at[2], 0.015, 'foot']); }
  if (!boxes.length) return null;
  for (const t of (top.touch || [])) if (t[1] <= -keep) touch.push([t[0], t[1] + keep, t[2], t[3], 'body']);
  const L = [{ l: { name: link }, g: { boxes, touch, len: rest }, jid: -1, parent: -1 }]; const idx = { [link]: 0 };
  for (const l of data.links) if (l.parent in idx && !(cuts[link] !== undefined && !l.at)) { if (l.at && -l.at[1] < keep) continue; idx[l.name] = L.length; L.push({ l: { ...l, at: l.at ? [l.at[0], l.at[1] + keep, l.at[2]] : undefined, joint: { ...l.joint, kp: 0, kd: 0.05, torque: 1, passive: 1 } }, g: linkGeometry(l, den, cuts[l.name]), jid: -1, parent: idx[l.parent] }); }
  return pack({ ...data, links: [] }, L);
}
// Rule of the house: a body marked whole (the chair) is never sawn.
export function legTops(data) { return data.whole ? [] : data.links.filter(l => l.parent === 'root' && (l.frame || l.leg !== 0 && l.len)).map(l => l.name); }
