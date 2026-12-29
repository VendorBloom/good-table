// A worker tries walks and gives marks. It never draws. jobs: [genes, seconds, floor, exam?] exactly as src/school.js and src/praise.js ask for them.
import { compile } from './body.js'; import { makeAttempt, attempt } from './task.js';
let A = null, key = -1;
onmessage = e => {
  const d = e.data; if (d.body) { A = makeAttempt(compile(d.body, d.cuts)); key = d.key; return; } if (d.key !== key) return;
  postMessage({ key, run: d.run, from: d.from, out: d.jobs.map(([g, T, seed, exam]) => { const r = attempt(A, g, { T, seed, exam, W: d.W }); return { f: r.f, x: r.x, z: r.z, fell: r.fell, pass: r.pass, time: r.time, lift: r.lift, high: r.high, tilt: r.tilt }; }) });
};
