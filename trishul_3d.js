// TRISHUL 3D joint view: chord and braces to scale, weld lines, and the hot spots coloured by fatigue UC.
// Geometry helpers are plain JavaScript (tested in Node); the drawing needs three.js r128 + OrbitControls.
(function (root) {
  'use strict';
  const rad = (d) => d * Math.PI / 180;

  // Brace axes: each brace axis crosses the chord surface at C (on the crown line) with direction a.
  // Footprint length along the chord = d / sin(theta); gap g between the toes (negative = overlap).
  function layout(G) {
    const R = G.D / 2, br = [];
    const add = (i, xc, side, lean) => {           // lean: -1 leans to -x, +1 to +x, 0 vertical
      const b = G.br[i], th = rad(b.theta);
      const a = [lean * Math.cos(th), side * Math.sin(th), 0];
      if (lean === 0) { a[0] = 0; a[1] = side; }
      br.push({ i, d: b.d, t: b.t, theta: b.theta, C: [xc, side * R, 0], a, side });
    };
    const f = (i) => G.br[i].d / Math.sin(rad(G.br[i].theta));
    if (G.type === 'TY') add(0, 0, 1, -1);
    else if (G.type === 'X') { add(0, 0, 1, -1); add(1, 0, -1, 1); }
    else if (G.type === 'K' || G.type === 'OK') { add(0, -(G.g / 2 + f(0) / 2), 1, -1); add(1, G.g / 2 + f(1) / 2, 1, 1); }
    else if (G.type === 'KT') { const fc = G.br[1].d; add(0, -(fc / 2 + G.g + f(0) / 2), 1, -1); add(1, 0, 1, 0); add(2, fc / 2 + G.g + f(2) / 2, 1, 1); }
    let x0 = Infinity, x1 = -Infinity;
    for (const b of br) { const h = (b.d / 2) / Math.abs(b.a[1] || 1) + 2.2 * b.d * Math.abs(b.a[0]); x0 = Math.min(x0, b.C[0] - h); x1 = Math.max(x1, b.C[0] + h); }
    const pad = 0.9 * G.D;
    return { R, br, x0: x0 - pad, x1: x1 + pad };
  }

  // Local frame of a brace: u in the plane of the joint pointing to the crown heel (the obtuse side,
  // away from the lean), w out of plane. phi = 0 crown heel, 90/270 saddles, 180 crown toe.
  function frame(b) {
    const a = b.a;
    let u = [-a[1], a[0], 0];
    const want = a[0] > 1e-9 ? -1 : 1;             // heel on the side opposite the lean (+x if vertical)
    if (Math.sign(u[0]) !== want) u = [-u[0], -u[1], 0];
    return { a, u, w: [0, 0, 1] };
  }

  // Point on the brace-chord intersection (outer surfaces) at angle phi (deg).
  function weldPoint(L, b, phi) {
    const { a, u, w } = frame(b), r = b.d / 2, R = L.R, p = rad(phi);
    const off = [r * (Math.cos(p) * u[0] + Math.sin(p) * w[0]), r * (Math.cos(p) * u[1] + Math.sin(p) * w[1]), r * (Math.cos(p) * u[2] + Math.sin(p) * w[2])];
    const Q = (s) => [b.C[0] + s * a[0] + off[0], b.C[1] + s * a[1] + off[1], b.C[2] + s * a[2] + off[2]];
    const fn = (s) => { const q = Q(s); return q[1] * q[1] + q[2] * q[2] - R * R; };
    let lo = -R / Math.max(Math.abs(a[1]), 1e-6), hi = 2 * R;
    if (fn(lo) > 0) return Q(lo);                  // brace wider than the chord at this angle (not expected)
    for (let k = 0; k < 60; k++) { const m = (lo + hi) / 2; if (fn(m) > 0) hi = m; else lo = m; }
    return Q(hi);
  }

  // Map a fatigue point (weld, side, loc) to brace indices and angles.
  function braceOf(J, G, p) {
    if (J === 'OK') { const P = root.Trishul.jointParams(G); return p.weld === 'TC' ? P.through : p.weld === 'LC' ? P.lap : null; }
    if (J === 'KT') return { 'OUT-A': 0, 'CEN-B': 1, 'OUT-C': 2 }[p.weld];
    const v = { A: 0, B: 1 }[p.weld]; return v === undefined ? null : v;
  }
  function placeOf(J, G, p) {
    let bi;
    if (J === 'OK') { const P = root.Trishul.jointParams(G); bi = p.weld === 'TC' ? P.through : p.weld === 'LC' ? P.lap : null; }
    else if (J === 'KT') bi = { 'OUT-A': 0, 'CEN-B': 1, 'OUT-C': 2 }[p.weld];
    else bi = { A: 0, B: 1 }[p.weld];
    if (bi === null || bi === undefined) return [];
    const m = /^(\d+)°/.exec(p.loc);
    const ph = m ? [+m[1]] : p.loc === 'crown heel' ? [0] : p.loc === 'crown toe' ? [180] : p.loc === 'saddle' ? [90, 270] : [];
    return ph.map((phi) => ({ bi, phi }));
  }

  const ucColour = (uc) => {                       // green -> amber -> red, dark red above 1 (legend of UC chips)
    if (uc > 1) return 0x8E1B10;
    const t = Math.max(0, Math.min(1, uc));
    const g = [46, 158, 91], y = [242, 165, 65], r = [214, 64, 48];
    const mix = (A, B, s) => A.map((v, k) => Math.round(v + (B[k] - v) * s));
    const c = t < 0.5 ? mix(g, y, t / 0.5) : mix(y, r, (t - 0.5) / 0.5);
    return (c[0] << 16) | (c[1] << 8) | c[2];
  };
  // turbo colour map (Google, polynomial fit), as MATLAB turbo(256) in the v3.5 app
  function turbo(x) {
    x = Math.max(0, Math.min(1, x));
    const r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))));
    const g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))));
    const b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))));
    return [r, g, b].map((v) => Math.max(0, Math.min(1, v)));
  }
  // shape-preserving piecewise cubic (Fritsch-Carlson, as MATLAB pchip)
  function pchip(xs, ys) {
    const n = xs.length, h = [], dl = [], m = new Array(n).fill(0);
    for (let i = 0; i < n - 1; i++) { h.push(xs[i + 1] - xs[i]); dl.push((ys[i + 1] - ys[i]) / h[i]); }
    for (let i = 1; i < n - 1; i++) {
      if (dl[i - 1] * dl[i] > 0) { const w1 = 2 * h[i] + h[i - 1], w2 = h[i] + 2 * h[i - 1]; m[i] = (w1 + w2) / (w1 / dl[i - 1] + w2 / dl[i]); }
    }
    const end = (h0, h1, d0, d1) => { let d = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1); if (Math.sign(d) !== Math.sign(d0)) d = 0; else if (Math.sign(d0) !== Math.sign(d1) && Math.abs(d) > Math.abs(3 * d0)) d = 3 * d0; return d; };
    if (n > 2) { m[0] = end(h[0], h[1], dl[0], dl[1]); m[n - 1] = end(h[n - 2], h[n - 3], dl[n - 2], dl[n - 3]); } else { m[0] = m[1] = dl[0]; }
    return (x) => {
      let i = 0; while (i < n - 2 && x > xs[i + 1]) i++;
      const t = (x - xs[i]) / h[i], t2 = t * t, t3 = t2 * t;
      return (2 * t3 - 3 * t2 + 1) * ys[i] + (t3 - 2 * t2 + t) * h[i] * m[i] + (-2 * t3 + 3 * t2) * ys[i + 1] + (t3 - t2) * h[i] * m[i + 1];
    };
  }
  // periodic interpolation of values known at some angles (deg) around the weld, as plotJoint3D.m
  function periodic(angs, vals) {
    const o = angs.map((a, i) => [a, vals[i]]).sort((p, q) => p[0] - q[0]);
    const k = o.length;
    if (k === 1) return () => o[0][1];
    // 8 points (T/Y): one point of padding each side, exactly as plotJoint3D.m; fewer points: two each side, so the
    // interpolation is the same on both sides of the joint plane
    const pad = k >= 8 ? 1 : Math.min(2, k);
    const xs = [...o.slice(k - pad).map((p) => p[0] - 360), ...o.map((p) => p[0]), ...o.slice(0, pad).map((p) => p[0] + 360)];
    const ys = [...o.slice(k - pad).map((p) => p[1]), ...o.map((p) => p[1]), ...o.slice(0, pad).map((p) => p[1])];
    const f = pchip(xs, ys);
    return (phi) => { let x = ((phi % 360) + 360) % 360; if (x < o[0][0]) x += 360; return f(x); };
  }
  function weldS(L, b, phi) {                       // axial position of the weld toe on the brace at phi
    const q = weldPoint(L, b, phi);
    return (q[0] - b.C[0]) * b.a[0] + (q[1] - b.C[1]) * b.a[1];
  }

  // opts: side 'chord'|'brace', value(p) -> number, unit, label, name(p), ghost, loads, dims, In
  function view3D(host, E, opts) {
    const THREE = root.THREE;
    opts = Object.assign({ side: 'chord', value: (p) => p.S, unit: 'MPa', label: 'Hot-spot stress range', ghost: false, loads: false, dims: false }, opts || {});
    if (host.__dispose) host.__dispose();
    host.innerHTML = '';
    const test = document.createElement('canvas');
    if (!(test.getContext('webgl') || test.getContext('experimental-webgl'))) {
      host.innerHTML = '<p class="note">This browser has WebGL switched off, so the 3D view cannot be drawn. The joint sketch to scale is on the Summary tab.</p>';
      return;
    }
    const G = E.G, J = G.type, L = layout(G), S = 1 / G.D;
    const W = host.clientWidth || 800, H = Math.max(440, Math.min(640, W * 0.62));
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2)); renderer.setSize(W, H);
    host.style.position = 'relative'; host.appendChild(renderer.domElement); renderer.domElement.style.borderRadius = '12px'; renderer.domElement.style.display = 'block';
    const scene = new THREE.Scene();
    const cam = new THREE.PerspectiveCamera(35, W / H, 0.01, 100);
    const span = (L.x1 - L.x0) * S, home = () => { cam.position.set(span * 0.3, span * 0.5, span * 1.1); };
    home();
    scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 0.85));
    const sun = new THREE.DirectionalLight(0xffffff, 0.7); sun.position.set(2, 4, 3); scene.add(sun);
    const sun2 = new THREE.DirectionalLight(0xffffff, 0.3); sun2.position.set(-3, -1, -2); scene.add(sun2);
    const V = (p) => new THREE.Vector3(p[0] * S, p[1] * S, p[2] * S);

    // chord (grey, as the MATLAB view) and braces
    const chord = new THREE.Mesh(new THREE.CylinderGeometry(L.R * S, L.R * S, (L.x1 - L.x0) * S, 96, 1, true),
      new THREE.MeshStandardMaterial({ color: 0xC7CCD4, metalness: 0.1, roughness: 0.65, side: THREE.DoubleSide, transparent: opts.ghost, opacity: opts.ghost ? 0.3 : 1, depthWrite: !opts.ghost }));
    chord.rotation.z = Math.PI / 2; chord.position.x = (L.x0 + L.x1) / 2 * S; scene.add(chord);
    const capMat = new THREE.MeshStandardMaterial({ color: 0x8C949E, roughness: 0.7, side: THREE.DoubleSide });
    [L.x0, L.x1].forEach((x) => { const ring = new THREE.Mesh(new THREE.RingGeometry((L.R - G.T) * S, L.R * S, 96), capMat); ring.rotation.y = Math.PI / 2; ring.position.x = x * S; scene.add(ring); });
    const ends = [];
    for (const b of L.br) {
      const s0 = -L.R / Math.abs(b.a[1]), s1 = 1.1 * G.D + b.d / 2;
      const m = new THREE.Mesh(new THREE.CylinderGeometry(b.d / 2 * S, b.d / 2 * S, (s1 - s0) * S, 72, 1, true),
        new THREE.MeshStandardMaterial({ color: 0xE1E4E8, metalness: 0.1, roughness: 0.6, side: THREE.DoubleSide }));
      const mid = (s0 + s1) / 2;
      m.position.copy(V([b.C[0] + mid * b.a[0], b.C[1] + mid * b.a[1], 0]));
      m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(b.a[0], b.a[1], 0).normalize());
      scene.add(m);
      const endP = [b.C[0] + s1 * b.a[0], b.C[1] + s1 * b.a[1], 0]; ends.push({ b, endP, s1 });
      const end = new THREE.Mesh(new THREE.RingGeometry((b.d / 2 - b.t) * S, b.d / 2 * S, 72), capMat);
      end.position.copy(V(endP)); end.quaternion.copy(m.quaternion); end.rotateX(Math.PI / 2); scene.add(end);
      const pts = []; for (let k = 0; k <= 120; k++) pts.push(V(weldPoint(L, b, k * 3)));
      scene.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0x2A3440 })));
    }

    // values along each weld toe, on the chosen side
    const F = E.fatigue, side = opts.side;
    const welds = [];                                 // {b, f(phi), dots:[{phi,p,v}], maxOnly}
    for (const b of L.br) {
      const pts = F.points.filter((p) => p.side === side && braceOf(J, G, p) === b.i);
      const located = [];
      for (const p of pts) for (const pl of placeOf(J, G, p)) located.push({ phi: pl.phi, p, v: opts.value(p) });
      if (located.length) {
        const uniq = new Map(); located.forEach((d) => uniq.set(d.phi, d));
        const arr = [...uniq.values()];
        welds.push({ b, f: periodic(arr.map((d) => d.phi), arr.map((d) => d.v)), dots: arr, maxOnly: false });
      } else {
        const pm = pts.find((p) => p.loc === 'max');
        if (pm) { const v = opts.value(pm); welds.push({ b, f: () => v, dots: [], maxOnly: true, p: pm, v }); }
      }
    }
    let lo = Infinity, hi = -Infinity;
    welds.forEach((w) => { for (let k = 0; k < 72; k++) { const v = w.f(k * 5); lo = Math.min(lo, v); hi = Math.max(hi, v); } });
    if (!isFinite(lo)) { lo = 0; hi = 1; }
    if (hi - lo < 1e-6) hi = lo + 1;
    const nC = 145, nR = 7, bw = 0.10 * G.D, labels = [], dots = [];
    let gmax = null;
    for (const w of welds) {
      const b = w.b, fr = frame(b), pos = [], col = [], idx = [];
      for (let i = 0; i < nC; i++) {
        const phi = i * 360 / (nC - 1), pr = rad(phi), v = w.f(phi), c = turbo((v - lo) / (hi - lo));
        const q = weldPoint(L, b, phi), sw = weldS(L, b, phi);
        for (let j = 0; j < nR; j++) {
          const f = j / (nR - 1); let P;
          if (side === 'brace') {
            const rr = 1.012 * b.d / 2, sv = sw + f * 1.4 * bw;
            P = [b.C[0] + sv * b.a[0] + rr * Math.cos(pr) * fr.u[0], b.C[1] + sv * b.a[1] + rr * Math.cos(pr) * fr.u[1], rr * Math.sin(pr)];
          } else {
            const vv = [Math.cos(pr) * fr.u[0], Math.cos(pr) * fr.u[1], Math.sin(pr)];
            const t = [q[0] + vv[0] * f * bw, q[1] + vv[1] * f * bw, q[2] + vv[2] * f * bw], n = Math.hypot(t[1], t[2]) / (1.004 * L.R);
            P = [t[0], t[1] / n, t[2] / n];
          }
          pos.push(P[0] * S, P[1] * S, P[2] * S); col.push(c[0], c[1], c[2]);
        }
      }
      for (let i = 0; i < nC - 1; i++) for (let j = 0; j < nR - 1; j++) { const a = i * nR + j, bq = (i + 1) * nR + j; idx.push(a, bq, a + 1, bq, bq + 1, a + 1); }
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3)); g.setIndex(idx); g.computeVertexNormals();
      const band = new THREE.Mesh(g, new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -2 }));
      band.userData = { w }; scene.add(band); dots.push(band);
      const toe = (phi) => { const i = Math.round(phi / 360 * (nC - 1)) % (nC - 1); return [pos[i * nR * 3] / S, pos[i * nR * 3 + 1] / S, pos[i * nR * 3 + 2] / S]; };
      if (w.maxOnly) {
        labels.push({ at: toe(0), html: `max along weld ${w.v.toFixed(opts.unit === '' ? 2 : 0)}`, bold: false, b });
        if (!gmax || w.v > gmax.v) gmax = { v: w.v, at: toe(0), b, p: w.p };
      } else {
        const nm = { 0: 'heel', 90: 'saddle', 180: 'toe', 270: 'saddle' };
        w.dots.forEach((d) => {
          const at = toe(d.phi);
          const dot = new THREE.Mesh(new THREE.SphereGeometry(0.018, 14, 10), new THREE.MeshBasicMaterial({ color: 0x111111 }));
          dot.position.copy(V(at)); dot.userData = { d }; scene.add(dot); dots.push(dot);
          if (!gmax || d.v > gmax.v) gmax = { v: d.v, at, b, p: d.p, phi: d.phi };
          if (nm[d.phi] !== undefined && !(d.phi === 270 && J !== 'TY' && w.dots.some((x) => x.phi === 90 && Math.abs(x.v - d.v) < 1e-9))) labels.push({ at, html: `${nm[d.phi]} ${d.v.toFixed(opts.unit === '' ? 2 : 0)}`, b, d });
        });
      }
    }
    if (gmax) {                                       // largest value: red dot and bold label, as the MATLAB view
      const dot = new THREE.Mesh(new THREE.SphereGeometry(0.03, 18, 12), new THREE.MeshBasicMaterial({ color: 0xD91A1A }));
      dot.position.copy(V(gmax.at)); scene.add(dot);
      for (let i = labels.length - 1; i >= 0; i--) if (labels[i].at === gmax.at) labels.splice(i, 1);
      labels.push({ at: gmax.at, html: `MAX ${gmax.v.toFixed(opts.unit === '' ? 2 : 0)}${opts.unit ? ' ' + opts.unit : ''}`, bold: true, b: gmax.b });
    }

    // loads at the brace ends (axial arrow, moment values)
    const In = opts.In;
    if (opts.loads && In) {
      ends.forEach(({ b, endP }) => {
        const P = In.static.P[b.i], dir = new THREE.Vector3(b.a[0], b.a[1], 0).normalize(), len = 0.55;
        if (P) {
          const start = V(endP).add(dir.clone().multiplyScalar(P > 0 ? 0.05 : 0.05 + len));
          scene.add(new THREE.ArrowHelper(P > 0 ? dir : dir.clone().negate(), start, len, 0xCC1A1A, 0.14, 0.08));
        }
        const tip = [endP[0] + b.a[0] * (0.7 * G.D), endP[1] + b.a[1] * (0.7 * G.D), 0];
        labels.push({ at: tip, html: `P = ${In.static.P[b.i]} kN<br>M<sub>ipb</sub> = ${In.static.Mipb[b.i]} · M<sub>opb</sub> = ${In.static.Mopb[b.i]} kN·m`, load: true });
      });
    }
    if (opts.dims) {
      labels.push({ at: [L.x0 + 0.3 * G.D, -L.R * 1.1, L.R * 1.2], html: `Chord D = ${G.D}, T = ${G.T} mm`, dim: true });
      ends.forEach(({ b, endP }) => labels.push({ at: [endP[0] - 0.55 * b.d * (b.a[0] >= 0 ? -1 : 1) * Math.abs(b.a[1]), endP[1] - 0.3 * G.D, 0.6 * b.d], html: `d = ${b.d}, t = ${b.t} mm, θ = ${b.theta}°`, dim: true }));
    }

    // overlay: labels, colour bar, tooltip
    const lay = document.createElement('div'); lay.style.cssText = 'position:absolute;inset:0;pointer-events:none;overflow:hidden';
    host.appendChild(lay);
    const els = labels.map((l) => { const e = document.createElement('div');
      e.innerHTML = l.html;
      e.style.cssText = `position:absolute;transform:translate(-50%,-115%);white-space:nowrap;font:${l.bold ? 700 : 500} 12px Inter,Arial,sans-serif;padding:2px 6px;border-radius:5px;` +
        (l.load ? 'background:rgba(255,255,255,.9);color:#B11414;border:1px solid #e3b3b3' : l.dim ? 'background:rgba(235,241,247,.95);color:#122;border:1px solid #c8d4df' : `background:rgba(255,255,255,.93);color:${l.bold ? '#B11414' : '#111'};border:1px solid ${l.bold ? '#d99' : '#ccc'}`);
      lay.appendChild(e); return e; });
    const bar = document.createElement('div');
    const stops = [...Array(11).keys()].map((k) => { const c = turbo(k / 10).map((v) => Math.round(v * 255)); return `rgb(${c}) ${k * 10}%`; }).join(',');
    const fmt = (v) => v.toFixed(opts.unit === '' ? 2 : 0);
    bar.style.cssText = 'position:absolute;right:12px;top:12px;bottom:12px;width:64px;display:flex;flex-direction:column;align-items:center;gap:4px;font:600 11px Inter,Arial,sans-serif;color:#1b2a36';
    bar.innerHTML = `<span>${fmt(hi)}</span><div style="flex:1;width:14px;border-radius:7px;background:linear-gradient(to top,${stops});border:1px solid rgba(0,0,0,.2)"></div><span>${fmt(lo)}</span><span style="writing-mode:vertical-rl;transform:rotate(180deg);font-weight:500;position:absolute;left:-6px;top:50%;translate:0 -50%">${opts.label}${opts.unit ? ' (' + opts.unit + ')' : ''}</span>`;
    lay.appendChild(bar);
    const tip = document.createElement('div');
    tip.style.cssText = 'position:absolute;pointer-events:none;background:rgba(14,26,36,.92);color:#fff;font-size:12px;padding:6px 8px;border-radius:6px;display:none;white-space:nowrap;z-index:5';
    host.appendChild(tip);

    const ctl = new THREE.OrbitControls(cam, renderer.domElement);
    const tgt = () => ctl.target.set((L.x0 + L.x1) / 2 * S, 0.4, 0);
    tgt(); ctl.update();
    const v3 = new THREE.Vector3();
    const draw = () => {
      renderer.render(scene, cam);
      const w = renderer.domElement.clientWidth, h = renderer.domElement.clientHeight;
      labels.forEach((l, i) => { v3.copy(V(l.at)).project(cam); const e = els[i];
        if (v3.z > 1) { e.style.display = 'none'; return; }
        e.style.display = ''; e.style.left = ((v3.x + 1) / 2 * w) + 'px'; e.style.top = ((1 - v3.y) / 2 * h) + 'px'; });
    };
    ctl.addEventListener('change', draw);
    const ray = new THREE.Raycaster(), mv = new THREE.Vector2(), name = opts.name || ((p) => `${p.weld} ${p.side} ${p.loc}`);
    const onMove = (e) => {
      const r = renderer.domElement.getBoundingClientRect();
      mv.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
      ray.setFromCamera(mv, cam);
      const hit = ray.intersectObjects(dots, false)[0];
      let txt = '';
      if (hit && hit.object.userData.d) { const d = hit.object.userData.d; txt = `${name(d.p)}<br>${opts.label}: ${fmt(d.v)}${opts.unit ? ' ' + opts.unit : ''} · fatigue UC ${d.p.UC.toFixed(2)}`; }
      else if (hit && hit.object.userData.w) {
        const w = hit.object.userData.w;
        if (w.maxOnly) txt = `${name(w.p)}<br>${opts.label}: ${fmt(w.v)}${opts.unit ? ' ' + opts.unit : ''} (largest along the weld) · UC ${w.p.UC.toFixed(2)}`;
        else { const fr = frame(w.b), q = hit.point.clone().multiplyScalar(1 / S); const rel = [q.x - w.b.C[0], q.y - w.b.C[1], q.z];
          const sAx = rel[0] * fr.a[0] + rel[1] * fr.a[1], pu = (rel[0] - sAx * fr.a[0]) * fr.u[0] + (rel[1] - sAx * fr.a[1]) * fr.u[1];
          const phi = ((Math.atan2(rel[2], pu) * 180 / Math.PI) + 360) % 360;
          txt = `${phi.toFixed(0)}° around the brace (0° = heel)<br>${opts.label} ≈ ${fmt(w.f(phi))}${opts.unit ? ' ' + opts.unit : ''} (interpolated)`; }
      }
      if (txt) { tip.innerHTML = txt; tip.style.left = (e.clientX - r.left + 12) + 'px'; tip.style.top = (e.clientY - r.top + 12) + 'px'; tip.style.display = 'block'; } else tip.style.display = 'none';
    };
    renderer.domElement.addEventListener('pointermove', onMove);
    renderer.domElement.addEventListener('pointerleave', () => (tip.style.display = 'none'));
    const ro = new ResizeObserver(() => { const w = host.clientWidth; if (!w) return; const h = Math.max(440, Math.min(640, w * 0.62)); renderer.setSize(w, h); cam.aspect = w / h; cam.updateProjectionMatrix(); draw(); });
    ro.observe(host);
    draw();
    host.__dispose = () => { ro.disconnect(); ctl.dispose(); renderer.dispose(); scene.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); }); };
    host.__reset = () => { home(); tgt(); ctl.update(); draw(); };
    host.__range = [lo, hi];
  }

  root.Trishul3D = { layout, frame, weldPoint, weldS, placeOf, braceOf, ucColour, turbo, pchip, periodic, view3D };
  if (typeof module !== 'undefined' && module.exports) module.exports = root.Trishul3D;
})(typeof window !== 'undefined' ? window : globalThis);
