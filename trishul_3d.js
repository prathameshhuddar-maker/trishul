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

  const ucColour = (uc) => {                       // green -> amber -> red, dark red above 1
    if (uc > 1) return 0x8E1B10;
    const t = Math.max(0, Math.min(1, uc));
    const g = [46, 158, 91], y = [242, 165, 65], r = [214, 64, 48];
    const mix = (A, B, s) => A.map((v, k) => Math.round(v + (B[k] - v) * s));
    const c = t < 0.5 ? mix(g, y, t / 0.5) : mix(y, r, (t - 0.5) / 0.5);
    return (c[0] << 16) | (c[1] << 8) | c[2];
  };

  function view3D(host, E, opts) {
    const THREE = root.THREE;
    if (host.__dispose) host.__dispose();
    host.innerHTML = '';
    const test = document.createElement('canvas');
    if (!(test.getContext('webgl') || test.getContext('experimental-webgl'))) {
      host.innerHTML = '<p class="note">This browser has WebGL switched off, so the 3D view cannot be drawn. The joint sketch to scale is on the Summary tab.</p>';
      return;
    }
    const G = E.G, J = G.type, L = layout(G), S = 1 / G.D;      // scene units: chord diameters
    const W = host.clientWidth || 800, H = Math.max(420, Math.min(620, W * 0.62));
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2)); renderer.setSize(W, H);
    host.appendChild(renderer.domElement); renderer.domElement.style.borderRadius = '12px'; renderer.domElement.style.display = 'block';
    const scene = new THREE.Scene();
    const cam = new THREE.PerspectiveCamera(35, W / H, 0.01, 100);
    const span = (L.x1 - L.x0) * S;
    cam.position.set(span * 0.35, span * 0.55, span * 1.15);
    scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 0.85));
    const sun = new THREE.DirectionalLight(0xffffff, 0.75); sun.position.set(2, 4, 3); scene.add(sun);
    const sun2 = new THREE.DirectionalLight(0xffffff, 0.3); sun2.position.set(-3, -1, -2); scene.add(sun2);
    const V = (p) => new THREE.Vector3(p[0] * S, p[1] * S, p[2] * S);

    // chord
    const chordMat = new THREE.MeshStandardMaterial({ color: 0xB9C7D3, metalness: 0.15, roughness: 0.6, transparent: true, opacity: opts && opts.ghost ? 0.35 : 1 });
    const chord = new THREE.Mesh(new THREE.CylinderGeometry(L.R * S, L.R * S, (L.x1 - L.x0) * S, 72, 1, false), chordMat);
    chord.rotation.z = Math.PI / 2; chord.position.x = (L.x0 + L.x1) / 2 * S; scene.add(chord);
    const capMat = new THREE.MeshStandardMaterial({ color: 0x8FA3B3, roughness: 0.7, side: THREE.DoubleSide });
    [L.x0, L.x1].forEach((x) => { const ring = new THREE.Mesh(new THREE.RingGeometry((L.R - G.T) * S, L.R * S, 72), capMat); ring.rotation.y = Math.PI / 2; ring.position.x = x * S; scene.add(ring); });

    // braces: from the chord axis out to 2.2 d beyond the chord surface, hollow ends
    const cols = [0x0B5E8A, 0x2E7D6B, 0x0B5E8A];
    const braceCol = (i) => (J === 'KT' ? (i === 1 ? 0x2E7D6B : 0x0B5E8A) : J === 'X' ? 0x0B5E8A : cols[i]);
    for (const b of L.br) {
      const s0 = -L.R / Math.abs(b.a[1]), s1 = 2.2 * b.d + (b.d / 2) / Math.tan(rad(b.theta || 90)) * 0.5;
      const len = (s1 - s0) * S;
      const m = new THREE.Mesh(new THREE.CylinderGeometry(b.d / 2 * S, b.d / 2 * S, len, 56, 1, true),
        new THREE.MeshStandardMaterial({ color: braceCol(b.i), metalness: 0.15, roughness: 0.55, side: THREE.DoubleSide }));
      const mid = [b.C[0] + (s0 + s1) / 2 * b.a[0], b.C[1] + (s0 + s1) / 2 * b.a[1], 0];
      m.position.copy(V(mid)); m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(b.a[0], b.a[1], 0).normalize());
      scene.add(m);
      const end = new THREE.Mesh(new THREE.RingGeometry((b.d / 2 - b.t) * S, b.d / 2 * S, 56), new THREE.MeshStandardMaterial({ color: 0x6E8496, side: THREE.DoubleSide }));
      end.position.copy(V([b.C[0] + s1 * b.a[0], b.C[1] + s1 * b.a[1], 0])); end.quaternion.copy(m.quaternion); end.rotateX(Math.PI / 2); scene.add(end);
      // weld line
      const pts = []; for (let k = 0; k <= 96; k++) pts.push(V(weldPoint(L, b, k * 360 / 96)));
      scene.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0x1B2A36 })));
    }

    // hot spots
    const F = E.fatigue, markers = [], gov = F.points[F.governing];
    const r0 = 0.028;
    F.points.forEach((p, idx) => {
      for (const { bi, phi } of placeOf(J, G, p)) {
        const b = L.br.find((x) => x.i === bi); if (!b) continue;
        const q = weldPoint(L, b, phi), fr = frame(b), pr = rad(phi);
        let pos;
        if (p.side === 'brace') { const k = 0.045 * G.D; pos = [q[0] + fr.a[0] * k, q[1] + fr.a[1] * k, q[2]]; }
        else {
          const v = [Math.cos(pr) * fr.u[0], Math.cos(pr) * fr.u[1], Math.sin(pr)], k = 0.045 * G.D;
          const t = [q[0] + v[0] * k, q[1] + v[1] * k, q[2] + v[2] * k], n = Math.hypot(t[1], t[2]) / L.R;
          pos = [t[0], t[1] / n, t[2] / n];
        }
        const isGov = idx === F.governing;
        const sph = new THREE.Mesh(new THREE.SphereGeometry(r0 * (isGov ? 1.7 : 1), 20, 14), new THREE.MeshStandardMaterial({ color: ucColour(p.UC), emissive: ucColour(p.UC), emissiveIntensity: 0.25, roughness: 0.4 }));
        sph.position.copy(V(pos)); sph.userData = { p, isGov }; scene.add(sph); markers.push(sph);
        if (isGov) { const ring = new THREE.Mesh(new THREE.TorusGeometry(r0 * 2.4, r0 * 0.25, 10, 40), new THREE.MeshBasicMaterial({ color: 0x111111 })); ring.position.copy(sph.position); ring.lookAt(cam.position); ring.userData.face = true; scene.add(ring); markers.gov = ring; }
      }
    });

    // OK and KT: the models give the largest SCF anywhere along each weld, so the weld line itself is coloured
    const offPt = (b, phi, side) => {
      const q = weldPoint(L, b, phi), fr = frame(b), pr = rad(phi), k = 0.03 * G.D;
      if (side === 'brace') return [q[0] + fr.a[0] * k, q[1] + fr.a[1] * k, q[2]];
      const v = [Math.cos(pr) * fr.u[0], Math.cos(pr) * fr.u[1], Math.sin(pr)];
      const t = [q[0] + v[0] * k, q[1] + v[1] * k, q[2] + v[2] * k], n = Math.hypot(t[1], t[2]) / L.R;
      return [t[0], t[1] / n, t[2] / n];
    };
    F.points.forEach((p, idx) => {
      if (p.loc !== 'max' || F.points.some((x) => x.weld === p.weld && x.side === p.side && x.loc !== 'max')) return;
      const bi = braceOf(J, G, p); if (bi === null || bi === undefined) return;
      const b = L.br.find((x) => x.i === bi); if (!b) return;
      const pts = []; for (let k = 0; k <= 96; k++) pts.push(V(offPt(b, k * 360 / 96, p.side)));
      const curve = new THREE.CatmullRomCurve3(pts, true), isGov = idx === F.governing;
      const tube = new THREE.Mesh(new THREE.TubeGeometry(curve, 192, r0 * (isGov ? 0.75 : 0.45), 8, true),
        new THREE.MeshStandardMaterial({ color: ucColour(p.UC), emissive: ucColour(p.UC), emissiveIntensity: 0.25, roughness: 0.4 }));
      tube.userData = { p, isGov }; scene.add(tube); markers.push(tube);
      if (isGov) { const o = new THREE.Mesh(new THREE.TubeGeometry(curve, 192, r0 * 0.95, 8, true), new THREE.MeshBasicMaterial({ color: 0x111111, side: THREE.BackSide })); scene.add(o); }
    });

    const ctl = new THREE.OrbitControls(cam, renderer.domElement);
    ctl.target.set((L.x0 + L.x1) / 2 * S, 0.35, 0); ctl.enableDamping = false; ctl.update();
    const tip = document.createElement('div');
    tip.style.cssText = 'position:absolute;pointer-events:none;background:rgba(14,26,36,.92);color:#fff;font-size:12px;padding:6px 8px;border-radius:6px;display:none;white-space:nowrap;z-index:5';
    host.style.position = 'relative'; host.appendChild(tip);
    const name = opts && opts.name ? opts.name : (p) => `${p.weld} ${p.side} ${p.loc}`;
    const draw = () => { if (markers.gov) markers.gov.lookAt(cam.position); renderer.render(scene, cam); };
    ctl.addEventListener('change', draw);
    const ray = new THREE.Raycaster(), mv = new THREE.Vector2();
    const onMove = (e) => {
      const r = renderer.domElement.getBoundingClientRect();
      mv.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
      ray.setFromCamera(mv, cam);
      const hit = ray.intersectObjects(markers, false)[0];
      if (hit) { const p = hit.object.userData.p; tip.innerHTML = `${name(p)}<br>range ${p.S.toFixed(0)} MPa · UC ${p.UC.toFixed(2)}${hit.object.userData.isGov ? ' · governing' : ''}`; tip.style.left = (e.clientX - r.left + 12) + 'px'; tip.style.top = (e.clientY - r.top + 12) + 'px'; tip.style.display = 'block'; }
      else tip.style.display = 'none';
    };
    renderer.domElement.addEventListener('pointermove', onMove);
    renderer.domElement.addEventListener('pointerleave', () => (tip.style.display = 'none'));
    const ro = new ResizeObserver(() => { const w = host.clientWidth; if (!w) return; const h = Math.max(420, Math.min(620, w * 0.62)); renderer.setSize(w, h); cam.aspect = w / h; cam.updateProjectionMatrix(); draw(); });
    ro.observe(host);
    draw();
    host.__dispose = () => { ro.disconnect(); ctl.dispose(); renderer.dispose(); scene.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); }); };
    host.__reset = () => { cam.position.set(span * 0.35, span * 0.55, span * 1.15); ctl.target.set((L.x0 + L.x1) / 2 * S, 0.35, 0); ctl.update(); draw(); };
  }

  root.Trishul3D = { layout, frame, weldPoint, placeOf, braceOf, ucColour, view3D };
  if (typeof module !== 'undefined' && module.exports) module.exports = root.Trishul3D;
})(typeof window !== 'undefined' ? window : globalThis);
