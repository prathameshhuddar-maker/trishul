/* TRISHUL engine (JavaScript) — a line-by-line port of the MATLAB package +scf v4
 * (efthymiouTY, jointParams, jointFeatures, gpEval, scfJoint, snCurveWJ, damageWeibull,
 *  fatigueJoint, classifyBraces, jointStrength, evaluateJoint, designSearchJoint).
 * Units: mm, deg, kN, kNm, MPa, chord length in m, years.
 * Verified against the MATLAB/Octave implementation (verify_engine.js).
 * Works in the browser (window.Trishul) and in Node (module.exports). */
(function (root) {
  'use strict';
  const sind = (d) => Math.sin(d * Math.PI / 180);

  // ---------------------------------------------------------------- Efthymiou T/Y (API C5.3.2)
  function efthymiouTY(b, g, t, theta, a) {
    const s = sind(theta);
    let F1 = 1, F3 = 1;
    if (a < 12) {
      F1 = 1 - (0.83 * b - 0.56 * b * b - 0.02) * Math.pow(g, 0.23) * Math.exp(-0.21 * Math.pow(g, -1.16) * Math.pow(a, 2.5));
      F3 = 1 - 0.55 * Math.pow(b, 1.8) * Math.pow(g, 0.16) * Math.exp(-0.49 * Math.pow(g, -0.89) * Math.pow(a, 1.8));
    }
    const T1 = g * Math.pow(t, 1.1) * (1.11 - 3 * (b - 0.52) ** 2) * Math.pow(s, 1.6) * F1;
    const T2 = Math.pow(g, 0.2) * t * (2.65 + 5 * (b - 0.65) ** 2) + t * b * (0.25 * a - 3) * s;
    const T3 = (1.3 + g * Math.pow(t, 0.52) * Math.pow(a, 0.1) * (0.187 - 1.25 * Math.pow(b, 1.1) * (b - 0.96)) * Math.pow(s, 2.7 - 0.01 * a)) * F1;
    const T4 = 3 + Math.pow(g, 1.2) * (0.12 * Math.exp(-4 * b) + 0.011 * b * b - 0.045) + b * t * (0.1 * a - 1.2);
    const T8 = 1.45 * b * Math.pow(t, 0.85) * Math.pow(g, 1 - 0.68 * b) * Math.pow(s, 0.7);
    const T9 = 1 + 0.65 * b * Math.pow(t, 0.4) * Math.pow(g, 1.09 - 0.77 * b) * Math.pow(s, 0.06 * g - 1.16);
    const T10u = g * t * b * (1.7 - 1.05 * b ** 3) * Math.pow(s, 1.6);
    const T10 = T10u * F3;
    const T11 = Math.pow(t, -0.54) * Math.pow(g, -0.05) * (0.99 - 0.47 * b + 0.08 * b ** 4) * T10u * F3;
    return {
      axial_chord_saddle: T1, axial_chord_crownheel: T2, axial_chord_crowntoe: T2,
      axial_brace_saddle: T3, axial_brace_crownheel: T4, axial_brace_crowntoe: T4,
      ipb_chord_crownheel: T8, ipb_chord_crowntoe: T8, ipb_brace_crownheel: T9, ipb_brace_crowntoe: T9,
      opb_chord_saddle: T10, opb_brace_saddle: T11
    };
  }

  // ---------------------------------------------------------------- parameters and GP inputs
  function jointParams(G) {
    const P = { type: G.type.toUpperCase() };
    P.gamma = G.D / (2 * G.T);
    P.alpha = 2 * G.L * 1000 / G.D;
    P.beta = G.br.map((b) => b.d / G.D);
    P.tau = G.br.map((b) => b.t / G.T);
    P.theta = G.br.map((b) => b.theta);
    P.dt = G.br.map((b) => b.d / b.t);
    P.zeta = (G.g === undefined || G.g === null) ? NaN : G.g / G.D;
    if (P.type === 'OK') {
      if (G.br[0].t >= G.br[1].t) { P.through = 0; P.lap = 1; } else { P.through = 1; P.lap = 0; }
      const q = -G.g;
      P.ovf = q / (G.br[P.lap].d / sind(G.br[P.lap].theta));
    }
    return P;
  }

  function jointFeatures(models, J, P, k) {         // k = 0-based weld brace for K
    const M = models[J];
    let x, names;
    if (J === 'X') {
      x = [P.beta[0], Math.log(P.gamma), P.tau[0], P.theta[0] / 90, Math.log(P.alpha)];
      names = ['beta', 'ln gamma', 'tau', 'theta/90', 'ln alpha'];
    } else if (J === 'K') {
      const o = 1 - k;
      x = [P.beta[k], P.tau[k], P.theta[k], P.beta[o], P.tau[o], P.theta[o], Math.log(P.gamma), Math.log(P.alpha), Math.sqrt(Math.max(P.zeta, 0))];
      names = ['beta_k', 'tau_k', 'theta_k', 'beta_o', 'tau_o', 'theta_o', 'ln gamma', 'ln alpha', 'sqrt zeta'];
    } else if (J === 'OK') {
      const a = P.through, b = P.lap;
      x = [P.beta[a], P.tau[a], P.theta[a], P.beta[b], P.tau[b], P.theta[b], Math.log(P.gamma), Math.log(P.alpha), P.ovf];
      names = ['beta_T', 'tau_T', 'theta_T', 'beta_L', 'tau_L', 'theta_L', 'ln gamma', 'ln alpha', 'overlap fraction'];
    } else {
      x = [P.beta[0], P.tau[0], P.theta[0], P.beta[1], P.tau[1], Math.log(P.gamma), Math.log(P.alpha), Math.sqrt(Math.max(P.zeta, 0))];
      names = ['beta_o', 'tau_o', 'theta_o', 'beta_c', 'tau_c', 'ln gamma', 'ln alpha', 'sqrt zeta'];
    }
    const U = x.map((v, i) => (v - M.LO[i]) / (M.HI[i] - M.LO[i]));
    const msgs = [];
    U.forEach((u, i) => { if (u < -1e-6 || u > 1 + 1e-6) msgs.push(`${names[i]} = ${+x[i].toPrecision(3)} outside the ${J} FE database range`); });
    return { U, msgs };
  }

  // ---------------------------------------------------------------- GP prediction
  // Cholesky factor of K(X,X) + (noise + 1e-10) I, built once per GP in double precision
  // (sklearn's L_, alpha = 1e-10); gives the 95% band for every GP, not only the weak ones.
  function cholGP(m) {
    if (m.Lfull) return m.Lfull;
    const n = m.n, d = m.ls.length, X = m.X, A = new Float64Array(n * n);
    for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
      let r2 = 0;
      for (let k = 0; k < d; k++) { const z = (X[i * d + k] - X[j * d + k]) / m.ls[k]; r2 += z * z; }
      const r = Math.sqrt(5 * r2);
      A[i * n + j] = m.c * (1 + r + r * r / 3) * Math.exp(-r) + (i === j ? m.noise + 1e-10 : 0);
    }
    for (let j = 0; j < n; j++) {
      let s = A[j * n + j];
      for (let k = 0; k < j; k++) s -= A[j * n + k] * A[j * n + k];
      const djj = Math.sqrt(s); A[j * n + j] = djj;
      for (let i = j + 1; i < n; i++) {
        let t = A[i * n + j];
        for (let k = 0; k < j; k++) t -= A[i * n + k] * A[j * n + k];
        A[i * n + j] = t / djj;
      }
    }
    m.Lfull = A; return A;
  }

  function gpEval(models, J, key, U, wantSd) {
    const M = models[J];
    const m = M.gp[key];
    if (!m) throw new Error(`No GP "${key}" in the ${J} database`);
    const n = m.n, d = m.ls.length, X = m.X;
    let mu = 0; const K = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      let r2 = 0;
      for (let j = 0; j < d; j++) { const z = (U[j] - X[i * d + j]) / m.ls[j]; r2 += z * z; }
      const r = Math.sqrt(5 * r2);
      K[i] = m.c * (1 + r + r * r / 3) * Math.exp(-r);
      mu += K[i] * m.alpha[i];
    }
    mu = mu * m.ystd + m.ymean;
    let sd = NaN;
    if (wantSd) {                                          // forward substitution L v = K
      const Lf = cholGP(m);
      const v = new Float64Array(n); let s2 = m.c + m.noise;
      for (let i = 0; i < n; i++) {
        let s = K[i];
        for (let j = 0; j < i; j++) s -= Lf[i * n + j] * v[j];
        v[i] = s / Lf[i * n + i]; s2 -= v[i] * v[i];
      }
      sd = Math.sqrt(Math.max(s2, 0)) * m.ystd;
    }
    return { mu, sd, weak: m.weak, cv: m.cv };
  }

  // ---------------------------------------------------------------- FE-corrected SCFs
  function refTY(E, load, side, loc) {
    if (load === 'axial') {
      if (loc === 'saddle') return E[`axial_${side}_saddle`];
      if (loc === 'max') return Math.max(E[`axial_${side}_saddle`], E[`axial_${side}_crownheel`]);
      return E[`axial_${side}_crownheel`];
    }
    if (load === 'ipb') return E[`ipb_${side}_crownheel`];
    return E[`opb_${side}_saddle`];
  }

  function scfJoint(models, G, opt) {
    const allSd = !!(opt && opt.allSd);
    const P = jointParams(G);
    const H = []; let msgs = [];
    const thkOf = (side, k) => (side === 'chord' ? G.T : G.br[k].t);
    const addLog = (J, key, U, ref, w, wb, s, loc, src, load, th, isOwn) => {
      // VAL3 (17 Dec 2026): for overlapped K the GP mean under-reads the lap-brace welds where the design
      // search optimises (selection bias), so every overlapped K SCF uses the upper 95 % bound.
      const r = gpEval(models, J, key, U, allSd || models[J].gp[key].weak || J === 'OK');
      if (J === 'OK') r.weak = true;
      const fe = ref * Math.exp(r.mu);
      const hi = isNaN(r.sd) ? NaN : ref * Math.exp(r.mu + 1.96 * r.sd);
      const lo = isNaN(r.sd) ? NaN : ref * Math.exp(r.mu - 1.96 * r.sd);
      let v = r.weak ? hi : fe, basis = r.weak ? 'upper95' : 'mean';
      if (isOwn && v < 1.5) { v = 1.5; basis = 'min'; }
      H.push({ weld: w, wb, side: s, loc, src, load, key, ref, fe, hi95: hi, lo95: lo, scf: v, weak: r.weak, cv: r.cv, basis, thk: th });
      return H[H.length - 1];
    };
    const addRaw = (J, key, U, w, wb, s, loc, src, load, th) => {
      const r = gpEval(models, J, key, U, allSd || models[J].gp[key].weak);
      const v = r.weak ? Math.abs(r.mu) + 1.96 * r.sd : Math.abs(r.mu);
      H.push({ weld: w, wb, side: s, loc, src, load, key, ref: NaN, fe: r.mu, hi95: isNaN(r.sd) ? NaN : Math.abs(r.mu) + 1.96 * r.sd,
        lo95: isNaN(r.sd) ? NaN : Math.max(0, Math.abs(r.mu) - 1.96 * r.sd), scf: v, weak: r.weak, cv: r.cv, basis: r.weak ? 'upper95' : 'mean', thk: th });
      return H[H.length - 1];
    };
    const addFixed = (key, v, w, wb, s, loc, src, load, th) =>
      H.push({ weld: w, wb, side: s, loc, src, load, key, ref: NaN, fe: v, hi95: NaN, lo95: NaN, scf: v, weak: false, basis: key.startsWith('carry-over max') ? 'envelope' : 'copy', copyOf: key, thk: th });

    if (P.type === 'X') {
      const f = jointFeatures(models, 'X', P, 0); msgs = f.msgs; const U = f.U;
      const E = efthymiouTY(P.beta[0], P.gamma, P.tau[0], P.theta[0], P.alpha);
      const L3 = [['sad', 'saddle'], ['ch', 'crown heel'], ['ct', 'crown toe']];
      for (let k = 0; k < 2; k++) {
        const o = 1 - k, w = 'AB'[k];
        for (const s of ['chord', 'brace']) {
          const c = s[0], th = thkOf(s, k); let carMax = 0;
          for (const [ab, loc] of L3) {
            addLog('X', `own_ax_${c}_${ab}`, U, refTY(E, 'axial', s, loc), w, k, s, loc, k, 'axial', th, true);
            carMax = Math.max(carMax, addRaw('X', `car_ax_${c}_${ab}`, U, w, k, s, loc, o, 'axial', th).scf);
          }
          for (const [ab, loc] of L3.slice(1)) addLog('X', `own_ipb_${c}_${ab}`, U, refTY(E, 'ipb', s, loc), w, k, s, loc, k, 'ipb', th, true);
          const own = addLog('X', `own_opb_${c}_sad`, U, refTY(E, 'opb', s, 'saddle'), w, k, s, 'saddle', k, 'opb', th, true);
          const carOpb = addRaw('X', `car_opb_${c}_sad`, U, w, k, s, 'saddle', o, 'opb', th).scf;
          addLog('X', `mxown_ax_${c}_max`, U, refTY(E, 'axial', s, 'saddle'), w, k, s, 'max', k, 'axial', th, true);
          addFixed('carry-over max', carMax, w, k, s, 'max', o, 'axial', th);
          addFixed('own opb saddle', own.scf, w, k, s, 'max', k, 'opb', th);
          addFixed('carry opb saddle', carOpb, w, k, s, 'max', o, 'opb', th);
        }
      }
    } else if (P.type === 'K') {
      const L3 = ['saddle', 'crown heel', 'crown toe'];
      for (let k = 0; k < 2; k++) {
        const o = 1 - k, w = 'AB'[k];
        const f = jointFeatures(models, 'K', P, k); msgs = msgs.concat(f.msgs); const U = f.U;
        const E = efthymiouTY(P.beta[k], P.gamma, P.tau[k], P.theta[k], P.alpha);
        for (const s of ['chord', 'brace']) {
          const th = thkOf(s, k); let carMax = 0;
          for (const loc of L3) {
            addLog('K', `own|axial|${s}|${loc}`, U, refTY(E, 'axial', s, loc), w, k, s, loc, k, 'axial', th, true);
            carMax = Math.max(carMax, addRaw('K', `car|axial|${s}|${loc}`, U, w, k, s, loc, o, 'axial', th).scf);
          }
          for (const loc of L3.slice(1)) {
            addLog('K', `own|ipb|${s}|${loc}`, U, refTY(E, 'ipb', s, loc), w, k, s, loc, k, 'ipb', th, true);
            addRaw('K', `car|ipb|${s}|${loc}`, U, w, k, s, loc, o, 'ipb', th);
          }
          addLog('K', `own|opb|${s}|saddle`, U, refTY(E, 'opb', s, 'saddle'), w, k, s, 'saddle', k, 'opb', th, true);
          const carOpb = addRaw('K', `car|opb|${s}|saddle`, U, w, k, s, 'saddle', o, 'opb', th).scf;
          addLog('K', `max|axial|${s}|max around weld`, U, refTY(E, 'axial', s, 'saddle'), w, k, s, 'max', k, 'axial', th, true);
          addFixed('carry-over max', carMax, w, k, s, 'max', o, 'axial', th);
          addLog('K', `max|opb|${s}|max around weld`, U, refTY(E, 'opb', s, 'saddle'), w, k, s, 'max', k, 'opb', th, true);
          addFixed('carry opb saddle', carOpb, w, k, s, 'max', o, 'opb', th);
        }
      }
    } else if (P.type === 'OK') {
      const f = jointFeatures(models, 'OK', P, 0); msgs = f.msgs; const U = f.U;
      const idx = { T: P.through, L: P.lap };
      for (const [w, wl] of [['TC', 'T'], ['LC', 'L'], ['LT', 'L']]) {
        const wb = idx[wl];
        const E = efthymiouTY(P.beta[wb], P.gamma, P.tau[wb], P.theta[wb], P.alpha);
        for (const s of ['chord', 'brace']) {
          const th = (w === 'LT' && s === 'chord') ? G.br[P.through].t : thkOf(s, wb);
          for (const src of ['T', 'L']) for (const ld of ['axial', 'ipb', 'opb'])
            addLog('OK', `${w}|${s}|load on ${src}|${ld}`, U, refTY(E, ld, s, 'max'), w, wb, s, 'max', idx[src], ld, th, idx[src] === wb);
        }
      }
    } else if (P.type === 'KT') {
      const f = jointFeatures(models, 'KT', P, 0); msgs = f.msgs; const U = f.U;
      for (let k = 0; k < 3; k++) {
        const E = efthymiouTY(P.beta[k], P.gamma, P.tau[k], P.theta[k], P.alpha);
        let w, srcs;
        if (k === 1) { w = 'CEN-B'; srcs = [['own', 1], ['outer', 0], ['outer', 2]]; }
        else { w = 'OUT-' + 'ABC'[k]; srcs = [['own', k], ['central', 1], ['far outer', 2 - k]]; }
        const grp = w.slice(0, 3);
        for (const s of ['chord', 'brace']) {
          const th = thkOf(s, k);
          for (const [sn, si] of srcs) for (const ld of ['axial', 'ipb', 'opb'])
            addLog('KT', `${grp}|${s}|load on ${sn}|${ld}`, U, refTY(E, ld, s, 'max'), w, k, s, 'max', si, ld, th, si === k);
        }
      }
    } else throw new Error('Joint type ' + P.type + ' not covered by scfJoint');
    H.msgs = msgs;
    return H;
  }

  // ---------------------------------------------------------------- S-N curve and Weibull damage
  function snCurveWJ(thk, env) {
    const C = { m1: 3, m2: 5, logk2: 16.13, logk1: env === 'air' ? 12.48 : 12.48 - Math.log10(2) };
    C.kt = Math.max(1, Math.pow(thk / 16, 0.25));
    C.S1 = Math.pow(10, (C.logk2 - C.logk1) / (C.m2 - C.m1));
    C.N = (S) => {
      const Se = S * C.kt;
      if (Se <= 0) return Infinity;
      return Se >= C.S1 ? Math.pow(10, C.logk1 - C.m1 * Math.log10(Se)) : Math.pow(10, C.logk2 - C.m2 * Math.log10(Se));
    };
    return C;
  }
  function lnGamma(z) {                                  // Lanczos (g = 7, n = 9)
    const c = [0.99999999999980993, 676.5203681218851, -1259.1392167224028, 771.32342877765313, -176.61502916214059,
      12.507343278686905, -0.13857109526572012, 9.9843695780195716e-6, 1.5056327351493116e-7];
    if (z < 0.5) return Math.log(Math.PI / Math.sin(Math.PI * z)) - lnGamma(1 - z);
    z -= 1; let x = c[0];
    for (let i = 1; i < 9; i++) x += c[i] / (z + i);
    const t = z + 7.5;
    return 0.5 * Math.log(2 * Math.PI) + (z + 0.5) * Math.log(t) - t + Math.log(x);
  }
  function gammaP(a, x) {                                // regularized lower incomplete gamma
    if (x <= 0) return 0;
    const gln = lnGamma(a);
    if (x < a + 1) {
      let ap = a, sum = 1 / a, del = sum;
      for (let n = 0; n < 1000; n++) { ap += 1; del *= x / ap; sum += del; if (Math.abs(del) < Math.abs(sum) * 1e-15) break; }
      return sum * Math.exp(-x + a * Math.log(x) - gln);
    }
    let b = x + 1 - a, c = 1e300, d = 1 / b, h = d;     // continued fraction for Q
    for (let i = 1; i < 1000; i++) {
      const an = -i * (i - a); b += 2;
      d = an * d + b; if (Math.abs(d) < 1e-300) d = 1e-300;
      c = b + an / c; if (Math.abs(c) < 1e-300) c = 1e-300;
      d = 1 / d; const del = d * c; h *= del;
      if (Math.abs(del - 1) < 1e-15) break;
    }
    return 1 - Math.exp(-x + a * Math.log(x) - gln) * h;
  }
  function damageWeibull(Smax, h, n0, C) {
    const q = Smax * C.kt / Math.pow(Math.log(n0), 1 / h);
    const x = Math.pow(C.S1 / q, h);
    const a1 = Math.pow(10, C.logk1), a2 = Math.pow(10, C.logk2);
    const A1 = 1 + C.m1 / h, A2 = 1 + C.m2 / h;
    const Gup = (1 - gammaP(A1, x)) * Math.exp(lnGamma(A1));
    const glo = gammaP(A2, x) * Math.exp(lnGamma(A2));
    return n0 * (Math.pow(q, C.m1) / a1 * Gup + Math.pow(q, C.m2) / a2 * glo);
  }

  // ---------------------------------------------------------------- fatigue (API 5)
  function fatigueJoint(H, dS, FL, opt) {
    opt = Object.assign({ life: 25, SF: 2, env: 'cp' }, opt || {});
    const loads = ['axial', 'ipb', 'opb'];
    const groups = new Map();
    for (const e of H) { const t = `${e.weld}|${e.side}|${e.loc}`; if (!groups.has(t)) groups.set(t, []); groups.get(t).push(e); }
    const points = []; const blocks = [];
    for (const [, es] of groups) {
      const C = dS.map(() => [0, 0, 0]);
      for (const e of es) C[e.src][loads.indexOf(e.load)] += Math.abs(e.scf);
      let S = 0;
      for (let k = 0; k < dS.length; k++) for (let j = 0; j < 3; j++) S += C[k][j] * Math.abs(dS[k][j]);
      const sn = snCurveWJ(es[0].thk, opt.env);
      let D, Db;
      if (FL.type === 'weibull') {
        const n0 = (FL.cyclesPerYear || 5e6) * opt.life;
        D = damageWeibull(S, FL.h, n0, sn); Db = [D];
      } else {
        Db = FL.bins.map(([fr, n]) => n * opt.life / sn.N(fr * S));
        D = Db.reduce((a, b) => a + b, 0);
      }
      points.push({ weld: es[0].weld, side: es[0].side, loc: es[0].loc, S, damage: D, life: opt.life / D, UC: opt.SF * D, thk: es[0].thk, coef: C });
      blocks.push(Db);
    }
    let k = 0; points.forEach((p, i) => { if (p.UC > points[k].UC) k = i; });
    const tot = blocks[k].reduce((a, b) => a + b, 0);
    return { points, UC: points[k].UC, governing: k, life: points[k].life, blockDamage: blocks[k].map((b) => b / tot), opt };
  }

  // ---------------------------------------------------------------- static strength (API 4.3)
  function classifyBraces(J, P) {
    const n = J.br.length;
    const th = J.br.map((b) => b.theta), side = J.br.map((b) => b.side), ord = J.br.map((b) => b.order);
    const N = P.map((p, k) => p * sind(th[k]));
    const C = { N, frac: [...Array(n)].map(() => [0, 0, 0]), Kw: [...Array(n)].map(() => Array(n).fill(0)), gap: [...Array(n)].map(() => Array(n).fill(NaN)) };
    for (const s of [-1, 1]) {
      const idx = [...Array(n).keys()].filter((k) => side[k] === s).sort((a, b) => ord[a] - ord[b]);
      for (let a = 0; a < idx.length; a++) for (let b = a + 1; b < idx.length; b++) {
        let g = 0;
        for (let m = a; m < b; m++) { g += J.gap[idx[m]]; if (m > a) g += J.br[idx[m]].d / sind(th[idx[m]]); }
        C.gap[idx[a]][idx[b]] = g; C.gap[idx[b]][idx[a]] = g;
      }
    }
    const rem = N.slice();
    for (const s of [-1, 1]) {
      const idx = [...Array(n).keys()].filter((k) => side[k] === s);
      const pos = idx.filter((k) => rem[k] > 0), neg = idx.filter((k) => rem[k] < 0);
      const Sp = pos.reduce((a, k) => a + rem[k], 0), Sn = -neg.reduce((a, k) => a + rem[k], 0);
      const bal = Math.min(Sp, Sn);
      if (bal <= 0) continue;
      for (const k of pos) { C.frac[k][0] = rem[k] * bal / Sp / Math.abs(N[k]); for (const j of neg) C.Kw[k][j] = -rem[j] / Sn; }
      for (const k of neg) { C.frac[k][0] = -rem[k] * bal / Sn / Math.abs(N[k]); for (const j of pos) C.Kw[k][j] = rem[j] / Sp; }
      for (const k of pos) rem[k] *= (1 - bal / Sp);
      for (const k of neg) rem[k] *= (1 - bal / Sn);
    }
    for (const sg of [-1, 1]) {
      const top = [...Array(n).keys()].filter((k) => side[k] === 1 && Math.sign(rem[k]) === sg);
      const bot = [...Array(n).keys()].filter((k) => side[k] === -1 && Math.sign(rem[k]) === sg);
      const St = Math.abs(top.reduce((a, k) => a + rem[k], 0)), Sb = Math.abs(bot.reduce((a, k) => a + rem[k], 0));
      const bal = Math.min(St, Sb);
      if (bal <= 0) continue;
      for (const k of top) C.frac[k][1] = Math.abs(rem[k]) * bal / St / Math.abs(N[k]);
      for (const k of bot) C.frac[k][1] = Math.abs(rem[k]) * bal / Sb / Math.abs(N[k]);
      for (const k of top) rem[k] *= (1 - bal / St);
      for (const k of bot) rem[k] *= (1 - bal / Sb);
    }
    for (let k = 0; k < n; k++) if (Math.abs(N[k]) > 0) C.frac[k][2] = Math.max(0, 1 - C.frac[k][0] - C.frac[k][1]);
    return C;
  }

  function gapFactor(zeta, phi, gam) {
    const gapQ = (z) => Math.max(1 + 0.2 * (1 - 2.8 * z) ** 3, 1.0);
    const ovQ = 0.13 + 0.65 * phi * Math.sqrt(gam);
    if (zeta >= 0.05) return gapQ(zeta);
    if (zeta <= -0.05) return ovQ;
    return ovQ + (zeta + 0.05) / 0.1 * (gapQ(0.05) - ovQ);
  }

  function jointStrength(J, L, FS) {
    FS = FS || 1.6;
    const D = J.D, T = J.T, Fy = J.Fy, gam = D / (2 * T);
    const C = classifyBraces(J, L.P);
    const Ach = Math.PI / 4 * (D * D - (D - 2 * T) ** 2), Py = Fy * Ach / 1e3, Mp = Fy * (D ** 3 - (D - 2 * T) ** 3) / 6 / 1e6;
    const Mc = Math.hypot(L.Mcipb, L.Mcopb);
    const A = Math.sqrt((FS * L.Pc / Py) ** 2 + (FS * Mc / Mp) ** 2);
    const qf = (c) => 1 + c[0] * (FS * L.Pc / Py) - c[1] * (FS * L.Mcipb / Mp) - c[2] * A * A;
    const br = J.br.map((b, k) => {
      const beta = b.d / D, s = sind(b.theta), Fyb = b.Fy || Fy;
      const base = Fy * T * T / (FS * s);
      const ten = L.P[k] >= 0;
      const QuY = ten ? 30 * beta : Math.min(2.8 + (20 + 0.8 * gam) * Math.pow(beta, 1.6), 2.8 + 36 * Math.pow(beta, 1.6));
      const QfY = qf([0.3, 0, 0.8]);
      const Qb = beta > 0.6 ? 0.3 / (beta * (1 - 0.833 * beta)) : 1;
      const QuX = ten ? (beta <= 0.9 ? 23 * beta : 20.7 + (beta - 0.9) * (17 * gam - 220)) : (2.8 + (12 + 0.1 * gam) * beta) * Qb;
      const w = Math.min(Math.max((beta - 0.9) / 0.1, 0), 1);
      const QfX = qf([0.2 * (1 - w) - 0.2 * w, 0, 0.5 * (1 - w) + 0.2 * w]);
      let PaK = 0, QuK = NaN;
      const partners = C.Kw[k].map((v, j) => (v > 0 ? j : -1)).filter((j) => j >= 0);
      partners.forEach((j, ii) => {
        const Qg = gapFactor(C.gap[k][j] / D, b.t * Fyb / (T * Fy), gam);
        const QuKj = Math.min((16 + 1.2 * gam) * Math.pow(beta, 1.2) * Qg, 40 * Math.pow(beta, 1.2) * Qg);
        PaK += C.Kw[k][j] * QuKj * qf([0.2, 0.2, 0.3]) * base / 1e3;
        if (ii === 0) QuK = QuKj;
      });
      const PaY = QuY * QfY * base / 1e3, PaX = QuX * QfX * base / 1e3;
      let fr = C.frac[k]; if (fr[0] + fr[1] + fr[2] === 0) fr = [0, 0, 1];
      const Pa = fr[0] * PaK + fr[1] * PaX + fr[2] * PaY;
      const QfM = qf([0.2, 0, 0.4]);
      const MaIpb = (5 + 0.7 * gam) * Math.pow(beta, 1.2) * QfM * base * b.d / 1e6;
      const MaOpb = (2.5 + (4.5 + 0.2 * gam) * Math.pow(beta, 2.6)) * QfM * base * b.d / 1e6;
      const tAx = Math.abs(L.P[k]) / Pa, tI = (L.Mipb[k] / MaIpb) ** 2, tO = Math.abs(L.Mopb[k]) / MaOpb;
      return { frac: fr, N: C.N[k], QuK, QuX, QuY, Qbeta: Qb, QfX, QfY, PaK, PaX, PaY, Pa, MaIpb, MaOpb, termAx: tAx, termIpb: tI, termOpb: tO, IR: tAx + tI + tO };
    });
    return { br, class: C, A, Py, Mp, IR: Math.max(...br.map((b) => b.IR)) };
  }

  // ---------------------------------------------------------------- full check of one geometry
  const section = (d, t) => ({ A: Math.PI / 4 * (d * d - (d - 2 * t) ** 2), Z: Math.PI / 32 * (d ** 4 - (d - 2 * t) ** 4) / d });

  // ---------------------------------------------------------------- T/Y joints (port of the v3.5 MATLAB engine:
  // correctedSCF, hotspotRanges (8 points), fatigueCheck, staticUC, allowableBending, evaluateDesign)
  function allowableBending(D, t, Fy, Es) {             // API 3.2.3
    const r = D / t;
    if (r <= 10340 / Fy) return 0.75 * Fy;
    if (r <= 20680 / Fy) return (0.84 - 1.74 * Fy * D / (Es * t)) * Fy;
    return (0.72 - 0.58 * Fy * D / (Es * t)) * Fy;
  }
  function staticTY(G, Fy, L, FS) {                     // API 4.3, T/Y joint
    const D = G.D, T = G.T, d = G.br[0].d, th = G.br[0].theta;
    const beta = d / D, gamma = D / (2 * T), s = sind(th);
    const P = L.P[0], Mi = L.Mipb[0], Mo = L.Mopb[0];
    const QuAx = P >= 0 ? 30 * beta : Math.min(2.8 + (20 + 0.8 * gamma) * Math.pow(beta, 1.6), 2.8 + 36 * Math.pow(beta, 1.6));
    const QuIpb = (5 + 0.7 * gamma) * Math.pow(beta, 1.2), QuOpb = 2.5 + (4.5 + 0.2 * gamma) * Math.pow(beta, 2.6);
    const Ach = Math.PI / 4 * (D * D - (D - 2 * T) ** 2), Py = Fy * Ach / 1e3, Mp = Fy * (D ** 3 - (D - 2 * T) ** 3) / 6 / 1e6;
    const Mc = Math.hypot(L.Mcipb, L.Mcopb), A = Math.sqrt((FS * L.Pc / Py) ** 2 + (FS * Mc / Mp) ** 2);
    const qf = (C1, C2, C3) => 1 + C1 * (FS * L.Pc / Py) - C2 * (FS * L.Mcipb / Mp) - C3 * A * A;
    const QfAx = qf(0.3, 0, 0.8), QfM = qf(0.2, 0, 0.4);
    const base = Fy * T * T / (FS * s);
    const Pa = QuAx * QfAx * base / 1e3, MaIpb = QuIpb * QfM * base * d / 1e6, MaOpb = QuOpb * QfM * base * d / 1e6;
    const termAx = Math.abs(P) / Pa, termIpb = (Mi / MaIpb) ** 2, termOpb = Math.abs(Mo) / MaOpb, IR = termAx + termIpb + termOpb;
    const msgs = [];
    if (beta < 0.2 || beta > 1.0) msgs.push(`beta = ${beta.toFixed(2)} outside API 0.2-1.0`);
    if (gamma < 10 || gamma > 50) msgs.push(`gamma = ${gamma.toFixed(1)} outside API 10-50`);
    if (th < 30 || th > 90) msgs.push(`theta = ${th.toFixed(1)} deg outside API 30-90`);
    if (Fy > 500) msgs.push('Fy above 500 MPa (API limit)');
    if (QfAx <= 0 || QfM <= 0) msgs.push('Qf <= 0: chord loads too high for the joint check');
    const br = { IR, frac: [0, 0, 1], Pa, MaIpb, MaOpb, termAx, termIpb, termOpb, QuAx, QuIpb, QuOpb, QfAx, QfM };
    return { IR, br: [br], A, Py, Mp, QfAx, QfM, valid: msgs.length === 0, warnings: msgs };
  }
  const TY_LOC = { saddle: 'saddle', crownheel: 'crown heel', crowntoe: 'crown toe' };
  const TY_PTS = ['0° crown heel', '45°', '90° saddle', '135°', '180° crown toe', '225°', '270° saddle', '315°'];
  function evaluateTY(models, G, In) {
    const b = G.br[0], beta = b.d / G.D, gamma = G.D / (2 * G.T), tau = b.t / G.T, th = b.theta, alpha = 2 * G.L * 1000 / G.D;
    const M = models.TY, x = [beta, Math.log(gamma), tau, th / 90, Math.log(alpha)];
    const U = x.map((v, i) => (v - M.LO[i]) / (M.HI[i] - M.LO[i]));
    const API = efthymiouTY(beta, gamma, tau, th, alpha), R = {}, H = [];
    for (const name of Object.keys(API)) {
      const r = gpEval(models, 'TY', name, U, true), a = API[name];
      const fe = a * Math.exp(r.mu), design = Math.max(1.5, fe);
      R[name] = design;
      const [load, side, loc] = name.split('_');
      H.push({ weld: 'A', wb: 0, side, loc: TY_LOC[loc], src: 0, load, key: name, ref: a, fe, lo95: a * Math.exp(r.mu - 1.96 * r.sd), hi95: a * Math.exp(r.mu + 1.96 * r.sd),
        scf: design, weak: false, cv: null, basis: design > fe ? 'min' : 'mean', thk: side === 'chord' ? G.T : b.t });
    }
    // FE database range (validityCheck.m)
    const warnings = [];
    [[beta, 0.2, 0.9, 'beta'], [gamma, 10, 32, 'gamma'], [tau, 0.2, 0.8, 'tau'], [th, 28, 90, 'theta'], [alpha, 6, 40, 'alpha']].forEach(([v, lo, hi, n]) => {
      if (v < lo - 1e-9 || v > hi + 1e-9) warnings.push(`${n} = ${+v.toPrecision(3)} outside the FE database range ${lo}-${hi}`); });
    if (2 * beta * gamma / tau < 15) warnings.push(`brace d/t = ${(2 * beta * gamma / tau).toFixed(1)} below 15 (outside database)`);
    if (alpha < 2 * beta / sind(th) + 1.5) warnings.push('chord too short for this brace (alpha < 2*beta/sin(theta) + 1.5)');
    const FS = In.FS || 1.6, st = staticTY(G, In.Fy, In.static, FS);
    // 8-point hot-spot superposition (hotspotRanges.m) written as influence coefficients per point
    const c = 1 / Math.SQRT2, Hp = [];
    for (const side of ['chord', 'brace']) {
      const ACh = R[`axial_${side}_crownheel`], ACt = R[`axial_${side}_crowntoe`], AS = R[`axial_${side}_saddle`];
      const MIh = R[`ipb_${side}_crownheel`], MIt = R[`ipb_${side}_crowntoe`], MO = R[`opb_${side}_saddle`];
      const ax = [ACh, (ACh + AS) / 2, AS, (ACt + AS) / 2, ACt, (ACt + AS) / 2, AS, (ACh + AS) / 2];
      const ip = [MIh, c * MIh, 0, c * MIt, MIt, c * MIt, 0, c * MIh];
      const op = [0, c * MO, MO, c * MO, 0, c * MO, MO, c * MO];
      const thk = side === 'chord' ? G.T : b.t;
      TY_PTS.forEach((loc, i) => [['axial', ax[i]], ['ipb', ip[i]], ['opb', op[i]]].forEach(([load, v]) =>
        Hp.push({ weld: 'A', wb: 0, side, loc, src: 0, load, scf: v, thk })));
    }
    const f = In.fatigue, sb = section(b.d, b.t);
    const dS = [[Math.abs(f.dP[0]) * 1e3 / sb.A, Math.abs(f.dMipb[0]) * 1e6 / sb.Z, Math.abs(f.dMopb[0]) * 1e6 / sb.Z]];
    const FL = f.type === 'weibull' ? { type: 'weibull', h: f.h, cyclesPerYear: f.cyclesPerYear } : { type: 'table', bins: f.bins };
    const fat = fatigueJoint(Hp, dS, FL, { life: In.life, SF: In.SF, env: In.env });
    // member stress check, API Eq. 3.3.1-2 (evaluateDesign.m)
    const Es = In.E || 200000, sc = section(G.D, G.T), L = In.static;
    const FbB = allowableBending(b.d, b.t, In.Fy, Es), FbC = allowableBending(G.D, G.T, In.Fy, Es);
    const mBrace = Math.abs(L.P[0]) * 1e3 / sb.A / (0.6 * In.Fy) + Math.hypot(L.Mipb[0], L.Mopb[0]) * 1e6 / sb.Z / FbB;
    const mChord = Math.abs(L.Pc) * 1e3 / sc.A / (0.6 * In.Fy) + Math.hypot(L.Mcipb, L.Mcopb) * 1e6 / sc.Z / FbC;
    const member = { brace: mBrace, chord: mChord, UC: Math.max(mBrace, mChord), FbBrace: FbB, FbChord: FbC };
    const ucs = [st.IR, fat.UC, member.UC], k = ucs.indexOf(Math.max(...ucs));
    const mass = (sc.A + sb.A) * 1e-6 * 7850;
    const P = jointParams(G);
    return { G, P, H, warnings: warnings.concat(st.warnings), static: st, dS, fatigue: fat, member, UC: ucs[k], governs: ['static', 'fatigue', 'member'][k],
      mass, valid: warnings.length === 0 && st.valid };
  }

  function evaluateJoint(models, G, In, opt) {
    if (G.type === 'TY') return evaluateTY(models, G, In);
    const FS = In.FS || 1.6;
    const P = jointParams(G), nb = G.br.length;
    const H = scfJoint(models, G, opt);
    const warnings = H.msgs.slice();
    P.dt.forEach((v, k) => { if (v < 15 || v > 60) warnings.push(`brace ${k + 1} d/t = ${v.toFixed(1)} outside 15-60`); });
    let side, order, gap;
    if (P.type === 'X') { side = [1, -1]; order = [1, 1]; gap = [NaN, NaN]; }
    else if (P.type === 'K' || P.type === 'OK') { side = [1, 1]; order = [1, 2]; gap = [G.g, NaN]; }
    else { side = [1, 1, 1]; order = [1, 2, 3]; gap = [G.g, G.g, NaN]; }
    const J = { D: G.D, T: G.T, Fy: In.Fy, gap, br: G.br.map((b, k) => ({ d: b.d, t: b.t, theta: b.theta, side: side[k], order: order[k], Fy: In.Fy })) };
    const st = jointStrength(J, In.static, FS);
    const f = In.fatigue;
    const dS = G.br.map((b, k) => { const s = section(b.d, b.t); return [Math.abs(f.dP[k]) * 1e3 / s.A, Math.abs(f.dMipb[k]) * 1e6 / s.Z, Math.abs(f.dMopb[k]) * 1e6 / s.Z]; });
    const FL = f.type === 'weibull' ? { type: 'weibull', h: f.h, cyclesPerYear: f.cyclesPerYear } : { type: 'table', bins: f.bins };
    const fat = fatigueJoint(H, dS, FL, { life: In.life, SF: In.SF, env: In.env });
    const UC = Math.max(st.IR, fat.UC);
    const mass = (section(G.D, G.T).A + G.br.reduce((a, b) => a + section(b.d, b.t).A, 0)) * 1e-6 * 7850;
    return { G, P, H, warnings, static: st, dS, fatigue: fat, UC, governs: st.IR >= fat.UC ? 'static' : 'fatigue', mass, valid: warnings.length === 0 };
  }

  // ---------------------------------------------------------------- geometry search
  function mulberry32(a) { return function () { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }

  function buildGeometry(type, R, x) {
    const lerp = (r, u) => r[0] + u * (r[1] - r[0]);
    const ng = R.d.length;
    const G = { type, D: Math.round(lerp(R.D, x[0]) / 10) * 10, T: Math.round(lerp(R.T, x[1])), L: R.L };
    const d = [], t = [];
    for (let j = 0; j < ng; j++) { d.push(Math.round(lerp(R.d[j], x[2 + 2 * j]) / 10) * 10); t.push(Math.round(lerp(R.t[j], x[3 + 2 * j]))); }
    const th = Math.round(lerp(R.theta, x[x.length - 2])), gq = Math.round(lerp(R.g, x[x.length - 1]) / 5) * 5;
    const b = (i, ang) => ({ d: d[i], t: t[i], theta: ang });
    if (type === 'TY') { G.br = [b(0, th)]; G.g = NaN; }
    else if (type === 'X') { G.br = [b(0, th), b(0, th)]; G.g = NaN; }
    else if (type === 'K') { G.br = [b(0, th), b(1, th)]; G.g = gq; }
    else if (type === 'OK') { G.br = [b(0, th), b(1, th)]; G.g = -gq; }
    else { G.br = [b(0, th), b(1, 90), b(0, th)]; G.g = gq; }
    return G;
  }
  function geometryOK(G) {
    for (const b of G.br) if (b.t > G.T || b.d / b.t < 15 || b.d / b.t > 60 || b.d > 0.95 * G.D) return false;
    if (G.type === 'OK') {
      const P = jointParams(G);
      const dT = G.br[P.through].d, dL = G.br[P.lap].d, thL = G.br[P.lap].theta, q = -G.g;
      if (G.br[0].t === G.br[1].t || dL > dT) return false;
      if (q < Math.max(dL / 4, 150) || q > 0.6 * dL / sind(thL)) return false;
    }
    return true;
  }
  function atLimits(G, R) {                              // options sitting on a search-range limit
    const out = []; const near = (v, r, tol) => (v <= r[0] + tol ? 'minimum' : v >= r[1] - tol ? 'maximum' : null);
    const chk = (name, v, r, tol) => { const w = near(v, r, tol); if (w) out.push(`${name} at its ${w} (${v})`); };
    chk('chord D', G.D, R.D, 5); chk('chord T', G.T, R.T, 0.5);
    const grp = G.type === 'KT' ? [0, 1] : (G.type === 'X' || G.type === 'TY' ? [0] : [0, 1]);
    grp.forEach((i, j) => { const nm = grp.length === 1 ? 'brace' : `brace ${j + 1}`; chk(`${nm} d`, G.br[i].d, R.d[j], 5); chk(`${nm} t`, G.br[i].t, R.t[j], 0.5); });
    chk('theta', G.br[0].theta, R.theta, 0.5);
    if (G.type !== 'X' && G.type !== 'TY') chk(G.type === 'OK' ? 'overlap' : 'gap', Math.abs(G.g), R.g, 2.5);
    return out;
  }
  function designSearchJoint(models, type, In, R, onProgress) {
    R = Object.assign({ n: 2000, objective: 'lightest', band: [0.85, 0.95], UCmax: 0.95, nOptions: 6, seed: 1 }, R);
    const rnd = mulberry32(R.seed);
    const nv = 2 + 2 * R.d.length + 2;
    const evalSet = (X) => {
      const E = [];
      for (const x of X) {
        const G = buildGeometry(type, R, x);
        if (!geometryOK(G)) continue;
        let e; try { e = evaluateJoint(models, G, In); } catch (err) { continue; }
        if (!e.valid) continue;
        E.push({ G, UC: e.UC, governs: e.governs, IR: e.static.IR, fatUC: e.fatigue.UC, life: e.fatigue.life, mass: e.mass, x });
      }
      return E;
    };
    const X = [...Array(R.n)].map(() => [...Array(nv)].map(() => rnd()));
    let all = evalSet(X);
    for (let pass = 1; pass <= 2; pass++) {
      for (const b of pick(all, R, 3)) {
        const Xr = [...Array(100)].map(() => b.x.map((v) => Math.min(Math.max(v + (rnd() - 0.5) * 0.2 / pass, 0), 1)));
        all = all.concat(evalSet(Xr));
      }
    }
    const opts = pick(all, R, R.nOptions).map((o) => Object.assign(o, { limits: atLimits(o.G, R) }));
    return { opts, all, sampled: R.n + 600 };
  }

  // async version for the browser: same steps, evaluated in chunks so the page stays responsive
  async function designSearchJointAsync(models, type, In, R, onProgress) {
    R = Object.assign({ n: 2000, objective: 'lightest', band: [0.85, 0.95], UCmax: 0.95, nOptions: 6, seed: 1 }, R);
    const rnd = mulberry32(R.seed);
    const nv = 2 + 2 * R.d.length + 2;
    const total = R.n + 600; let done = 0;
    const tick = () => new Promise((res) => setTimeout(res, 0));
    const evalSet = async (X) => {
      const E = [];
      for (let i = 0; i < X.length; i++) {
        const x = X[i]; const G = buildGeometry(type, R, x); done++;
        if (geometryOK(G)) {
          let e = null; try { e = evaluateJoint(models, G, In); } catch (err) { e = null; }
          if (e && e.valid) E.push({ G, UC: e.UC, governs: e.governs, IR: e.static.IR, fatUC: e.fatigue.UC, life: e.fatigue.life, mass: e.mass, x });
        }
        if (i % 150 === 149) { if (onProgress) onProgress(done / total); await tick(); }
      }
      return E;
    };
    const X = [...Array(R.n)].map(() => [...Array(nv)].map(() => rnd()));
    let all = await evalSet(X);
    for (let pass = 1; pass <= 2; pass++) {
      for (const b of pick(all, R, 3)) {
        const Xr = [...Array(100)].map(() => b.x.map((v) => Math.min(Math.max(v + (rnd() - 0.5) * 0.2 / pass, 0), 1)));
        all = all.concat(await evalSet(Xr));
      }
    }
    if (onProgress) onProgress(1);
    const opts = pick(all, R, R.nOptions).map((o) => Object.assign(o, { limits: atLimits(o.G, R) }));
    return { opts, all, sampled: done };
  }
  function distinct(a, list) {
    return list.every((b) => !(Math.abs(a.G.D - b.G.D) / b.G.D < 0.05 && Math.abs(a.G.T - b.G.T) <= 1 &&
      a.G.br.every((x, i) => Math.abs(x.d - b.G.br[i].d) / b.G.br[i].d < 0.05)));
  }
  function pick(all, R, n) {
    if (!all.length) return [];
    const ok = all.filter((e) => e.UC <= R.UCmax);
    if (!ok.length) return [all.reduce((a, b) => (b.UC < a.UC ? b : a))];
    let pool;
    if (R.objective === 'balanced') pool = ok.slice().sort((a, b) => pen(a) - pen(b));
    else if (R.objective === 'robust') { const lim = 1.25 * Math.min(...ok.map((e) => e.mass)); pool = ok.filter((e) => e.mass <= lim).sort((a, b) => a.UC - b.UC); }
    else if (R.objective === 'band') { let c = ok.filter((e) => e.UC >= R.band[0] && e.UC <= R.band[1]); if (!c.length) c = ok; pool = c.sort((a, b) => a.mass - b.mass); }
    else pool = ok.slice().sort((a, b) => a.mass - b.mass);
    const out = [];
    for (const e of pool) { if (out.length >= n) break; if (distinct(e, out)) out.push(e); }
    return out;
    function pen(e) { return e.mass * (1 + 2 * Math.max(0, e.UC - 0.90) + 2 * Math.max(0, 0.75 - e.UC)); }
  }

  // ---------------------------------------------------------------- model loading (base64 binary arrays)
  function decodeModels(raw) {
    const b64 = (s, T) => {
      const bin = typeof atob === 'function' ? atob(s) : Buffer.from(s, 'base64').toString('binary');
      const buf = new ArrayBuffer(bin.length), u8 = new Uint8Array(buf);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      return new T(buf);
    };
    const out = {};
    for (const J of Object.keys(raw)) {
      const M = raw[J]; const gp = {};
      for (const key of Object.keys(M.gp)) {
        const g = M.gp[key];
        gp[key] = { n: g.n, c: g.c, ls: g.ls, noise: g.noise, ymean: g.ymean, ystd: g.ystd, weak: g.weak, cv: g.cv,
          X: b64(g.X, Float64Array), alpha: b64(g.alpha, Float64Array), L: g.L ? b64(g.L, Float32Array) : null };
      }
      out[J] = { LO: M.LO, HI: M.HI, features: M.features, n_joints: M.n_joints, gp };
    }
    return out;
  }

  const api = { efthymiouTY, jointParams, jointFeatures, gpEval, scfJoint, snCurveWJ, damageWeibull, fatigueJoint,
    classifyBraces, jointStrength, evaluateJoint, designSearchJoint, designSearchJointAsync, buildGeometry, geometryOK, atLimits, decodeModels, gammaP, lnGamma };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.Trishul = api;
})(typeof window !== 'undefined' ? window : this);
