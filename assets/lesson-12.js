/* 12강 시뮬레이터: 2D 포즈 그래프 최적화.
   로봇이 둥근 사각형 길을 한 바퀴 돌고(pose 48개), 오도메트리만 이어 붙이면 끝이 어긋남.
   마지막 pose와 첫 pose 사이의 루프 엣지를 넣고 가우스-뉴턴으로 최적화함.
   잘못된 루프 엣지와 코시 커널로 강건성도 시험함 */
{
  const s = document.getElementById("svg12");
  const { store } = window.SLAM;
  const ids = ["noise12", "w12"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const btn = { loop: document.getElementById("loop12"), bad: document.getElementById("bad12"), rob: document.getElementById("rob12") };
  const def = { noise12: 1.0, w12: 1, loop: true, bad: false, rob: false };
  const saved = store.get("slam.lab12", null);
  const st = { loop: true, bad: false, rob: false };
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); ["loop", "bad", "rob"].forEach(k => { if (saved[k] !== undefined) st[k] = saved[k]; }); }

  const N = 48, wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  /* 참 궤적: 8 m × 5 m 둥근 사각형 */
  const T = [];
  {
    const path = [];
    for (let i = 0; i < 400; i++) {
      const u = i / 400 * 2 * Math.PI, c = Math.cos(u), sn = Math.sin(u);
      path.push([4 * Math.sign(c) * Math.pow(Math.abs(c), 0.4), 2.5 * Math.sign(sn) * Math.pow(Math.abs(sn), 0.4)]);
    }
    const len = [0]; for (let i = 1; i < path.length; i++) len.push(len[i - 1] + Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]));
    const tot = len[len.length - 1] + Math.hypot(path[0][0] - path[399][0], path[0][1] - path[399][1]);
    let k = 0;
    for (let n = 0; n < N; n++) {
      const d = n / N * tot; while (k < 399 && len[k + 1] < d) k++;
      const p = path[k], q = path[(k + 1) % 400];
      T.push([p[0], p[1], Math.atan2(q[1] - p[1], q[0] - p[0])]);
    }
  }
  const between = (a, b) => { const c = Math.cos(a[2]), sn = Math.sin(a[2]), dx = b[0] - a[0], dy = b[1] - a[1];
    return [c * dx + sn * dy, -sn * dx + c * dy, wrap(b[2] - a[2])]; };
  const compose = (a, z) => { const c = Math.cos(a[2]), sn = Math.sin(a[2]); return [a[0] + c * z[0] - sn * z[1], a[1] + sn * z[0] + c * z[1], wrap(a[2] + z[2])]; };
  /* 고정 시드 정규 난수 */
  let seed = 12345; const uni = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
  const gauss = () => Math.sqrt(-2 * Math.log(uni() + 1e-12)) * Math.cos(2 * Math.PI * uni());
  const G = [...Array(N + 2)].map(() => [gauss(), gauss(), gauss()]);

  const solve = (H, b, n) => {             /* 촐레스키로 H x = b */
    const L = new Float64Array(n * n);
    for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
      let sum = H[i * n + j]; for (let k = 0; k < j; k++) sum -= L[i * n + k] * L[j * n + k];
      L[i * n + j] = i === j ? Math.sqrt(Math.max(sum, 1e-12)) : sum / L[j * n + j];
    }
    const y = new Float64Array(n), x = new Float64Array(n);
    for (let i = 0; i < n; i++) { let sum = b[i]; for (let k = 0; k < i; k++) sum -= L[i * n + k] * y[k]; y[i] = sum / L[i * n + i]; }
    for (let i = n - 1; i >= 0; i--) { let sum = y[i]; for (let k = i + 1; k < n; k++) sum -= L[k * n + i] * x[k]; x[i] = sum / L[i * n + i]; }
    return x;
  };

  const errJac = (xi, xj, z) => {
    const ci = Math.cos(xi[2]), si = Math.sin(xi[2]), cz = Math.cos(z[2]), sz = Math.sin(z[2]);
    const dx = xj[0] - xi[0], dy = xj[1] - xi[1];
    const ax = ci * dx + si * dy, ay = -si * dx + ci * dy;            /* Riᵀ dt */
    const ex = ax - z[0], ey = ay - z[1];
    const e = [cz * ex + sz * ey, -sz * ex + cz * ey, wrap(xj[2] - xi[2] - z[2])];
    const RzRi = [[cz * ci - sz * si, cz * si + sz * ci], [-sz * ci - cz * si, -sz * si + cz * ci]];  /* Rzᵀ Riᵀ */
    const dax = -si * dx + ci * dy, day = -ci * dx - si * dy;          /* d(Riᵀ dt)/dθi */
    const A = [[-RzRi[0][0], -RzRi[0][1], cz * dax + sz * day], [-RzRi[1][0], -RzRi[1][1], -sz * dax + cz * day], [0, 0, -1]];
    const B = [[RzRi[0][0], RzRi[0][1], 0], [RzRi[1][0], RzRi[1][1], 0], [0, 0, 1]];
    return { e, A, B };
  };

  const optimize = (X0, edges, robust) => {
    const X = X0.map(p => p.slice()), n = 3 * N;
    let it = 0;
    for (; it < 20; it++) {
      const H = new Float64Array(n * n), b = new Float64Array(n);
      for (const ed of edges) {
        const { e, A, B } = errJac(X[ed.i], X[ed.j], ed.z);
        const s2 = e[0] * e[0] * ed.w[0] + e[1] * e[1] * ed.w[1] + e[2] * e[2] * ed.w[2];
        const rw = robust ? 1 / (1 + s2 / 7.815) : 1;
        const J = [[A, 3 * ed.i], [B, 3 * ed.j]];
        for (const [P, pi] of J) for (const [Q, qi] of J)
          for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
            let v = 0; for (let k = 0; k < 3; k++) v += P[k][r] * ed.w[k] * Q[k][c];
            H[(pi + r) * n + qi + c] += rw * v;
          }
        for (const [P, pi] of J) for (let r = 0; r < 3; r++) { let v = 0; for (let k = 0; k < 3; k++) v += P[k][r] * ed.w[k] * e[k]; b[pi + r] -= rw * v; }
      }
      for (let r = 0; r < 3; r++) H[r * n + r] += 1e8;                 /* 첫 pose 고정 */
      const dx = solve(H, b, n);
      let mx = 0;
      for (let p = 0; p < N; p++) { X[p][0] += dx[3 * p]; X[p][1] += dx[3 * p + 1]; X[p][2] = wrap(X[p][2] + dx[3 * p + 2]); mx = Math.max(mx, Math.abs(dx[3 * p]), Math.abs(dx[3 * p + 1])); }
      if (mx < 1e-6) { it++; break; }
    }
    return { X, it };
  };
  const chi2 = (X, ed) => { const { e } = errJac(X[ed.i], X[ed.j], ed.z); return e[0] * e[0] * ed.w[0] + e[1] * e[1] * ed.w[1] + e[2] * e[2] * ed.w[2]; };

  const draw = () => {
    const nz = parseFloat(el.noise12.value), wl = parseFloat(el.w12.value);
    store.set("slam.lab12", { noise12: nz, w12: wl, ...st });
    document.getElementById("noise12o").textContent = nz.toFixed(1) + "°";
    document.getElementById("w12o").textContent = "×" + (Math.pow(10, wl) >= 10 ? Math.pow(10, wl).toFixed(0) : Math.pow(10, wl).toFixed(1));
    btn.loop.setAttribute("aria-pressed", st.loop ? "true" : "false");
    btn.bad.setAttribute("aria-pressed", st.bad ? "true" : "false");
    btn.rob.setAttribute("aria-pressed", st.rob ? "true" : "false");

    const st_ = 0.02, sth = nz * Math.PI / 180;
    const wo = [1 / st_ ** 2, 1 / st_ ** 2, 1 / sth ** 2];
    const edges = [];
    for (let i = 0; i < N - 1; i++) {
      const z = between(T[i], T[i + 1]);
      edges.push({ i, j: i + 1, z: [z[0] + st_ * G[i][0], z[1] + st_ * G[i][1], z[2] + sth * G[i][2]], w: wo, kind: "odo" });
    }
    const X0 = [T[0].slice()];
    for (let i = 0; i < N - 1; i++) X0.push(compose(X0[i], edges[i].z));
    const lw = Math.pow(10, wl), sl = [0.05, 0.05, Math.PI / 180];
    const wL = [lw / sl[0] ** 2, lw / sl[1] ** 2, lw / sl[2] ** 2];
    if (st.loop) { const z = between(T[N - 1], T[0]); edges.push({ i: N - 1, j: 0, z: [z[0] + 0.05 * G[N][0], z[1] + 0.05 * G[N][1], z[2] + Math.PI / 180 * G[N][2]], w: wL, kind: "loop" }); }
    if (st.bad) edges.push({ i: 10, j: 30, z: [0, 0, Math.PI], w: wL, kind: "bad" });   /* 서로 먼 두 pose가 "같은 자리"라고 잘못 주장 */
    const { X, it } = optimize(X0, edges, st.rob);
    const ate = P => Math.sqrt(P.reduce((a, p, k) => a + (p[0] - T[k][0]) ** 2 + (p[1] - T[k][1]) ** 2, 0) / N);
    document.getElementById("res12").innerHTML = `${(ate(X0) * 100).toFixed(0)} → ${(ate(X) * 100).toFixed(0)} cm <i>ATE</i>`;
    const c0 = edges.reduce((a, e) => a + chi2(X0, e), 0), c1 = edges.reduce((a, e) => a + chi2(X, e), 0);
    const lines = edges.filter(e => e.kind !== "odo").map(e => `${e.kind === "loop" ? "루프" : "잘못된 루프"} ${e.i}–${e.j}: χ² ${chi2(X, e).toFixed(1)}`).join("\n") || "루프 엣지 없음";
    document.getElementById("mats12").innerHTML =
      `<div class="mat"><em>그래프</em>pose ${N}개, 변수 ${3 * N}개\n오도메트리 엣지 ${N - 1}개\n루프 엣지 ${edges.length - (N - 1)}개</div>` +
      `<div class="mat"><em>가우스-뉴턴</em>전체 χ² ${c0.toFixed(0)} → ${c1.toFixed(1)}\n반복 ${it}번${st.rob ? "\n코시 커널 사용" : ""}</div>` +
      `<div class="mat"><em>최적화 뒤 루프 엣지 오차</em>${lines}\n(자유도 3, 95% 문턱 7.8)</div>`;

    const W = s.clientWidth, H = s.clientHeight;
    const all = [...T, ...X0, ...X];
    let x0 = Math.min(...all.map(p => p[0])), x1 = Math.max(...all.map(p => p[0])), y0 = Math.min(...all.map(p => p[1])), y1 = Math.max(...all.map(p => p[1]));
    const pad = 24, sc = Math.min((W - 2 * pad) / (x1 - x0), (H - 2 * pad - 18) / (y1 - y0));
    const ox = (W - (x1 - x0) * sc) / 2 - x0 * sc, oy = (H - 18 + (y1 - y0) * sc) / 2 + y0 * sc;
    const PX = p => ox + p[0] * sc, PY = p => oy - p[1] * sc;
    const poly = (P, col, dash, wd, close) => `<polyline points="${P.map(p => `${PX(p).toFixed(1)},${PY(p).toFixed(1)}`).join(" ")}${close ? ` ${PX(P[0]).toFixed(1)},${PY(P[0]).toFixed(1)}` : ""}" fill="none" stroke="${col}" stroke-width="${wd}" ${dash ? `stroke-dasharray="${dash}"` : ""}/>`;
    let g = poly(T, "var(--mute)", "2 3", 1.2, true);
    g += poly(X0, "var(--xr)", "5 4", 1.4, false);
    edges.filter(e => e.kind !== "odo").forEach(e => {
      g += `<line x1="${PX(X[e.i])}" y1="${PY(X[e.i])}" x2="${PX(X[e.j])}" y2="${PY(X[e.j])}" stroke="${e.kind === "loop" ? "var(--yel)" : "var(--xr)"}" stroke-width="2.4" stroke-opacity="0.85"/>`;
    });
    g += poly(X, "var(--blue)", "", 2.2, false);
    X.forEach((p, k) => { g += `<circle cx="${PX(p)}" cy="${PY(p)}" r="${k === 0 ? 4.5 : 2.4}" fill="${k === 0 ? "var(--ink)" : "var(--blue)"}"/>`; });
    g += `<text x="${pad}" y="${H - 6}" fill="var(--mute)" style="font-size:12px">회색 점선 참 궤적 · 빨간 점선 오도메트리만 이어 붙인 궤적 · 파랑 최적화 결과 · 노랑 루프 엣지 · 빨강 잘못된 루프 엣지 · 검은 점 고정한 첫 pose</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const tog = k => () => { st[k] = !st[k]; draw(); };
  btn.loop.addEventListener("click", tog("loop"));
  btn.bad.addEventListener("click", tog("bad"));
  btn.rob.addEventListener("click", tog("rob"));
  document.getElementById("reset12").addEventListener("click", () => { ids.forEach(i => (el[i].value = def[i])); Object.assign(st, { loop: def.loop, bad: def.bad, rob: def.rob }); draw(); });
  const roLab12 = new ResizeObserver(draw);
  roLab12.observe(s);
  draw();
}
