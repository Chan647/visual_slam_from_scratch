/* 15강 시뮬레이터: SLAM 시스템 전체를 한 번에 돌려 보기.
   한 바퀴 도는 복도(24 m × 12 m)를 달리며 오도메트리 드리프트가 쌓이고,
   단안·스테레오·단안+관성 모드에 따라 스케일이 어떻게 달라지는지,
   루프 클로저가 드리프트를 어떻게 펴 주는지, SE(3)와 Sim(3) 정렬이 ATE를 어떻게 바꾸는지 봄 */
{
  const s = document.getElementById("svg15");
  const { store } = window.SLAM;
  const ids = ["dr15", "sd15", "th15"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const btn = { mode: document.getElementById("mode15"), loop: document.getElementById("loop15"), sim: document.getElementById("sim15") };
  const MODES = ["단안", "스테레오", "단안+관성"];
  const def = { dr15: 0.6, sd15: 0.6, th15: 0.9, mode: 0, loop: false, sim: true };
  const st = { mode: def.mode, loop: def.loop, sim: def.sim };
  const saved = store.get("slam.lab15", null);
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); ["mode", "loop", "sim"].forEach(k => { if (saved[k] !== undefined) st[k] = saved[k]; }); }

  /* 참 경로: 모서리가 둥근 직사각형, 한 바퀴(약 64 m)를 돌고 4 m 더 가서 출발 구간과 겹침 */
  const WX = 24, WY = 12, RC = 3, SX = WX - 2 * RC, SY = WY - 2 * RC, ARC = Math.PI * RC / 2;
  const LEN = 2 * SX + 2 * SY + 4 * ARC, EXTRA = 4, STEP = 0.1;
  const segs = [["l", SX, 0], ["a", ARC, 0], ["l", SY, Math.PI / 2], ["a", ARC, Math.PI / 2], ["l", SX, Math.PI], ["a", ARC, Math.PI], ["l", SY, -Math.PI / 2], ["a", ARC, -Math.PI / 2]];
  const truthAt = u => {
    u = ((u % LEN) + LEN) % LEN;
    let x = RC, y = 0;
    for (const [k, l, h] of segs) {
      if (u <= l) {
        if (k === "l") return [x + u * Math.cos(h), y + u * Math.sin(h), h];
        const a = u / RC, cx = x - RC * Math.sin(h), cy = y + RC * Math.cos(h);
        return [cx + RC * Math.sin(h + a), cy - RC * Math.cos(h + a), h + a];
      }
      if (k === "l") { x += l * Math.cos(h); y += l * Math.sin(h); }
      else { const cx = x - RC * Math.sin(h), cy = y + RC * Math.cos(h), b = h + Math.PI / 2; x = cx + RC * Math.sin(b); y = cy - RC * Math.cos(b); }
      u -= l;
    }
    return [x, y, 0];
  };
  const N = Math.round((LEN + EXTRA) / STEP), J = Math.round(EXTRA / STEP);
  const TR = [...Array(N + 1)].map((_, k) => truthAt(k * STEP));
  let seed = 1515;
  const uni = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
  const gauss = () => Math.sqrt(-2 * Math.log(uni() + 1e-12)) * Math.cos(2 * Math.PI * uni());
  const NZ = [...Array(N)].map(() => [gauss(), gauss()]);

  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  const simulate = (drDeg, sdPct, th, mode) => {
    const kfGap = 6 * (1 - th) + 0.1;                       /* 기준 키프레임 대비 추적 비율이 th 아래로 떨어지는 거리 */
    const mult = 0.8 + 0.25 * kfGap;                        /* 키프레임이 성기면 로컬 BA가 묶어 주는 관측이 줄어 드리프트가 커짐 */
    const hd = drDeg * Math.PI / 180 * mult * (mode === 1 ? 0.6 : mode === 2 ? 0.45 : 1);
    const sd = sdPct / 100 * mult * (mode === 0 ? 1 : mode === 2 ? 0.08 : 0);
    let sc = mode === 0 ? 0.47 : 1, ps = TR[0][2], p = [0, 0];
    const est = [p.slice()], head = [ps], scl = [sc], kf = [0];
    let lastKf = 0;
    for (let k = 0; k < N; k++) {
      const d = STEP, dpsi = wrap(TR[k + 1][2] - TR[k][2]);
      ps += dpsi + hd * Math.sqrt(d) * NZ[k][0];
      sc *= Math.exp(sd * (Math.sqrt(d) * NZ[k][1] - 0.25 * d));     /* 단안 스케일은 한쪽으로 꾸준히 흐르는 경향이 있음 */
      p = [p[0] + sc * d * Math.cos(ps), p[1] + sc * d * Math.sin(ps)];
      est.push(p.slice()); head.push(ps); scl.push(sc);
      if ((k + 1 - lastKf) * STEP >= kfGap) { kf.push(k + 1); lastKf = k + 1; }
    }
    if (kf[kf.length - 1] !== N) kf.push(N);
    return { est, head, scl, kf, kfGap };
  };
  /* 루프 보정: 끝 키프레임이 출발 구간 J번째 위치와 같은 곳임을 알아냈다고 보고, 어긋난 방향과 스케일을
     경로를 따라 조금씩 나눠 각 구간의 이동에 되돌려 주고, 남은 위치 어긋남도 고르게 나눔.
     포즈 그래프 최적화(12강)가 하는 일을 아주 단순하게 흉내 낸 것 */
  const closeLoop = (R, useScale) => {
    const e = R.est, n = N, f = 1 - J / n;
    const th = wrap(R.head[J] - R.head[n]) / f, ls = useScale ? Math.log(R.scl[J] / R.scl[n]) / f : 0;
    const c = [e[0].slice()];
    for (let k = 0; k < n; k++) {
      const a = (k + 0.5) / n, ca = Math.cos(a * th), sa = Math.sin(a * th), m = Math.exp(a * ls);
      const dx = e[k + 1][0] - e[k][0], dy = e[k + 1][1] - e[k][1];
      c.push([c[k][0] + m * (ca * dx - sa * dy), c[k][1] + m * (sa * dx + ca * dy)]);
    }
    const r = [(c[J][0] - c[n][0]) / f, (c[J][1] - c[n][1]) / f];
    return c.map((q, i) => [q[0] + i / n * r[0], q[1] + i / n * r[1]]);
  };
  /* 2차원 Umeyama 정렬 (13강 Sim(3) 닫힌 해의 평면판) */
  const align = (A, B, withScale) => {
    const n = A.length; let ma = [0, 0], mb = [0, 0];
    A.forEach((a, i) => { ma[0] += a[0] / n; ma[1] += a[1] / n; mb[0] += B[i][0] / n; mb[1] += B[i][1] / n; });
    let sxx = 0, sxy = 0, va = 0;
    A.forEach((a, i) => {
      const ax = a[0] - ma[0], ay = a[1] - ma[1], bx = B[i][0] - mb[0], by = B[i][1] - mb[1];
      sxx += ax * bx + ay * by; sxy += ax * by - ay * bx; va += ax * ax + ay * ay;
    });
    const th = Math.atan2(sxy, sxx), sc = withScale ? Math.hypot(sxx, sxy) / va : 1, c = Math.cos(th), sn = Math.sin(th);
    const out = A.map(a => { const x = a[0] - ma[0], y = a[1] - ma[1]; return [mb[0] + sc * (c * x - sn * y), mb[1] + sc * (sn * x + c * y)]; });
    const ate = Math.sqrt(out.reduce((acc, o, i) => acc + (o[0] - B[i][0]) ** 2 + (o[1] - B[i][1]) ** 2, 0) / n);
    return { out, ate, sc, th };
  };

  const draw = () => {
    const dr = parseFloat(el.dr15.value), sd = parseFloat(el.sd15.value), th = parseFloat(el.th15.value);
    store.set("slam.lab15", { dr15: dr, sd15: sd, th15: th, mode: st.mode, loop: st.loop, sim: st.sim });
    document.getElementById("dr15o").textContent = dr.toFixed(1) + " °/√m";
    document.getElementById("sd15o").textContent = sd.toFixed(1) + " %/√m";
    document.getElementById("th15o").textContent = th.toFixed(2);
    btn.mode.textContent = "모드: " + MODES[st.mode];
    const lab = (b, on, a, c) => { b.setAttribute("aria-pressed", on ? "true" : "false"); b.textContent = on ? a : c; };
    lab(btn.loop, st.loop, "루프 클로저 켬", "루프 클로저 끔");
    lab(btn.sim, st.sim, "평가 정렬: Sim(3)", "평가 정렬: SE(3)");
    seed = 1515;
    const R = simulate(dr, sd, th, st.mode);
    const useScale = st.mode === 0;                          /* 단안이면 루프 보정도 Sim(3) */
    const E = st.loop ? closeLoop(R, useScale) : R.est;
    const B = TR.map(q => [q[0], q[1]]);
    const A = align(E, B, st.sim);
    const endGap = Math.hypot(R.est[N][0] - R.est[J][0], R.est[N][1] - R.est[J][1]);
    const scaleDrift = (R.scl[N] / R.scl[0] - 1) * 100;
    const fmt = x => x < 1 ? (x * 100).toFixed(1) + " cm" : x.toFixed(2) + " m";
    document.getElementById("res15").innerHTML = `ATE ${fmt(A.ate)} <i>· 키프레임 ${R.kf.length}개</i>`;
    document.getElementById("mats15").innerHTML =
      `<div class="mat"><em>지도 (${MODES[st.mode]})</em>키프레임 간격 약 ${R.kfGap.toFixed(1)} m, ${R.kf.length}개\n처음 지도 스케일 ${st.mode === 0 ? "0.47 (단안이라 임의)" : "1.00 (실제 크기)"}\n끝까지 스케일 드리프트 ${scaleDrift >= 0 ? "+" : ""}${scaleDrift.toFixed(1)}%</div>` +
      `<div class="mat"><em>루프</em>보정 전 끝과 출발 구간의 어긋남 ${fmt(endGap)} (지도 단위)\n${st.loop ? `보정: ${useScale ? "Sim(3)" : "SE(3)"} 변환을 경로 따라 나눔` : "보정 안 함"}</div>` +
      `<div class="mat"><em>평가</em>${st.sim ? "Sim(3)" : "SE(3)"} 정렬 뒤 ATE ${fmt(A.ate)}\n정렬이 찾은 스케일 ${A.sc.toFixed(3)}배, 회전 ${(A.th * 180 / Math.PI).toFixed(1)}°</div>`;

    const Wd = s.clientWidth, H = s.clientHeight;
    let x0 = -1, x1 = WX + 1, y0 = -1, y1 = WY + 1;
    A.out.forEach(q => { x0 = Math.min(x0, q[0]); x1 = Math.max(x1, q[0]); y0 = Math.min(y0, q[1]); y1 = Math.max(y1, q[1]); });
    const lim = 60; x0 = Math.max(x0, -lim); x1 = Math.min(x1, lim); y0 = Math.max(y0, -lim); y1 = Math.min(y1, lim);
    const sc = Math.min((Wd - 30) / (x1 - x0), (H - 46) / (y1 - y0));
    const cx = Wd / 2 - sc * (x0 + x1) / 2, cy = 12 + (H - 40) / 2 + sc * (y0 + y1) / 2;
    const cl = v => Math.max(-lim, Math.min(lim, v));
    const X = q => (cx + sc * cl(q[0])).toFixed(1), Y = q => (cy - sc * cl(q[1])).toFixed(1);
    const path = (a, step = 3) => a.filter((_, i) => i % step === 0 || i === a.length - 1).map((q, i) => (i ? "L" : "M") + X(q) + " " + Y(q)).join("");
    let g = `<path d="${path(B)}" fill="none" stroke="var(--line)" stroke-width="6" stroke-linecap="round"/>`;
    g += `<path d="${path(A.out)}" fill="none" stroke="var(--xr)" stroke-width="2"/>`;
    R.kf.forEach(i => (g += `<circle cx="${X(A.out[i])}" cy="${Y(A.out[i])}" r="2.6" fill="var(--blue)"/>`));
    if (st.loop) g += `<line x1="${X(A.out[J])}" y1="${Y(A.out[J])}" x2="${X(A.out[N])}" y2="${Y(A.out[N])}" stroke="var(--yel)" stroke-width="3"/>`;
    g += `<circle cx="${X(B[0])}" cy="${Y(B[0])}" r="4" fill="var(--ink)"/><circle cx="${X(A.out[N])}" cy="${Y(A.out[N])}" r="4" fill="var(--xr)"/>`;
    g += `<text x="10" y="${H - 8}" fill="var(--mute)" style="font-size:12px">회색: 참 경로 · 빨강: 정렬한 추정 경로 · 파란 점: 키프레임${st.loop ? " · 노랑: 루프 연결" : ""}</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  btn.mode.addEventListener("click", () => { st.mode = (st.mode + 1) % 3; draw(); });
  btn.loop.addEventListener("click", () => { st.loop = !st.loop; draw(); });
  btn.sim.addEventListener("click", () => { st.sim = !st.sim; draw(); });
  document.getElementById("reset15").addEventListener("click", () => { ids.forEach(i => (el[i].value = def[i])); st.mode = def.mode; st.loop = def.loop; st.sim = def.sim; draw(); });
  const roLab15 = new ResizeObserver(draw);
  roLab15.observe(s);
  draw();
}
