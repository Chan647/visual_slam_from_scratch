/* 5강 시뮬레이터: 비컨 3개까지의 거리로 2D 위치를 추정하는 비선형 최소제곱.
   같은 출발점에서 경사하강(GD), 가우스-뉴턴(GN), 레벤버그-마쿼트(LM)의 경로를 비용 지형 위에 그림 */
{
  const s = document.getElementById("svg5");
  const { store } = window.SLAM;
  const ids = ["sx", "sy", "it", "lam"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { sx: -3.2, sy: 2.6, it: 8, lam: 0 };
  const saved = store.get("slam.lab5", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });

  const B = [[-3, -0.6], [0.2, -0.2], [3, -0.6]];  /* 거의 한 줄로 놓인 비컨: 아래쪽에 거울 같은 지역 최솟값이 생김 */
  const truth = [0.6, 1.4];
  const noise = [0.02, -0.03, 0.01];
  const Dm = B.map((b, i) => Math.hypot(truth[0] - b[0], truth[1] - b[1]) + noise[i]);

  /* 잔차 r_i = |p − b_i| − d_i, 야코비안 행 = 단위벡터 (p − b_i)/|p − b_i| */
  const lin = p => {
    const r = [], J = [];
    B.forEach((b, i) => { const dx = p[0] - b[0], dy = p[1] - b[1], n = Math.max(Math.hypot(dx, dy), 1e-9); r.push(n - Dm[i]); J.push([dx / n, dy / n]); });
    return { r, J };
  };
  const cost = p => 0.5 * lin(p).r.reduce((a, v) => a + v * v, 0);
  const normal = p => {
    const { r, J } = lin(p);
    let h00 = 0, h01 = 0, h11 = 0, g0 = 0, g1 = 0;
    J.forEach((j, i) => { h00 += j[0] * j[0]; h01 += j[0] * j[1]; h11 += j[1] * j[1]; g0 += j[0] * r[i]; g1 += j[1] * r[i]; });
    return { H: [[h00, h01], [h01, h11]], g: [g0, g1] };
  };
  const solve2 = (H, g, lam) => {
    const a = H[0][0] + lam, b = H[0][1], d = H[1][1] + lam, det = a * d - b * b;
    if (Math.abs(det) < 1e-12) return [0, 0];
    return [-(d * g[0] - b * g[1]) / det, -(-b * g[0] + a * g[1]) / det];
  };

  const run = (start, n, method, lam0) => {
    let p = start.slice(), lam = lam0 > 0 ? lam0 : 1e-3;
    const path = [p.slice()];
    for (let k = 0; k < n; k++) {
      const { H, g } = normal(p);
      if (method === "gd") { p = [p[0] - 0.15 * g[0], p[1] - 0.15 * g[1]]; }
      else if (method === "gn") { const d = solve2(H, g, 1e-9); p = [p[0] + d[0], p[1] + d[1]]; }
      else {
        const c0 = cost(p);
        for (let tries = 0; tries < 20; tries++) {
          const d = solve2(H, g, lam), q = [p[0] + d[0], p[1] + d[1]];
          if (cost(q) < c0) { p = q; lam = Math.max(lam / 3, 1e-7); break; }
          lam *= 2;
        }
      }
      if (!isFinite(p[0]) || !isFinite(p[1]) || Math.abs(p[0]) > 50 || Math.abs(p[1]) > 50) break;
      path.push(p.slice());
    }
    return path;
  };

  const f2 = v => (Math.abs(v) < 0.005 ? 0 : v).toFixed(2);
  const heat = { key: "", svg: "" };
  const draw = () => {
    const v = {}; ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab5", v);
    const lam0 = v.lam === 0 ? 0 : Math.pow(10, v.lam);
    document.getElementById("sxo").textContent = v.sx.toFixed(1);
    document.getElementById("syo").textContent = v.sy.toFixed(1);
    document.getElementById("ito").textContent = v.it + "회";
    document.getElementById("lamo").textContent = lam0 === 0 ? "0.001" : lam0.toExponential(0);

    const start = [v.sx, v.sy];
    const paths = { gd: run(start, v.it, "gd"), gn: run(start, v.it, "gn"), lm: run(start, v.it, "lm", lam0) };
    const end = k => paths[k][paths[k].length - 1];
    const err = k => Math.hypot(end(k)[0] - truth[0], end(k)[1] - truth[1]);
    document.getElementById("cout").innerHTML = `<i>GN ${cost(end("gn")).toExponential(1)}</i> <i>LM ${cost(end("lm")).toExponential(1)}</i>`;
    const rows = [["경사하강 GD", "gd"], ["가우스-뉴턴 GN", "gn"], ["레벤버그-마쿼트 LM", "lm"]];
    document.getElementById("mats5").innerHTML = rows.map(([name, k]) =>
      `<div class="mat"><em>${name}</em>최종 위치 (${f2(end(k)[0])}, ${f2(end(k)[1])})\n비용 F = ${cost(end(k)).toExponential(2)}\n참값까지 ${f2(err(k))} m\n반복 ${paths[k].length - 1}회</div>`).join("") +
      `<div class="mat"><em>문제</em>비컨 3개, 측정 거리\nd = (${Dm.map(d => d.toFixed(2)).join(", ")}) m\n참 위치 (${truth[0]}, ${truth[1]})</div>`;

    const W = s.clientWidth, H = s.clientHeight, span = 9.6, k = Math.min(W, H) / span;
    const cx = 0, cy = 0.2;
    const X = x => W / 2 + k * (x - cx), Y = y => H / 2 - k * (y - cy);
    /* 비용 지형: 셀마다 log(1 + F)로 진하기. 출발점과 무관하니 크기가 바뀔 때만 다시 그림 */
    if (heat.key !== W + "x" + H) {
      const cell = 14, nx = Math.ceil(W / cell), ny = Math.ceil(H / cell);
      let h = "";
      for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
        const px = cx + ((i + 0.5) * cell - W / 2) / k, py = cy - ((j + 0.5) * cell - H / 2) / k;
        const c = Math.min(Math.log(1 + cost([px, py])) / Math.log(1 + 40), 1) * 0.55;
        if (c > 0.02) h += `<rect x="${i * cell}" y="${j * cell}" width="${cell + 0.5}" height="${cell + 0.5}" opacity="${c.toFixed(2)}"/>`;
      }
      heat.key = W + "x" + H; heat.svg = `<g fill="var(--blue)">${h}</g>`;
    }
    let g = heat.svg;
    /* 측정 원과 비컨 */
    B.forEach((b, i) => {
      g += `<circle cx="${X(b[0])}" cy="${Y(b[1])}" r="${k * Dm[i]}" fill="none" stroke="var(--ink)" stroke-dasharray="3 5" opacity="0.6"/>`;
      g += `<rect x="${X(b[0]) - 7}" y="${Y(b[1]) - 7}" width="14" height="14" fill="var(--ink)"/><text x="${X(b[0]) + 11}" y="${Y(b[1]) + 4}">B${i + 1}</text>`;
    });
    g += `<circle cx="${X(truth[0])}" cy="${Y(truth[1])}" r="7" fill="none" stroke="var(--yg)" stroke-width="3"/>`;
    const line = (p, col, w, dash) => `<polyline points="${p.map(q => X(q[0]) + "," + Y(q[1])).join(" ")}" fill="none" stroke="${col}" stroke-width="${w}" stroke-linejoin="round"${dash ? ' stroke-dasharray="6 4"' : ""}/>` +
      p.map(q => `<circle cx="${X(q[0])}" cy="${Y(q[1])}" r="3.5" fill="${col}"/>`).join("");
    g += line(paths.gd, "var(--mute)", 2, true) + line(paths.gn, "var(--xr)", 2.5) + line(paths.lm, "#c9a800", 3.5);
    g += `<circle cx="${X(start[0])}" cy="${Y(start[1])}" r="7" fill="var(--bg)" stroke="var(--ink)" stroke-width="2.5"/><text x="${X(start[0]) + 10}" y="${Y(start[1]) - 10}" style="font-weight:700">출발</text>`;
    g += `<text x="12" y="22" fill="var(--mute)">진할수록 비용이 큼 · 회색 GD · 빨강 GN · 노랑 LM · 초록 원 참값</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => (el[i].value = o[i])); draw(); };
  document.getElementById("reset5").addEventListener("click", () => set(def));
  document.getElementById("easy5").addEventListener("click", () => set({ sx: 2.4, sy: 0.6, it: 6, lam: 0 }));
  document.getElementById("hard5").addEventListener("click", () => set({ sx: 1.6, sy: -0.6, it: 12, lam: 0 }));
  document.getElementById("one5").addEventListener("click", () => set({ sx: parseFloat(el.sx.value), sy: parseFloat(el.sy.value), it: 1, lam: parseFloat(el.lam.value) }));
  const roLab5 = new ResizeObserver(draw);
  roLab5.observe(s);
  draw();
}
