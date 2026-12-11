/* 3강 시뮬레이터: se(2)의 ξ = (ρx, ρy, θ)를 지수 사상으로 SE(2)에 보냄.
   원점에서 exp(sξ), 왼쪽 섭동 exp(sξ)·T0, 오른쪽 섭동 T0·exp(sξ)의 경로를 s = 0 → 1로 그림 */
{
  const s = document.getElementById("svg3");
  const { store } = window.SLAM;
  const ids = ["rx", "ry", "th"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { rx: 1.5, ry: 0, th: 90, mode: "o" };
  const saved = store.get("slam.lab3", null);
  let mode = def.mode;
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); if (saved.mode) mode = saved.mode; }
  const D = Math.PI / 180;
  const z0 = v => (Math.abs(v) < 0.0005 ? 0 : v);
  const f3 = v => z0(v).toFixed(3);
  const f2 = v => z0(v).toFixed(2);
  const wrapDeg = a => { a = ((a + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };

  /* SE(2)는 [c −s x; s c y; 0 0 1]를 (x, y, θ)로 들고 다님 */
  const T0 = { x: 1.6, y: 0.6, t: 30 * D };
  const J = th => {
    if (Math.abs(th) < 1e-6) return [[1 - th * th / 6, -th / 2], [th / 2, 1 - th * th / 6]];
    const a = Math.sin(th) / th, b = (1 - Math.cos(th)) / th;
    return [[a, -b], [b, a]];
  };
  const exp = (rx, ry, th) => { const j = J(th); return { x: j[0][0] * rx + j[0][1] * ry, y: j[1][0] * rx + j[1][1] * ry, t: th }; };
  const comp = (A, B) => ({ x: A.x + Math.cos(A.t) * B.x - Math.sin(A.t) * B.y, y: A.y + Math.sin(A.t) * B.x + Math.cos(A.t) * B.y, t: A.t + B.t });
  const ident = { x: 0, y: 0, t: 0 };
  const poseAt = (v, k) => {
    const E = exp(k * v.rx, k * v.ry, k * v.th * D);
    return mode === "l" ? comp(E, T0) : mode === "r" ? comp(T0, E) : E;
  };

  const mat = (sub, rows) => `<div class="mat"><em>${sub}</em>${rows.join("\n")}</div>`;
  const row = r => "[ " + r.map(x => f3(x).padStart(6)).join(" ") + " ]";
  const poseMat = P => [[Math.cos(P.t), -Math.sin(P.t), P.x], [Math.sin(P.t), Math.cos(P.t), P.y], [0, 0, 1]];

  const arrow = (x1, y1, x2, y2, col, w, dash) => {
    const a = Math.atan2(y2 - y1, x2 - x1), h = 9;
    return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${col}" stroke-width="${w}" stroke-linecap="round"${dash ? ' stroke-dasharray="5 5"' : ""}/>` +
      `<path d="M${x2} ${y2} L${x2 - h * Math.cos(a - 0.42)} ${y2 - h * Math.sin(a - 0.42)} L${x2 - h * Math.cos(a + 0.42)} ${y2 - h * Math.sin(a + 0.42)}Z" fill="${col}"/>`;
  };

  const btns = { o: document.getElementById("m0"), l: document.getElementById("mL"), r: document.getElementById("mR") };
  const msgs = {
    o: "원점의 로봇에 exp(ξ^)를 적용함. 일정한 속도로 움직였을 때의 궤적이 그려짐.",
    l: "왼쪽 섭동 exp(ξ^)·T₀: ξ를 월드 좌표로 읽음. θ를 주면 로봇이 월드 원점을 중심으로 휘둘려 돎.",
    r: "오른쪽 섭동 T₀·exp(ξ^): ξ를 로봇 몸체 좌표로 읽음. 로봇이 제 앞 방향 기준으로 움직임."
  };

  const draw = () => {
    const v = {}; ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab3", { ...v, mode });
    document.getElementById("rxo").textContent = v.rx.toFixed(2);
    document.getElementById("ryo").textContent = v.ry.toFixed(2);
    document.getElementById("tho").textContent = v.th + "°";
    Object.entries(btns).forEach(([k, b]) => b.setAttribute("aria-pressed", k === mode ? "true" : "false"));
    document.getElementById("modeMsg").textContent = msgs[mode];

    const th = v.th * D, j = J(th), E = exp(v.rx, v.ry, th), P = poseAt(v, 1);
    document.getElementById("tout").innerHTML = `<i>x ${f2(P.x)}, y ${f2(P.y)}, θ ${wrapDeg(Math.round(P.t / D))}°</i>`;

    const hatRows = [[0, -th, v.rx], [th, 0, v.ry], [0, 0, 0]].map(row);
    let fourth;
    if (mode === "o") {
      const gap = Math.hypot(E.x - v.rx, E.y - v.ry);
      fourth = mat("ρ를 그대로 이동으로 쓰면", [`[R(θ), ρ]의 위치 (${f2(v.rx)}, ${f2(v.ry)})`, `exp의 위치    (${f2(E.x)}, ${f2(E.y)})`, `두 위치의 거리 ${f2(gap)}`, Math.abs(th) < 1e-6 ? "θ = 0이면 J = I라서 둘이 같음" : "θ ≠ 0이면 J ≠ I라서 둘이 다름"]);
    } else {
      fourth = mat(mode === "l" ? "왼쪽 섭동 exp(ξ^)·T₀" : "오른쪽 섭동 T₀·exp(ξ^)", [`T₀ = (${f2(T0.x)}, ${f2(T0.y)}, 30°)`, mode === "l" ? "ξ를 월드 좌표로 읽음" : "ξ를 몸체 좌표로 읽음", `결과 (${f2(P.x)}, ${f2(P.y)}, ${wrapDeg(Math.round(P.t / D))}°)`]);
    }
    document.getElementById("mats3").innerHTML =
      mat("ξ^ ∈ se(2)  (θ는 rad)", hatRows) +
      mat("J(θ)와 t = Jρ", [row(j[0]), row(j[1]), `t = (${f3(E.x)}, ${f3(E.y)})`]) +
      mat(mode === "o" ? "T = exp(ξ^) ∈ SE(2)" : "최종 T", poseMat(P).map(row)) +
      fourth;

    /* 경로 표본 */
    const N = 80, path = [];
    for (let i = 0; i <= N; i++) path.push(poseAt(v, i / N));
    const start = path[0];
    const naive = mode === "o" ? { x: v.rx, y: v.ry, t: th } : null;

    /* 화면 맞춤: 원점, 경로, 비교점이 모두 들어오게 */
    const pts = [[0, 0], [1, 0], [0, 1], ...path.map(p => [p.x, p.y])];
    if (naive) pts.push([naive.x, naive.y]);
    if (mode !== "o") pts.push([T0.x, T0.y]);
    let x0 = Math.min(...pts.map(p => p[0])), x1 = Math.max(...pts.map(p => p[0]));
    let y0 = Math.min(...pts.map(p => p[1])), y1 = Math.max(...pts.map(p => p[1]));
    const span = Math.max(x1 - x0, y1 - y0, 3) + 1.4, cxw = (x0 + x1) / 2, cyw = (y0 + y1) / 2;
    const W = s.clientWidth, H = s.clientHeight, k = Math.min(W, H) / span;
    const X = p => W / 2 + k * (p[0] - cxw), Y = p => H / 2 - k * (p[1] - cyw);
    let g = "";

    /* 1 m 격자 */
    const gx0 = Math.floor(cxw - W / k / 2), gx1 = Math.ceil(cxw + W / k / 2);
    const gy0 = Math.floor(cyw - H / k / 2), gy1 = Math.ceil(cyw + H / k / 2);
    for (let i = gx0; i <= gx1; i++) g += `<line x1="${X([i, 0])}" y1="0" x2="${X([i, 0])}" y2="${H}" stroke="var(--line)"/>`;
    for (let i = gy0; i <= gy1; i++) g += `<line x1="0" y1="${Y([0, i])}" x2="${W}" y2="${Y([0, i])}" stroke="var(--line)"/>`;
    /* 월드 축 */
    const o = [X([0, 0]), Y([0, 0])];
    g += arrow(o[0], o[1], X([1, 0]), Y([1, 0]), "var(--mute)", 1.5, true) + `<text x="${X([1, 0]) + 6}" y="${Y([1, 0]) + 16}" fill="var(--mute)">x_w</text>`;
    g += arrow(o[0], o[1], X([0, 1]), Y([0, 1]), "var(--mute)", 1.5, true) + `<text x="${X([0, 1]) + 6}" y="${Y([0, 1]) - 4}" fill="var(--mute)">y_w</text>`;

    const frame = (p, len, w, faint) => {
      const a = [X([p.x, p.y]), Y([p.x, p.y])];
      const ex = [X([p.x + len * Math.cos(p.t), p.y + len * Math.sin(p.t)]), Y([p.x + len * Math.cos(p.t), p.y + len * Math.sin(p.t)])];
      const ey = [X([p.x - len * Math.sin(p.t), p.y + len * Math.cos(p.t)]), Y([p.x - len * Math.sin(p.t), p.y + len * Math.cos(p.t)])];
      const op = faint ? ' opacity="0.35"' : "";
      return `<g${op}>` + arrow(a[0], a[1], ex[0], ex[1], "var(--xr)", w) + arrow(a[0], a[1], ey[0], ey[1], "var(--yg)", w) +
        `<circle cx="${a[0]}" cy="${a[1]}" r="${faint ? 3 : 5}" fill="var(--ink)"/></g>`;
    };

    /* 비교: ρ를 그대로 이동으로 쓴 자세 */
    if (naive) {
      g += `<g opacity="0.55">` + frame(naive, 0.45, 2) + `</g>`;
      g += `<text x="${X([naive.x, naive.y]) + 10}" y="${Y([naive.x, naive.y]) + 18}" fill="var(--mute)">[R(θ), ρ]</text>`;
    }
    /* 경로 */
    g += `<path d="M${path.map(p => X([p.x, p.y]) + " " + Y([p.x, p.y])).join(" L")}" fill="none" stroke="#c9a800" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/>`;
    [0.25, 0.5, 0.75].forEach(f => (g += frame(path[Math.round(f * N)], 0.32, 2, true)));
    g += frame(start, 0.45, 2.5) + `<text x="${X([start.x, start.y]) - 10}" y="${Y([start.x, start.y]) + 22}" text-anchor="end">${mode === "o" ? "I" : "T₀"}</text>`;
    const end = path[N];
    g += frame(end, 0.6, 3.5) + `<text x="${X([end.x, end.y]) + 10}" y="${Y([end.x, end.y]) - 10}" style="font-weight:700">T</text>`;
    g += `<text x="12" y="22" fill="var(--mute)">격자 1칸 = 1 m · 노란 선: s = 0 → 1</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  Object.entries(btns).forEach(([k, b]) => b.addEventListener("click", () => { mode = k; draw(); }));
  const set = o2 => { ids.forEach(i => (el[i].value = o2[i])); if (o2.mode) mode = o2.mode; draw(); };
  document.getElementById("reset3").addEventListener("click", () => set(def));
  document.getElementById("ex3").addEventListener("click", () => set({ rx: 1.57, ry: 0, th: 90, mode: "o" }));
  document.getElementById("st3").addEventListener("click", () => set({ rx: 2, ry: 0, th: 0 }));
  const roLab3 = new ResizeObserver(draw);
  roLab3.observe(s);
  draw();
}
