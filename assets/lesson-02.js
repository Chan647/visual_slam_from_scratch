/* 2강 시뮬레이터: 오일러각(ZYX) → 회전 행렬, 축-각, 쿼터니언. pitch ±90°에서 짐벌 락 표시 */
{
  const s = document.getElementById("svg2");
  const { store } = window.SLAM;
  const ids = ["roll", "pitch", "yaw"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { roll: 0, pitch: 0, yaw: 0 };
  const saved = store.get("slam.lab2", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });
  const D = Math.PI / 180;
  const z0 = v => (Math.abs(v) < 0.0005 ? 0 : v);
  const f3 = v => z0(v).toFixed(3);
  const f2 = v => z0(v).toFixed(2);
  const wrap = a => { a = ((a + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };

  const mul = (A, B) => A.map((r, i) => B[0].map((_, j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
  const Rx = a => { const c = Math.cos(a), sn = Math.sin(a); return [[1, 0, 0], [0, c, -sn], [0, sn, c]]; };
  const Ry = a => { const c = Math.cos(a), sn = Math.sin(a); return [[c, 0, sn], [0, 1, 0], [-sn, 0, c]]; };
  const Rz = a => { const c = Math.cos(a), sn = Math.sin(a); return [[c, -sn, 0], [sn, c, 0], [0, 0, 1]]; };
  const apply = (R, p) => R.map(r => r[0] * p[0] + r[1] * p[1] + r[2] * p[2]);

  /* 회전 행렬 → 쿼터니언 (셰퍼드 방법: 가장 큰 성분부터 구해 수치적으로 안정) */
  const quat = R => {
    const t = R[0][0] + R[1][1] + R[2][2];
    let w, x, y, z;
    if (t > 0) { const S = Math.sqrt(t + 1) * 2; w = S / 4; x = (R[2][1] - R[1][2]) / S; y = (R[0][2] - R[2][0]) / S; z = (R[1][0] - R[0][1]) / S; }
    else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) { const S = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2; w = (R[2][1] - R[1][2]) / S; x = S / 4; y = (R[0][1] + R[1][0]) / S; z = (R[0][2] + R[2][0]) / S; }
    else if (R[1][1] > R[2][2]) { const S = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2; w = (R[0][2] - R[2][0]) / S; x = (R[0][1] + R[1][0]) / S; y = S / 4; z = (R[1][2] + R[2][1]) / S; }
    else { const S = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2; w = (R[1][0] - R[0][1]) / S; x = (R[0][2] + R[2][0]) / S; y = (R[1][2] + R[2][1]) / S; z = S / 4; }
    if (w < 0) { w = -w; x = -x; y = -y; z = -z; }   // w ≥ 0 쪽을 대표로 고름
    return [w, x, y, z];
  };

  /* 3D → 화면: 눈의 방위각 25°, 고각 22°인 정사영 */
  const az = 25 * D, el2 = 22 * D;
  const U = [-Math.sin(az), Math.cos(az), 0];
  const V = [-Math.sin(el2) * Math.cos(az), -Math.sin(el2) * Math.sin(az), Math.cos(el2)];
  const E = [Math.cos(el2) * Math.cos(az), Math.cos(el2) * Math.sin(az), Math.sin(el2)];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

  const arrow = (x1, y1, x2, y2, col, w, dash) => {
    const a = Math.atan2(y2 - y1, x2 - x1), h = 10;
    return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${col}" stroke-width="${w}" stroke-linecap="round"${dash ? ' stroke-dasharray="5 5"' : ""}/>` +
      `<path d="M${x2} ${y2} L${x2 - h * Math.cos(a - 0.42)} ${y2 - h * Math.sin(a - 0.42)} L${x2 - h * Math.cos(a + 0.42)} ${y2 - h * Math.sin(a + 0.42)}Z" fill="${col}"/>`;
  };
  const mat = (sub, rows) => `<div class="mat"><em>${sub}</em>${rows.join("\n")}</div>`;
  const row3 = r => "[ " + r.map(x => f3(x).padStart(6)).join(" ") + " ]";

  const draw = () => {
    const v = {}; ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab2", v);
    document.getElementById("rollo").textContent = v.roll + "°";
    document.getElementById("pitcho").textContent = v.pitch + "°";
    document.getElementById("yawo").textContent = v.yaw + "°";

    const R = mul(mul(Rz(v.yaw * D), Ry(v.pitch * D)), Rx(v.roll * D));
    const q = quat(R);
    const vn = Math.hypot(q[1], q[2], q[3]);
    const th = 2 * Math.atan2(vn, q[0]);
    const n = vn > 1e-9 ? [q[1] / vn, q[2] / vn, q[3] / vn] : [0, 0, 1];
    const lock = Math.abs(v.pitch) >= 89.5;

    document.getElementById("qout").innerHTML = `<i>(${f3(q[0])}, ${f3(q[1])}, ${f3(q[2])}, ${f3(q[3])})</i>`;

    /* 같은 R을 주는 다른 오일러각 조합 */
    let alt;
    if (lock) {
      alt = v.pitch > 0
        ? [`pitch = +90°에서는 roll − yaw = ${wrap(v.roll - v.yaw)}°만 의미가 있음`, `예: roll ${wrap(v.roll - v.yaw + 30)}°, yaw 30°도 같은 자세`]
        : [`pitch = −90°에서는 roll + yaw = ${wrap(v.roll + v.yaw)}°만 의미가 있음`, `예: roll ${wrap(v.roll + v.yaw - 30)}°, yaw 30°도 같은 자세`];
    } else {
      alt = [`roll ${wrap(v.roll + 180)}°, pitch ${wrap(180 - v.pitch)}°, yaw ${wrap(v.yaw + 180)}°`, "도 완전히 같은 R을 만듦"];
    }
    document.getElementById("mats").innerHTML =
      mat("R = Rz(yaw)·Ry(pitch)·Rx(roll)", R.map(row3)) +
      mat("쿼터니언 저장 순서", [`Eigen 생성자 (w, x, y, z)`, `  ${f3(q[0])} ${f3(q[1])} ${f3(q[2])} ${f3(q[3])}`, `ROS·TUM·scipy (x, y, z, w)`, `  ${f3(q[1])} ${f3(q[2])} ${f3(q[3])} ${f3(q[0])}`]) +
      mat("축-각과 회전 벡터", [`θ = ${f2(th / D)}°`, `n = (${f3(n[0])}, ${f3(n[1])}, ${f3(n[2])})`, `θn = (${f3(th * n[0])}, ${f3(th * n[1])}, ${f3(th * n[2])})`, th < 1e-6 ? "θ = 0: 축이 정해지지 않음" : "단위: rad"]) +
      mat("같은 자세, 다른 오일러각", alt);

    const W = s.clientWidth, H = s.clientHeight, narrow = W < 520;
    const k = Math.min(W, H) * (narrow ? 0.3 : 0.32), cx = W / 2, cy = H * 0.55;
    const P = p => [cx + k * dot(p, U), cy - k * dot(p, V)];
    let g = "";

    /* 바닥 격자 (월드 xy 평면) */
    for (let i = -2; i <= 2; i++) {
      const a = P([i * 0.5, -1, -0.9]), b = P([i * 0.5, 1, -0.9]), c = P([-1, i * 0.5, -0.9]), d = P([1, i * 0.5, -0.9]);
      g += `<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}" stroke="var(--line)"/><line x1="${c[0]}" y1="${c[1]}" x2="${d[0]}" y2="${d[1]}" stroke="var(--line)"/>`;
    }
    /* 월드 축 (점선) */
    const o = P([0, 0, 0]);
    [[1.25, 0, 0, "x_w"], [0, 1.25, 0, "y_w"], [0, 0, 1.25, "z_w"]].forEach(([x, y, z, t]) => {
      const e = P([x, y, z]);
      g += arrow(o[0], o[1], e[0], e[1], "var(--mute)", 1.5, true) + `<text x="${e[0] + 6}" y="${e[1] - 6}" fill="var(--mute)">${t}</text>`;
    });

    /* 회전축 n */
    if (th > 1e-3) {
      const a = P([-1.35 * n[0], -1.35 * n[1], -1.35 * n[2]]), b = P([1.35 * n[0], 1.35 * n[1], 1.35 * n[2]]);
      g += `<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}" stroke="#c9a800" stroke-width="2.5" stroke-dasharray="2 5" stroke-linecap="round"/>`;
      g += `<circle cx="${b[0]}" cy="${b[1]}" r="5" fill="#ffe600" stroke="var(--ink)" stroke-width="1.5"/>`;
      g += `<text x="${b[0] + 9}" y="${b[1] + 4}">n, θ ${f2(th / D)}°</text>`;
    }

    /* 몸체: 종이비행기 모양 (몸체 x가 앞, z가 위) */
    const wing = [[0.95, 0, 0], [-0.55, 0.5, 0], [-0.3, 0, 0], [-0.55, -0.5, 0]].map(p => P(apply(R, p)));
    const fin = [[0.15, 0, 0], [-0.55, 0, 0.38], [-0.45, 0, 0]].map(p => P(apply(R, p)));
    const up = apply(R, [0, 0, 1]);
    const top = dot(up, E) > 0;
    const poly = (pts, fill) => `<path d="M${pts.map(p => p[0] + " " + p[1]).join(" L")}Z" fill="${fill}" stroke="var(--ink)" stroke-width="1.5" stroke-linejoin="round" fill-opacity="0.85"/>`;
    const finFirst = !top;
    if (finFirst) g += poly(fin, "var(--plane)");
    g += poly(wing, top ? "var(--plane)" : "var(--soft)");
    if (!finFirst) g += poly(fin, "var(--plane)");

    /* 몸체 축: 깊이 순서대로 그림 */
    const ax = [[0, "x_b", "var(--xr)"], [1, "y_b", "var(--yg)"], [2, "z_b", "var(--blue)"]].map(([j, t, c]) => {
      const d = [R[0][j], R[1][j], R[2][j]];
      return { d, t, c, depth: dot(d, E) };
    }).sort((a, b) => a.depth - b.depth);
    for (const a of ax) {
      const e = P([a.d[0] * 1.05, a.d[1] * 1.05, a.d[2] * 1.05]);
      g += arrow(o[0], o[1], e[0], e[1], a.c, 3.5) + `<text x="${e[0] + 7}" y="${e[1] + 14}" style="font-weight:700">${a.t}</text>`;
    }
    g += `<circle cx="${o[0]}" cy="${o[1]}" r="4" fill="var(--ink)"/>`;

    if (lock) {
      g += `<text x="${W / 2}" y="24" text-anchor="middle" fill="var(--xr)" style="font-weight:700">짐벌 락: 몸체 x축이 월드 z축과 ${v.pitch > 0 ? "반대 방향으로" : "같은 방향으로"} 겹침</text>`;
      g += `<text x="${W / 2}" y="44" text-anchor="middle" fill="var(--xr)">roll과 yaw 슬라이더가 같은 축을 돌림</text>`;
    }
    s.innerHTML = g;
    document.getElementById("lockMsg").textContent = !lock ? "pitch를 ±90°까지 올리면 짐벌 락이 생김."
      : v.pitch > 0 ? "짐벌 락 상태: roll과 yaw를 같은 방향으로 같은 양만큼 움직여도 그림이 변하지 않음."
      : "짐벌 락 상태: roll과 yaw를 반대 방향으로 같은 양만큼 움직여도 그림이 변하지 않음.";
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o2 => { ids.forEach(i => (el[i].value = o2[i])); draw(); };
  document.getElementById("reset2").addEventListener("click", () => set(def));
  document.getElementById("ex2").addEventListener("click", () => set({ roll: 90, pitch: 0, yaw: 90 }));
  document.getElementById("lock2").addEventListener("click", () => set({ roll: 30, pitch: 90, yaw: 0 }));
  const roLab2 = new ResizeObserver(draw);
  roLab2.observe(s);
  draw();
}
