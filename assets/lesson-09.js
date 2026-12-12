/* 9강 시뮬레이터: 삼각측량의 불확실성.
   위에서 내려다본 두 카메라(기준선 b)와 점 P. 각 카메라의 광선은 픽셀 잡음 σ만큼 각도가 흔들리므로
   광선은 가는 쐐기가 되고, 두 쐐기가 겹치는 사각형이 P가 있을 수 있는 영역임 */
{
  const s = document.getElementById("svg9");
  const { store } = window.SLAM;
  const ids = ["b9", "z9", "x9", "sig9"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { b9: 0.3, z9: 6, x9: 0.5, sig9: 1 };
  const saved = store.get("slam.lab9", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });
  const f = 450;

  /* 점 c에서 각도 th(앞쪽 z축에서 x쪽으로 잰 각) 방향의 광선 두 개의 교점. 앞쪽에서 만나지 않으면 null */
  const meet = (c1, t1, c2, t2) => {
    const d1 = [Math.sin(t1), Math.cos(t1)], d2 = [Math.sin(t2), Math.cos(t2)];
    const den = d1[0] * d2[1] - d1[1] * d2[0];
    if (Math.abs(den) < 1e-12) return null;
    const dx = c2[0] - c1[0], dz = c2[1] - c1[1];
    const s1 = (dx * d2[1] - dz * d2[0]) / den, s2 = (dx * d1[1] - dz * d1[0]) / den;
    if (s1 <= 0 || s2 <= 0) return null;
    return [c1[0] + s1 * d1[0], c1[1] + s1 * d1[1]];
  };

  const draw = () => {
    const v = {};
    ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab9", v);
    document.getElementById("b9o").textContent = v.b9.toFixed(2) + " m";
    document.getElementById("z9o").textContent = v.z9.toFixed(1) + " m";
    document.getElementById("x9o").textContent = v.x9.toFixed(1) + " m";
    document.getElementById("sig9o").textContent = v.sig9.toFixed(1) + " px";

    const C1 = [-v.b9 / 2, 0], C2 = [v.b9 / 2, 0], P = [v.x9, v.z9];
    const th1 = Math.atan2(P[0] - C1[0], P[1]), th2 = Math.atan2(P[0] - C2[0], P[1]);
    const par = Math.abs(th1 - th2) * 180 / Math.PI;
    const dl = v.sig9 / f;                                   /* 픽셀 σ를 각도로 */
    const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => meet(C1, th1 + a * dl, C2, th2 + b * dl));
    const open = corners.some(c => !c);
    const zs = corners.filter(c => c).map(c => c[1]);
    const zmin = Math.min(...zs), zmax = open ? Infinity : Math.max(...zs);
    const sigZ = Math.SQRT2 * v.sig9 * v.z9 * v.z9 / (f * v.b9);

    document.getElementById("res9").innerHTML = `${par.toFixed(2)}° <i>${par < 1 ? "시차 부족, 깊이를 믿기 어려움" : "두 광선 사이 각도"}</i>`;
    const fmtZ = z => (isFinite(z) ? z.toFixed(2) + " m" : "무한대");
    const rows = [1, 2, 5, 10, 20].map(Z => `Z ${String(Z).padStart(2)} m → ±${(Math.SQRT2 * v.sig9 * Z * Z / (f * v.b9)).toFixed(3)} m`).join("\n");
    document.getElementById("mats9").innerHTML =
      `<div class="mat"><em>빨간 영역의 깊이 범위</em>${fmtZ(zmin)} ~ ${fmtZ(zmax)}\n(참 깊이 ${v.z9.toFixed(1)} m)</div>` +
      `<div class="mat"><em>1σ 깊이 오차 공식</em>σ_Z ≈ √2·σ·Z² / (f·b)\n= ${sigZ.toFixed(3)} m  (f = 450 px)</div>` +
      `<div class="mat"><em>지금 b, σ에서 거리별 σ_Z</em>${rows}</div>`;

    const W = s.clientWidth, H = s.clientHeight, pad = 28;
    const zTop = Math.min(isFinite(zmax) ? Math.max(zmax * 1.12, v.z9 * 1.25) : v.z9 * 1.6, v.z9 * 2.5);
    const xHalf = Math.max(Math.abs(v.x9) + 0.6, v.b9 * 0.9, 0.8);
    const kx = (W - 2 * pad) / (2 * xHalf), kz = (H - 2 * pad - 14) / zTop;
    const X = p => [W / 2 + kx * p[0], H - pad - kz * p[1]];
    const far = (c, th) => { const L = zTop * 3; return X([c[0] + Math.sin(th) * L, c[1] + Math.cos(th) * L]); };
    let g = `<rect x="0" y="0" width="${W}" height="${H}" fill="var(--plane)"/>`;
    /* 거리 눈금 */
    const step = zTop > 20 ? 5 : zTop > 8 ? 2 : zTop > 3 ? 1 : 0.5;
    for (let z = step; z < zTop; z += step) { const y = X([0, z])[1]; g += `<line x1="${pad}" y1="${y}" x2="${W - pad}" y2="${y}" stroke="var(--line)"/><text x="${pad - 2}" y="${y - 3}" style="font-size:11px" fill="var(--mute)">${z} m</text>`; }
    /* 쐐기 두 개 */
    [[C1, th1], [C2, th2]].forEach(([c, th], i) => {
      const o = X(c), a = far(c, th - dl), b = far(c, th + dl), m = far(c, th);
      g += `<polygon points="${o.join(",")} ${a.join(",")} ${b.join(",")}" fill="var(--blue)" fill-opacity="${0.18 + i * 0.04}"/>`;
      g += `<line x1="${o[0]}" y1="${o[1]}" x2="${m[0]}" y2="${m[1]}" stroke="var(--blue)" stroke-width="1.2"/>`;
    });
    /* 겹치는 영역 */
    if (!open) g += `<polygon points="${corners.map(c => X(c).join(",")).join(" ")}" fill="var(--xr)" fill-opacity=".55" stroke="var(--xr)" stroke-width="2"/>`;
    const pp = X(P);
    g += `<circle cx="${pp[0]}" cy="${pp[1]}" r="4.5" fill="var(--ink)"/><text x="${pp[0] + 8}" y="${pp[1] + 4}" style="font-weight:700">P</text>`;
    [C1, C2].forEach((c, i) => { const q = X(c); g += `<rect x="${q[0] - 7}" y="${q[1] - 5}" width="14" height="10" rx="2" fill="var(--ink)"/><text x="${q[0] + (i ? 10 : -38)}" y="${q[1] + 16}" style="font-size:12px">${i ? "카메라 2" : "카메라 1"}</text>`; });
    const note = open ? "쐐기 경계가 앞쪽에서 만나지 않음: 깊이의 위쪽 끝이 무한대" : "빨간 사각형 = 두 쐐기가 겹치는 영역(P가 있을 수 있는 곳)";
    g += `<text x="${pad}" y="${H - 6}" fill="var(--mute)" style="font-size:12px">${note} · 가로와 세로 축척이 다름</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => (el[i].value = o[i] !== undefined ? o[i] : el[i].value)); draw(); };
  document.getElementById("reset9").addEventListener("click", () => set(def));
  document.getElementById("narrow9").addEventListener("click", () => set({ b9: 0.05 }));
  document.getElementById("wide9").addEventListener("click", () => set({ b9: 1 }));
  document.getElementById("far9").addEventListener("click", () => set({ z9: 25 }));
  const roLab9 = new ResizeObserver(draw);
  roLab9.observe(s);
  draw();
}
