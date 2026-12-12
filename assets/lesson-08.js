/* 8강 시뮬레이터: 에피폴라 기하.
   카메라 1 이미지의 한 점은 3D에서 광선이고, 그 광선은 카메라 2 이미지에서 한 직선(에피폴라 선)으로 보임.
   카메라 2의 이동(bx, bz)과 회전(yaw)을 바꾸며 에피폴라 선과 에피폴(선들이 모이는 점)을 그림 */
{
  const s = document.getElementById("svg8");
  const { store } = window.SLAM;
  const ids = ["pu", "pv", "bx", "bz", "yaw"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { pu: 450, pv: 170, bx: 0.5, bz: 0.15, yaw: -6 };
  const saved = store.get("slam.lab8", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });

  const f = 450, cx = 320, cy = 240, IW = 640, IH = 480;
  const mul = (A, v) => A.map(r => r[0] * v[0] + r[1] * v[1] + r[2] * v[2]);
  const mm = (A, B) => A.map(r => [0, 1, 2].map(j => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
  const tr = A => [0, 1, 2].map(i => [0, 1, 2].map(j => A[j][i]));
  const hat = v => [[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]];
  const Ki = [[1 / f, 0, -cx / f], [0, 1 / f, -cy / f], [0, 0, 1]];
  const proj = P => (P[2] > 1e-6 ? [f * P[0] / P[2] + cx, f * P[1] / P[2] + cy] : null);
  /* 직선 a u + b v + c = 0 을 이미지 사각형으로 자른 두 끝점 */
  const clip = l => {
    const [a, b, c] = l, pts = [];
    if (Math.abs(b) > 1e-12) [0, IW].forEach(u => { const v = -(a * u + c) / b; if (v >= 0 && v <= IH) pts.push([u, v]); });
    if (Math.abs(a) > 1e-12) [0, IH].forEach(v => { const u = -(b * v + c) / a; if (u >= 0 && u <= IW) pts.push([u, v]); });
    return pts.length >= 2 ? [pts[0], pts[pts.length - 1]] : null;
  };

  const draw = () => {
    const v = {};
    ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab8", v);
    document.getElementById("puo").textContent = v.pu.toFixed(0);
    document.getElementById("pvo").textContent = v.pv.toFixed(0);
    document.getElementById("bxo").textContent = v.bx.toFixed(2) + " m";
    document.getElementById("bzo").textContent = v.bz.toFixed(2) + " m";
    document.getElementById("yawo").textContent = v.yaw.toFixed(0) + "°";

    /* 카메라 2의 중심 C2와 방향 Ry(yaw)는 카메라 1 좌표로 주어짐. P2 = R P1 + t, R = Ryᵀ, t = −Ryᵀ C2 */
    const a = v.yaw * Math.PI / 180, Ry = [[Math.cos(a), 0, Math.sin(a)], [0, 1, 0], [-Math.sin(a), 0, Math.cos(a)]];
    const R = tr(Ry), C2 = [v.bx, 0, v.bz], t = mul(R, C2).map(q => -q);
    const tn = Math.hypot(...t);
    const E = mm(hat(t), R), F = mm(mm(tr(Ki), E), Ki);
    const x1 = mul(Ki, [v.pu, v.pv, 1]);
    const l2 = mul(F, [v.pu, v.pv, 1]);
    const degenerate = tn < 1e-6;
    const ep = degenerate ? null : (Math.abs(t[2]) > 1e-9 ? [f * t[0] / t[2] + cx, f * t[1] / t[2] + cy] : null);
    const vanish = proj(mul(R, x1));
    const depths = [0.6, 1, 2, 4, 8, 30];
    const dots = depths.map(Z => ({ Z, p: proj(mul(R, x1.map(q => q * Z)).map((q, i) => q + t[i])) }));

    const fn = M => { const n = Math.hypot(...M.flat()) || 1; return M.map(r => r.map(q => (q / n).toFixed(3).padStart(7)).join(" ")).join("\n"); };
    document.getElementById("res8").innerHTML = degenerate ? `없음 <i>이동이 0</i>` : ep ? `(${ep[0].toFixed(0)}, ${ep[1].toFixed(0)}) <i>에피폴 e₂</i>` : `무한대 <i>선들이 평행</i>`;
    document.getElementById("mats8").innerHTML =
      `<div class="mat"><em>필수 행렬 E = [t]× R (크기 1로)</em>${degenerate ? "0 (정의되지 않음)" : fn(E)}</div>` +
      `<div class="mat"><em>에피폴라 선 l₂ = F x₁</em>${degenerate ? "-" : `${l2.map(q => q.toExponential(2)).join(", ")}\n(a u + b v + c = 0)`}</div>` +
      `<div class="mat"><em>깊이별 카메라 2 픽셀</em>${dots.map(d => `Z ${String(d.Z).padStart(3)} m → ${d.p ? "(" + d.p[0].toFixed(0) + ", " + d.p[1].toFixed(0) + ")" : "뒤쪽"}`).join("\n")}</div>`;

    const W = s.clientWidth, H = s.clientHeight, gap = 16;
    const k = Math.min((W - gap - 24) / (2 * IW), (H - 56) / IH), top = 32;
    const ox1 = 12, ox2 = 12 + k * IW + gap;
    const L = p => [ox1 + k * p[0], top + k * p[1]], Rr = p => [ox2 + k * p[0], top + k * p[1]];
    let g = `<defs><clipPath id="c8"><rect x="${ox2}" y="${top}" width="${k * IW}" height="${k * IH}"/></clipPath></defs>`;
    g += `<rect x="${ox1}" y="${top}" width="${k * IW}" height="${k * IH}" fill="var(--plane)" stroke="var(--line)"/>`;
    g += `<rect x="${ox2}" y="${top}" width="${k * IW}" height="${k * IH}" fill="var(--plane)" stroke="var(--line)"/>`;
    g += `<text x="${ox1 + 2}" y="${top - 10}">카메라 1 이미지</text><text x="${ox2 + 2}" y="${top - 10}">카메라 2 이미지</text>`;
    /* 다른 점들의 에피폴라 선(흐리게): 선들이 에피폴에서 모임 */
    if (!degenerate) {
      for (let i = 1; i <= 3; i++) for (let j = 1; j <= 3; j++) {
        const q = [IW * i / 4, IH * j / 4];
        g += `<circle cx="${L(q)[0]}" cy="${L(q)[1]}" r="2.5" fill="var(--mute)"/>`;
        const c = clip(mul(F, [q[0], q[1], 1]));
        if (c) g += `<line x1="${Rr(c[0])[0]}" y1="${Rr(c[0])[1]}" x2="${Rr(c[1])[0]}" y2="${Rr(c[1])[1]}" stroke="var(--mute)" stroke-dasharray="3 4"/>`;
      }
      const c = clip(l2);
      if (c) g += `<line x1="${Rr(c[0])[0]}" y1="${Rr(c[0])[1]}" x2="${Rr(c[1])[0]}" y2="${Rr(c[1])[1]}" stroke="var(--xr)" stroke-width="2.5"/>`;
    }
    g += `<g clip-path="url(#c8)">`;
    dots.forEach((d, i) => { if (d.p) { const q = Rr(d.p); g += `<circle cx="${q[0]}" cy="${q[1]}" r="${3 + i * 0.6}" fill="var(--blue)"/><text x="${q[0] + 6}" y="${q[1] - 6}" style="font-size:11px">${d.Z}m</text>`; } });
    if (vanish) { const q = Rr(vanish); g += `<rect x="${q[0] - 4}" y="${q[1] - 4}" width="8" height="8" fill="none" stroke="var(--blue)" stroke-width="2"/>`; }
    if (ep) { const q = Rr(ep); g += `<circle cx="${q[0]}" cy="${q[1]}" r="7" fill="none" stroke="var(--ink)" stroke-width="2.5"/><text x="${q[0] + 9}" y="${q[1] + 14}" style="font-weight:700">e₂</text>`; }
    g += `</g>`;
    const p1 = L([v.pu, v.pv]);
    g += `<circle cx="${p1[0]}" cy="${p1[1]}" r="6" fill="var(--xr)"/>`;
    g += `<text x="12" y="${top + k * IH + 20}" fill="var(--mute)">${degenerate ? "이동이 없으면 모든 깊이가 한 점으로 찍혀 에피폴라 선이 생기지 않음" : "빨간 점의 에피폴라 선(빨강) · 파란 점 깊이별 위치 · 네모 무한히 먼 점 · e₂ 에피폴"}</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => (el[i].value = o[i])); draw(); };
  document.getElementById("reset8").addEventListener("click", () => set(def));
  document.getElementById("side8").addEventListener("click", () => set({ pu: parseFloat(el.pu.value), pv: parseFloat(el.pv.value), bx: 0.5, bz: 0, yaw: 0 }));
  document.getElementById("fwd8").addEventListener("click", () => set({ pu: parseFloat(el.pu.value), pv: parseFloat(el.pv.value), bx: 0, bz: 0.6, yaw: 0 }));
  document.getElementById("rot8").addEventListener("click", () => set({ pu: parseFloat(el.pu.value), pv: parseFloat(el.pv.value), bx: 0, bz: 0, yaw: 12 }));
  const roLab8 = new ResizeObserver(draw);
  roLab8.observe(s);
  draw();
}
