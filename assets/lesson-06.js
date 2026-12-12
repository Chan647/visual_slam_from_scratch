/* 6강 시뮬레이터: 핀홀 카메라와 렌즈 왜곡.
   카메라 앞에 놓인 체커보드를 초점거리 f, 방사 왜곡 k1, k2로 투영해 640x480 이미지 위에 그림.
   흐린 회색은 왜곡이 없을 때의 위치, 진한 선은 실제 렌즈가 만드는 위치 */
{
  const s = document.getElementById("svg6");
  const { store } = window.SLAM;
  const ids = ["f6", "k1", "k2", "z6", "tilt"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { f6: 450, k1: 0, k2: 0, z6: 1.2, tilt: 25 };
  const saved = store.get("slam.lab6", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });

  const IW = 640, IH = 480, CX = 320, CY = 240;
  const NX = 8, NY = 6, SQ = 0.1;              /* 8 x 6 칸, 한 칸 10 cm */

  const draw = () => {
    const v = {};
    ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab6", v);
    document.getElementById("f6o").textContent = v.f6.toFixed(0) + " px";
    document.getElementById("k1o").textContent = v.k1.toFixed(2);
    document.getElementById("k2o").textContent = v.k2.toFixed(2);
    document.getElementById("z6o").textContent = v.z6.toFixed(1) + " m";
    document.getElementById("tilto").textContent = v.tilt.toFixed(0) + "°";

    const f = v.f6, k1 = v.k1, k2 = v.k2, th = v.tilt * Math.PI / 180;
    const c = Math.cos(th), sn = Math.sin(th);
    /* 보드 좌표 (X, Y, 0) -> y축 기준 tilt만큼 돌리고 Z = z6 만큼 앞에 둠 */
    const toCam = (X, Y) => [c * X, Y, v.z6 - sn * X];
    /* 왜곡 함수가 접히지 않는(단조 증가) 반경 한계 */
    const ok = r2 => 1 + 3 * k1 * r2 + 5 * k2 * r2 * r2 > 0.05;
    const proj = (P, dist) => {
      if (P[2] < 0.05) return null;
      const x = P[0] / P[2], y = P[1] / P[2], r2 = x * x + y * y;
      if (dist && !ok(r2)) return null;
      const rad = dist ? 1 + k1 * r2 + k2 * r2 * r2 : 1;
      return [f * x * rad + CX, f * y * rad + CY];
    };

    /* 강조할 코너: 보드 오른쪽 위 */
    const Pk = toCam(NX / 2 * SQ, -NY / 2 * SQ);
    const xn = Pk[0] / Pk[2], yn = Pk[1] / Pk[2], r2k = xn * xn + yn * yn, radk = 1 + k1 * r2k + k2 * r2k * r2k;
    const ideal = proj(Pk, false), real = proj(Pk, true);
    const fov = 2 * Math.atan(IW / 2 / f) * 180 / Math.PI;
    document.getElementById("fov6").innerHTML = `${fov.toFixed(1)}° <i>가로 시야각</i>`;
    const shift = real && ideal ? Math.hypot(real[0] - ideal[0], real[1] - ideal[1]) : NaN;
    const fmt = (a, d = 3) => a.map(q => q.toFixed(d)).join(", ");
    document.getElementById("mats6").innerHTML =
      `<div class="mat"><em>내부 파라미터 K</em>[ ${f.toFixed(0)}    0  ${CX} ]\n[   0  ${f.toFixed(0)}  ${CY} ]\n[   0    0    1 ]</div>` +
      `<div class="mat"><em>① 카메라 좌표</em>P = (${fmt(Pk, 2)}) m</div>` +
      `<div class="mat"><em>② 정규화 좌표</em>(x, y) = (${xn.toFixed(3)}, ${yn.toFixed(3)})\nr = ${Math.sqrt(r2k).toFixed(3)}</div>` +
      `<div class="mat"><em>③ 왜곡</em>배율 1 + k1·r² + k2·r⁴\n= ${radk.toFixed(4)}</div>` +
      `<div class="mat"><em>④ 픽셀</em>왜곡 없음 (${ideal ? fmt(ideal, 1) : "-"})\n실제 (${real ? fmt(real, 1) : "범위 밖"})\n이동 ${isFinite(shift) ? shift.toFixed(1) + " px" : "-"}</div>`;

    const W = s.clientWidth, H = s.clientHeight;
    const k = Math.min((W - 40) / (IW * 1.5), (H - 40) / (IH * 1.5));
    const ox = W / 2 - k * CX, oy = H / 2 - k * CY;
    const U = p => (ox + k * p[0]).toFixed(1) + "," + (oy + k * p[1]).toFixed(1);
    let g = "";
    /* 이미지 영역 */
    g += `<rect x="${ox}" y="${oy}" width="${k * IW}" height="${k * IH}" fill="var(--plane)" stroke="var(--ink)" stroke-width="2"/>`;
    g += `<text x="${ox + 6}" y="${oy - 8}" fill="var(--mute)">이미지 640 × 480 (밖의 선은 센서에 찍히지 않음)</text>`;
    g += `<line x1="${ox + k * CX - 6}" y1="${oy + k * CY}" x2="${ox + k * CX + 6}" y2="${oy + k * CY}" stroke="var(--mute)"/><line x1="${ox + k * CX}" y1="${oy + k * CY - 6}" x2="${ox + k * CX}" y2="${oy + k * CY + 6}" stroke="var(--mute)"/>`;
    /* 보드 격자선: 칸마다 10등분해 곡선이 보이게 */
    const lines = dist => {
      let out = "";
      const seg = (pts) => {
        let cur = [];
        const flush = () => { if (cur.length > 1) out += `<polyline points="${cur.join(" ")}" fill="none" stroke="${dist ? "var(--blue)" : "var(--mute)"}" stroke-width="${dist ? 2 : 1}"${dist ? "" : ' stroke-dasharray="3 4"'}/>`; cur = []; };
        pts.forEach(p => { const q = proj(p, dist); if (q && Math.abs(q[0]) < 4000 && Math.abs(q[1]) < 4000) cur.push(U(q)); else flush(); });
        flush();
      };
      const sub = 10;
      for (let i = 0; i <= NX; i++) {
        const pts = [];
        for (let j = 0; j <= NY * sub; j++) pts.push(toCam((i - NX / 2) * SQ, (j / sub - NY / 2) * SQ));
        seg(pts);
      }
      for (let j = 0; j <= NY; j++) {
        const pts = [];
        for (let i = 0; i <= NX * sub; i++) pts.push(toCam((i / sub - NX / 2) * SQ, (j - NY / 2) * SQ));
        seg(pts);
      }
      return out;
    };
    g += lines(false) + lines(true);
    if (ideal) g += `<circle cx="${ox + k * ideal[0]}" cy="${oy + k * ideal[1]}" r="5" fill="none" stroke="var(--mute)" stroke-width="2"/>`;
    if (real) g += `<circle cx="${ox + k * real[0]}" cy="${oy + k * real[1]}" r="6" fill="var(--xr)"/>`;
    g += `<text x="12" y="${H - 12}" fill="var(--mute)">파랑 실제 렌즈 · 회색 점선 왜곡 없음 · 빨간 점 강조한 코너</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => (el[i].value = o[i])); draw(); };
  document.getElementById("reset6").addEventListener("click", () => set(def));
  document.getElementById("barrel6").addEventListener("click", () => set({ f6: 420, k1: -0.3, k2: 0.08, z6: 0.9, tilt: 0 }));
  document.getElementById("pin6").addEventListener("click", () => set({ f6: 600, k1: 0.25, k2: 0, z6: 1.2, tilt: 0 }));
  document.getElementById("wide6").addEventListener("click", () => set({ f6: 250, k1: -0.25, k2: 0.05, z6: 0.7, tilt: 30 }));
  const roLab6 = new ResizeObserver(draw);
  roLab6.observe(s);
  draw();
}
