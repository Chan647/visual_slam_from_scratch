/* 11강 시뮬레이터: VO 프론트엔드의 트래킹과 키프레임 결정 (위에서 내려다본 2D 복도).
   카메라는 1차원 이미지(가로 600 px, 초점거리 300 px)를 가진다고 둠.
   맵 포인트를 예측 pose로 투영하고, 실제 위치가 탐색 반경 안에 있으면 매칭으로 셈.
   매칭이 12개 아래로 떨어지면 트래킹 실패 → 재초기화(새 키프레임)로 이어감 */
{
  const s = document.getElementById("svg11");
  const { store } = window.SLAM;
  const ids = ["rad11", "kf11", "shake11", "t11"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const mmBtn = document.getElementById("mm11");
  const def = { rad11: 10, kf11: 80, shake11: 30, t11: 55, mm: true };
  const saved = store.get("slam.lab11", null);
  let mm = true;
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); mm = saved.mm !== false; }

  const F = 300, CX = 300, IW = 600, NF = 120, MINM = 12, MAXGAP = 20;
  /* 고정 시드의 난수: 장면과 흔들림 패턴이 매번 같도록 */
  const rng = seed => () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
  const r0 = rng(7);
  const pts = [];
  for (let i = 0; i < 360; i++) {
    const side = r0() < 0.5 ? -1 : 1;
    pts.push({ x: side * (1.3 + 1.5 * r0()), z: -1 + 29 * r0() });
  }
  /* 흔들림 패턴: 서서히 변하는 성분(AR(1) 과정)과 드물게 오는 급격한 충격 */
  const r1 = rng(11), jit = [];
  let na = 0, nb = 0;
  for (let k = 0; k < 120; k++) {
    na = 0.9 * na + 0.45 * (2 * r1() - 1); nb = 0.9 * nb + 0.45 * (2 * r1() - 1);
    jit.push([na, nb, r1() < 0.06 ? 2 * r1() - 1 : 0]);
  }
  const sim = (rad, kfr, shake) => {
    /* 실제 궤적: 기본은 매끄러운 전진 + 좌우 흔들림, shake가 크면 속도와 방향이 불규칙하게 바뀜 */
    const P = [];
    let x = 0, z = 0, th = 0;
    for (let k = 0; k < NF; k++) {
      const [na, nb, jolt] = jit[k];
      const v = Math.max(0.03, 0.15 * (1 + 0.5 * shake * na));          /* 프레임당 전진 거리 [m] */
      const w = 0.18 / 14 * Math.cos(k / 14) + shake * (0.006 * nb + 0.05 * jolt);   /* 프레임당 회전 [rad] */
      th += w; z += v * Math.cos(th); x += v * Math.sin(th);
      P.push({ x, z, th });
    }
    const proj = (p, q) => {
      const dx = q.x - p.x, dz = q.z - p.z, c = Math.cos(p.th), sn = Math.sin(p.th);
      const xc = c * dx - sn * dz, zc = sn * dx + c * dz;
      if (zc < 0.3) return null;
      const u = F * xc / zc + CX;
      return u >= 0 && u < IW ? u : null;
    };
    const mapped = new Set(), kfs = [0], lost = [], frames = [];
    pts.forEach((q, i) => { if (proj(P[0], q) !== null) mapped.add(i); });
    let ref = mapped.size, lastKf = 0;
    for (let k = 1; k < NF; k++) {
      /* 예측: 등속 모델이면 직전 두 프레임의 움직임을 한 번 더, 아니면 직전 pose 그대로 */
      const a = P[k - 1], b = P[Math.max(0, k - 2)];
      const pred = mm && k >= 2 ? { x: 2 * a.x - b.x, z: 2 * a.z - b.z, th: 2 * a.th - b.th } : { ...a };
      let n = 0, shift = [];
      const rows = [];
      mapped.forEach(i => {
        const up = proj(pred, pts[i]), ua = proj(P[k], pts[i]);
        if (up === null || ua === null) return;
        const ok = Math.abs(up - ua) <= rad;
        if (ok) n++;
        shift.push(Math.abs(up - ua));
        rows.push([up, ua, ok]);
      });
      shift.sort((p, q) => p - q);
      const med = shift.length ? shift[Math.floor(shift.length / 2)] : 0;
      let ev = "";
      if (n < MINM) { lost.push(k); ev = "lost"; }
      else if (n < kfr * ref || k - lastKf >= MAXGAP) ev = "kf";
      if (ev) {
        /* 새 키프레임(또는 재초기화): 지금 보이는 점을 모두 맵 포인트로 등록 */
        pts.forEach((q, i) => { if (proj(P[k], q) !== null) mapped.add(i); });
        let vis = 0; mapped.forEach(i => { if (proj(P[k], pts[i]) !== null) vis++; });
        ref = vis; lastKf = k; kfs.push(k);
      }
      frames.push({ k, n, med, ev, rows, ref, pred });
    }
    return { P, kfs, lost, frames, proj };
  };

  const draw = () => {
    const rad = parseFloat(el.rad11.value), kfr = parseFloat(el.kf11.value) / 100, shake = parseFloat(el.shake11.value) / 100;
    const t = parseInt(el.t11.value);
    store.set("slam.lab11", { rad11: rad, kf11: kfr * 100, shake11: shake * 100, t11: t, mm });
    document.getElementById("rad11o").textContent = rad.toFixed(0) + " px";
    document.getElementById("kf11o").textContent = (kfr * 100).toFixed(0) + "%";
    document.getElementById("shake11o").textContent = (shake * 100).toFixed(0) + "%";
    document.getElementById("t11o").textContent = t + "번";
    mmBtn.setAttribute("aria-pressed", mm ? "true" : "false");
    mmBtn.textContent = mm ? "등속 모델 켬" : "등속 모델 끔";

    const R = sim(rad, kfr, shake), fr = R.frames[t - 1];
    document.getElementById("res11").innerHTML = `${R.kfs.length}개 <i>키프레임</i> · ${R.lost.length}번 <i>트래킹 실패</i>`;
    const avgN = R.frames.reduce((a, f) => a + f.n, 0) / R.frames.length;
    const meds = R.frames.map(f => f.med).sort((a, b) => a - b);
    document.getElementById("mats11").innerHTML =
      `<div class="mat"><em>${t}번 프레임</em>예측 위치와 실제 위치의 차이 중앙값 ${fr.med.toFixed(1)} px\n탐색 반경 ${rad.toFixed(0)} px 안에 든 매칭 ${fr.n}개\n기준 키프레임에서 보이던 점 ${fr.ref}개${fr.ev === "kf" ? "\n→ 키프레임 추가" : fr.ev === "lost" ? "\n→ 트래킹 실패, 재초기화" : ""}</div>` +
      `<div class="mat"><em>전체 ${NF}프레임</em>예측 차이 중앙값의 중앙값 ${meds[Math.floor(meds.length / 2)].toFixed(1)} px\n프레임당 매칭 평균 ${avgN.toFixed(0)}개\n키프레임 ${R.kfs.length}개, 실패 ${R.lost.length}번</div>` +
      `<div class="mat"><em>규칙</em>매칭 ${MINM}개 미만 → 실패\n매칭 &lt; ${(kfr * 100).toFixed(0)}% × 기준 → 키프레임\n${MAXGAP}프레임 지나도 → 키프레임</div>`;

    const W = s.clientWidth, H = s.clientHeight, top = 10, stripH = 54, mapH = H - stripH - 44;
    /* 위쪽: 복도 평면도 (z는 오른쪽, x는 위쪽) */
    const zmin = -1, zmax = 28, xmin = -3.2, xmax = 3.2;
    const sc = Math.min((W - 20) / (zmax - zmin), mapH / (xmax - xmin));
    const ox = 10 - zmin * sc, oy = top + mapH / 2;
    const X = p => ox + p.z * sc, Y = p => oy - p.x * sc;
    let g = `<rect x="${X({ z: zmin })}" y="${Y({ x: xmax })}" width="${(zmax - zmin) * sc}" height="${(xmax - xmin) * sc}" fill="var(--plane)" stroke="var(--line)"/>`;
    const cur = R.P[t];
    /* 시야 */
    const half = Math.atan2(CX, F), L = 6;
    const ray = a => ({ z: cur.z + L * Math.cos(cur.th + a), x: cur.x + L * Math.sin(cur.th + a) });
    const r1p = ray(half), r2p = ray(-half);
    g += `<path d="M${X(cur)},${Y(cur)} L${X(r1p)},${Y(r1p)} L${X(r2p)},${Y(r2p)} Z" fill="var(--yel)" fill-opacity="0.12" stroke="var(--yel)" stroke-opacity="0.6"/>`;
    pts.forEach((q, i) => {
      const vis = R.proj(cur, q) !== null;
      g += `<circle cx="${X(q)}" cy="${Y(q)}" r="${vis ? 2.6 : 1.8}" fill="${vis ? "var(--blue)" : "var(--mute)"}" fill-opacity="${vis ? 0.9 : 0.45}"/>`;
    });
    g += `<polyline points="${R.P.map(p => `${X(p)},${Y(p)}`).join(" ")}" fill="none" stroke="var(--ink)" stroke-opacity="0.55" stroke-width="1.5"/>`;
    R.kfs.forEach(k => { const p = R.P[k]; g += `<rect x="${X(p) - 4}" y="${Y(p) - 4}" width="8" height="8" fill="var(--yel)" stroke="var(--ink)" stroke-width="0.6"/>`; });
    R.lost.forEach(k => { const p = R.P[k]; g += `<path d="M${X(p) - 5},${Y(p) - 5} l10,10 m0,-10 l-10,10" stroke="var(--xr)" stroke-width="2.2"/>`; });
    g += `<circle cx="${X(cur)}" cy="${Y(cur)}" r="5" fill="var(--ink)"/>`;
    const pp = fr.pred; g += `<circle cx="${X(pp)}" cy="${Y(pp)}" r="5" fill="none" stroke="var(--xr)" stroke-width="1.6"/>`;
    /* 아래쪽: t번 프레임의 1차원 이미지. 위 눈금 = 예측 위치, 아래 눈금 = 실제 위치 */
    const sy = H - stripH - 18, sw = W - 20, sx = 10, us = sw / IW;
    g += `<rect x="${sx}" y="${sy}" width="${sw}" height="${stripH}" fill="var(--plane)" stroke="var(--line)"/>`;
    g += `<text x="${sx + 4}" y="${sy - 5}" style="font-size:12px">${t}번 프레임의 이미지 (가로 ${IW} px)</text>`;
    fr.rows.forEach(([up, ua, ok]) => {
      const c = ok ? "var(--yg)" : "var(--xr)";
      g += `<line x1="${sx + up * us}" y1="${sy + 6}" x2="${sx + ua * us}" y2="${sy + stripH - 6}" stroke="${c}" stroke-opacity="${ok ? 0.75 : 0.5}" stroke-width="1.1"/>`;
    });
    g += `<text x="${sx}" y="${H - 3}" fill="var(--mute)" style="font-size:12px">노란 네모 키프레임 · 빨간 X 트래킹 실패 · 검은 점 실제 위치 · 빨간 원 예측 위치 · 아래 띠: 위=예측, 아래=실제, 초록=반경 안</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => { if (o[i] !== undefined) el[i].value = o[i]; }); if (o.mm !== undefined) mm = o.mm; draw(); };
  mmBtn.addEventListener("click", () => { mm = !mm; draw(); });
  document.getElementById("calm11").addEventListener("click", () => set({ shake11: 0 }));
  document.getElementById("jolt11").addEventListener("click", () => set({ shake11: 90 }));
  document.getElementById("reset11").addEventListener("click", () => set(def));
  const roLab11 = new ResizeObserver(draw);
  roLab11.observe(s);
  draw();
}
