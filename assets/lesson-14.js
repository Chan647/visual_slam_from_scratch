/* 14강 시뮬레이터: IMU만으로 하는 위치 적분(관성 항법)과 카메라 결합.
   로봇이 8자 길을 달리고, 100 Hz IMU의 가속도와 각속도를 적분해 위치를 추정함.
   가속도 바이어스, 자이로 바이어스, 중력 방향(기울기) 오차가 오차를 어떻게 키우는지 보고,
   카메라 프레임마다 상태를 바로잡는 결합, 카메라 가림, 바이어스 추정의 효과를 비교함 */
{
  const s = document.getElementById("svg14");
  const { store } = window.SLAM;
  const ids = ["ba14", "bg14", "tilt14", "T14"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const btn = { cam: document.getElementById("cam14"), out: document.getElementById("out14"), bias: document.getElementById("bias14") };
  const def = { ba14: 0.05, bg14: 0.3, tilt14: 0.3, T14: 15, cam: false, out: false, bias: false };
  const st = { cam: def.cam, out: def.out, bias: def.bias };
  const saved = store.get("slam.lab14", null);
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); ["cam", "out", "bias"].forEach(k => { if (saved[k] !== undefined) st[k] = saved[k]; }); }

  const DT = 0.01, GR = 9.81, W1 = 0.35, W2 = 0.7, AX = 3, AY = 1.8, CAM = 0.25;
  const P = t => [AX * Math.sin(W1 * t), AY * Math.sin(W2 * t)];
  const V = t => [AX * W1 * Math.cos(W1 * t), AY * W2 * Math.cos(W2 * t)];
  const A = t => [-AX * W1 * W1 * Math.sin(W1 * t), -AY * W2 * W2 * Math.sin(W2 * t)];
  const HD = t => { const v = V(t); return Math.atan2(v[1], v[0]); };
  const RATE = t => { const v = V(t), a = A(t); return (v[0] * a[1] - v[1] * a[0]) / (v[0] * v[0] + v[1] * v[1]); };
  /* 고정 시드 정규 난수 (슬라이더를 움직여도 같은 잡음) */
  const NMAX = 3001; let seed = 1414;
  const uni = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
  const gauss = () => Math.sqrt(-2 * Math.log(uni() + 1e-12)) * Math.cos(2 * Math.PI * uni());
  const NZ = [...Array(NMAX)].map(() => [gauss(), gauss(), gauss()]);
  const CZ = [...Array(200)].map(() => [gauss(), gauss(), gauss(), gauss(), gauss()]);

  const run = (ba, bg, tilt, T) => {
    const n = Math.round(T / DT), outA = T * 0.4, outB = outA + 4;
    const bax = ba, bay = 0.5 * ba;                         /* 몸체 좌표의 가속도 바이어스 */
    let leak = GR * Math.sin(tilt);                          /* 중력을 덜 뺀 만큼 월드 x 방향으로 새는 가속도 */
    let eba = [0, 0], ebg = 0;                               /* 추정한 바이어스 (빼 줄 값) */
    let p = P(0), v = V(0), h = HD(0);
    const est = [p.slice()], err = [0], fix = [];
    let lastCam = 0, ci = 0, maxOut = 0;
    for (let k = 0; k < n; k++) {
      const t = k * DT, c = Math.cos(HD(t)), sn = Math.sin(HD(t)), a = A(t);
      /* IMU 측정: 몸체 좌표 가속도 + 바이어스 + 잡음, 각속도 + 바이어스 + 잡음 */
      const fx = c * a[0] + sn * a[1] + bax + 0.01 * NZ[k][0], fy = -sn * a[0] + c * a[1] + bay + 0.01 * NZ[k][1];
      const w = RATE(t) + bg + 0.002 * NZ[k][2];
      const ch = Math.cos(h), sh = Math.sin(h), mx = fx - eba[0], my = fy - eba[1];
      const ax = ch * mx - sh * my + leak, ay = sh * mx + ch * my;
      p = [p[0] + v[0] * DT + 0.5 * ax * DT * DT, p[1] + v[1] * DT + 0.5 * ay * DT * DT];
      v = [v[0] + ax * DT, v[1] + ay * DT];
      h += (w - ebg) * DT;
      const tn = (k + 1) * DT;
      if (st.cam && tn - lastCam >= CAM - 1e-9) {
        lastCam = tn;
        const blind = st.out && tn >= outA && tn < outB;
        if (!blind) {
          const z = CZ[ci++ % CZ.length], pt = P(tn), vt = V(tn);
          p = [pt[0] + 0.02 * z[0], pt[1] + 0.02 * z[1]];      /* 카메라가 바로잡은 위치 (2 cm 잡음) */
          v = [vt[0] + 0.03 * z[2], vt[1] + 0.03 * z[3]];      /* 함께 추정한 속도 */
          h = HD(tn) + 0.005 * z[4];                            /* 방향 */
          fix.push(p.slice());
          if (st.bias && tn >= 2) {                             /* 2초 정도 지나면 바이어스와 중력 방향을 90% 맞힘 */
            eba = [0.9 * bax, 0.9 * bay]; ebg = 0.9 * bg; leak = 0.1 * GR * Math.sin(tilt);
          }
        }
      }
      est.push(p.slice());
      const pt = P(tn), e = Math.hypot(p[0] - pt[0], p[1] - pt[1]); err.push(e);
      if (st.cam && st.out && tn >= outA && tn < outB) maxOut = Math.max(maxOut, e);
    }
    return { est, err, fix, outA, outB, maxOut, n };
  };

  const draw = () => {
    const ba = parseFloat(el.ba14.value), bgd = parseFloat(el.bg14.value), tiltd = parseFloat(el.tilt14.value), T = parseFloat(el.T14.value);
    store.set("slam.lab14", { ba14: ba, bg14: bgd, tilt14: tiltd, T14: T, cam: st.cam, out: st.out, bias: st.bias });
    document.getElementById("ba14o").textContent = ba.toFixed(2) + " m/s²";
    document.getElementById("bg14o").textContent = bgd.toFixed(1) + " °/s";
    document.getElementById("tilt14o").textContent = tiltd.toFixed(1) + "°";
    document.getElementById("T14o").textContent = T + " s";
    const lab = (b, on, a, c) => { b.setAttribute("aria-pressed", on ? "true" : "false"); b.textContent = on ? a : c; };
    lab(btn.cam, st.cam, "카메라 결합 켬", "카메라 결합 끔");
    lab(btn.out, st.out, "4초 가림 켬", "4초 가림 끔");
    lab(btn.bias, st.bias, "바이어스 추정 켬", "바이어스 추정 끔");
    const bg = bgd * Math.PI / 180, tilt = tiltd * Math.PI / 180;
    const R = run(ba, bg, tilt, T), n = R.n;
    const endE = R.err[n], maxE = Math.max(...R.err);
    const fmt = x => x < 0.1 ? (x * 100).toFixed(1) + " cm" : x.toFixed(2) + " m";
    document.getElementById("res14").innerHTML = st.cam
      ? (st.out ? `가림 동안 최대 ${fmt(R.maxOut)} <i>· 전체 최대 ${fmt(maxE)}</i>` : `최대 ${fmt(maxE)} <i>· 끝 ${fmt(endE)}</i>`)
      : `끝 위치 오차 ${fmt(endE)}`;
    const half = x => 0.5 * x * T * T;
    const mode = !st.cam ? "IMU만 적분 (관성 항법)" : st.out ? `카메라 결합, ${R.outA.toFixed(0)}~${R.outB.toFixed(0)} s 가림` : "카메라 결합 (0.25 s마다)";
    document.getElementById("mats14").innerHTML =
      `<div class="mat"><em>IMU만 쓸 때의 대략적 오차 (${T} s)</em>가속도 바이어스  ½·b·t² ≈ ${fmt(half(ba * 1.118))}\n중력 누설  ½·g·sinθ·t² ≈ ${fmt(half(GR * Math.sin(tilt)))}\n방향 오차  b_g·t = ${(bgd * T).toFixed(1)}°</div>` +
      `<div class="mat"><em>지금 모드</em>${mode}\n바이어스 추정: ${st.bias ? (st.cam ? "켬 (2 s 뒤 90% 보정)" : "켬, 하지만 카메라 없이는 추정 불가") : "끔"}</div>` +
      `<div class="mat"><em>결과</em>끝 위치 오차 ${fmt(endE)}\n전체 최대 오차 ${fmt(maxE)}${st.cam && st.out ? `\n가림 동안 최대 ${fmt(R.maxOut)}` : ""}</div>`;

    /* 그림: 위는 위에서 본 길, 아래는 시간에 따른 위치 오차 */
    const Wd = s.clientWidth, H = s.clientHeight, top = H * 0.66;
    const pts = R.est, tr = [...Array(n + 1)].map((_, k) => P(k * DT));
    let x0 = -3.6, x1 = 3.6, y0 = -2.3, y1 = 2.3;
    pts.forEach(q => { x0 = Math.min(x0, q[0]); x1 = Math.max(x1, q[0]); y0 = Math.min(y0, q[1]); y1 = Math.max(y1, q[1]); });
    const lim = 40; x0 = Math.max(x0, -lim); x1 = Math.min(x1, lim); y0 = Math.max(y0, -lim); y1 = Math.min(y1, lim);
    const sc = Math.min((Wd - 30) / (x1 - x0), (top - 30) / (y1 - y0));
    const cx = Wd / 2 - sc * (x0 + x1) / 2, cy = 14 + (top - 28) / 2 + sc * (y0 + y1) / 2;
    const X = q => (cx + sc * Math.max(-lim, Math.min(lim, q[0]))).toFixed(1), Y = q => (cy - sc * Math.max(-lim, Math.min(lim, q[1]))).toFixed(1);
    const path = (a, step = 4) => a.filter((_, i) => i % step === 0 || i === a.length - 1).map((q, i) => (i ? "L" : "M") + X(q) + " " + Y(q)).join("");
    let g = `<path d="${path(tr)}" fill="none" stroke="var(--line)" stroke-width="5" stroke-linecap="round"/>`;
    if (st.cam && st.out) {
      const seg = tr.slice(Math.round(R.outA / DT), Math.round(Math.min(R.outB, T) / DT) + 1);
      g += `<path d="${path(seg)}" fill="none" stroke="var(--yel)" stroke-width="5" stroke-linecap="round" stroke-opacity="0.8"/>`;
    }
    R.fix.forEach(q => (g += `<circle cx="${X(q)}" cy="${Y(q)}" r="2" fill="var(--blue)"/>`));
    g += `<path d="${path(pts)}" fill="none" stroke="var(--xr)" stroke-width="2"/>`;
    g += `<circle cx="${X(tr[0])}" cy="${Y(tr[0])}" r="4" fill="var(--ink)"/><circle cx="${X(pts[n])}" cy="${Y(pts[n])}" r="4" fill="var(--xr)"/>`;
    g += `<text x="10" y="${top - 4}" fill="var(--mute)" style="font-size:12px">회색: 참 경로 · 빨강: 추정 경로 · 파란 점: 카메라가 바로잡은 위치${st.cam && st.out ? " · 노랑: 카메라 가림" : ""}</text>`;
    /* 오차 그래프 */
    const gy0 = top + 12, gh = H - gy0 - 22, gx0 = 46, gw = Wd - gx0 - 12, emax = Math.max(maxE, 0.05);
    g += `<rect x="${gx0}" y="${gy0}" width="${gw}" height="${gh}" fill="none" stroke="var(--line)"/>`;
    if (st.cam && st.out) g += `<rect x="${gx0 + gw * R.outA / T}" y="${gy0}" width="${gw * (Math.min(R.outB, T) - R.outA) / T}" height="${gh}" fill="var(--yel)" fill-opacity="0.25"/>`;
    g += `<path d="${R.err.filter((_, i) => i % 5 === 0).map((e, i) => (i ? "L" : "M") + (gx0 + gw * i * 5 / n).toFixed(1) + " " + (gy0 + gh - gh * e / emax).toFixed(1)).join("")}" fill="none" stroke="var(--xr)" stroke-width="1.8"/>`;
    g += `<text x="${gx0 - 4}" y="${gy0 + 10}" fill="var(--mute)" style="font-size:11px" text-anchor="end">${fmt(emax)}</text><text x="${gx0 - 4}" y="${gy0 + gh}" fill="var(--mute)" style="font-size:11px" text-anchor="end">0</text>`;
    g += `<text x="${gx0}" y="${H - 6}" fill="var(--mute)" style="font-size:12px">위치 오차 (가로: 0~${T} s)</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  ["cam", "out", "bias"].forEach(k => btn[k].addEventListener("click", () => { st[k] = !st[k]; if (k !== "cam" && st[k]) st.cam = true; draw(); }));
  document.getElementById("reset14").addEventListener("click", () => { ids.forEach(i => (el[i].value = def[i])); st.cam = def.cam; st.out = def.out; st.bias = def.bias; draw(); });
  const roLab14 = new ResizeObserver(draw);
  roLab14.observe(s);
  draw();
}
