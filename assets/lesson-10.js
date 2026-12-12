/* 10강 시뮬레이터: 번들 조정의 희소 구조.
   카메라 m대가 한 줄로 움직이며 점 n개를 보고, 각 점은 연속한 카메라 w대에서 관측된다고 둠.
   야코비안 J, 정규 방정식 행렬 H = JᵀJ, 슈어 보수 S의 0이 아닌 블록을 그림 */
{
  const s = document.getElementById("svg10");
  const { store } = window.SLAM;
  const ids = ["m10", "n10", "w10"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const fixBtn = document.getElementById("fix10");
  const def = { m10: 5, n10: 16, w10: 3, fix: false };
  const saved = store.get("slam.lab10", null);
  let fix = false;
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); fix = !!saved.fix; }

  const draw = () => {
    let m = parseInt(el.m10.value), n = parseInt(el.n10.value), w = parseInt(el.w10.value);
    if (w > m) { w = m; el.w10.value = m; }
    store.set("slam.lab10", { m10: m, n10: n, w10: w, fix });
    document.getElementById("m10o").textContent = m + "대";
    document.getElementById("n10o").textContent = n + "개";
    document.getElementById("w10o").textContent = w + "대";
    fixBtn.setAttribute("aria-pressed", fix ? "true" : "false");

    /* 가시성: 점 j는 카메라 st[j] .. st[j]+w-1 에서 보임 */
    const st = [...Array(n)].map((_, j) => Math.min(m - w, Math.floor(j * (m - w + 1) / n)));
    const obs = [];
    for (let j = 0; j < n; j++) for (let i = st[j]; i < st[j] + w; i++) obs.push([i, j]);
    obs.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const free = [...Array(m).keys()].filter(i => !(fix && i === 0));
    const mc = free.length, N = 6 * mc + 3 * n;
    /* S의 블록: 두 카메라가 점을 하나라도 함께 보면 0이 아님 */
    const share = [...Array(m)].map(() => Array(m).fill(false));
    for (let j = 0; j < n; j++) for (let a = st[j]; a < st[j] + w; a++) for (let b = st[j]; b < st[j] + w; b++) share[a][b] = true;
    /* 0 아닌 원소 수 */
    const nnzH = mc * 36 + n * 9 + 2 * obs.filter(o => free.includes(o[0])).length * 18;
    const ratio = nnzH / (N * N) * 100;
    const denseF = N ** 3 / 3;
    const schurF = n * 27 + n * (w * w) * 6 * 6 * 3 + (6 * mc) ** 3 / 3;   /* H_pp 역행렬 + S 조립 + S 풀기 */
    document.getElementById("res10").innerHTML = `${ratio.toFixed(1)}% <i>H에서 0이 아닌 원소</i>`;
    const fmt = x => (x >= 1e6 ? (x / 1e6).toFixed(2) + "M" : x >= 1e3 ? (x / 1e3).toFixed(1) + "k" : x.toFixed(0));
    document.getElementById("mats10").innerHTML =
      `<div class="mat"><em>크기</em>관측 ${obs.length}개 → 잔차 ${2 * obs.length}개\n변수 6·${mc} + 3·${n} = ${N}개${fix ? "\n(카메라 0 고정)" : "\n(고정 없음: 게이지 7자유도 남음)"}</div>` +
      `<div class="mat"><em>풀이에 드는 곱셈 수 (대략)</em>H를 그대로 콜레스키 ${fmt(denseF)}\n슈어 보수 ${fmt(schurF)}\n→ 약 ${(denseF / schurF).toFixed(1)}배</div>` +
      `<div class="mat"><em>S = H_cc − H_cp H_pp⁻¹ H_pc</em>크기 ${6 * mc}×${6 * mc}\n카메라 쌍 중 점을 함께 본 비율\n${(share.flat().filter(Boolean).length / (m * m) * 100).toFixed(0)}%</div>`;

    const W = s.clientWidth, H = s.clientHeight, top = 26, gap = 22;
    const avail = W - 3 * gap;
    /* 세 그림의 가로폭: J(가로 N, 세로 2·관측), H(N×N), S(6m×6m) */
    const hJ = 2 * obs.length;
    const scale = Math.min((avail * 0.36) / N, (H - top - 30) / Math.max(hJ, N));
    const sx = gap, hx = sx + N * scale + gap;
    const ss = Math.min((W - (hx + N * scale + gap) - gap) / (6 * mc), (H - top - 30) / (6 * mc));
    const sxS = hx + N * scale + gap;
    const colOf = i => 6 * free.indexOf(i), colP = j => 6 * mc + 3 * j;
    let g = "";
    const box = (x, y, w_, h_, fill, op = 1) => `<rect x="${x}" y="${y}" width="${w_}" height="${h_}" fill="${fill}" fill-opacity="${op}"/>`;
    /* J */
    g += `<text x="${sx}" y="${top - 10}">야코비안 J</text>`;
    g += `<rect x="${sx}" y="${top}" width="${N * scale}" height="${hJ * scale}" fill="var(--plane)" stroke="var(--line)"/>`;
    obs.forEach(([i, j], r) => {
      const y = top + 2 * r * scale;
      if (free.includes(i)) g += box(sx + colOf(i) * scale, y, 6 * scale, 2 * scale, "var(--yel)");
      g += box(sx + colP(j) * scale, y, 3 * scale, 2 * scale, "var(--blue)");
    });
    g += `<line x1="${sx + 6 * mc * scale}" y1="${top}" x2="${sx + 6 * mc * scale}" y2="${top + hJ * scale}" stroke="var(--ink)" stroke-dasharray="3 3"/>`;
    /* H */
    g += `<text x="${hx}" y="${top - 10}">H = JᵀJ</text>`;
    g += `<rect x="${hx}" y="${top}" width="${N * scale}" height="${N * scale}" fill="var(--plane)" stroke="var(--line)"/>`;
    free.forEach(i => (g += box(hx + colOf(i) * scale, top + colOf(i) * scale, 6 * scale, 6 * scale, "var(--yel)")));
    for (let j = 0; j < n; j++) g += box(hx + colP(j) * scale, top + colP(j) * scale, 3 * scale, 3 * scale, "var(--blue)");
    obs.forEach(([i, j]) => {
      if (!free.includes(i)) return;
      g += box(hx + colP(j) * scale, top + colOf(i) * scale, 3 * scale, 6 * scale, "var(--xr)", 0.75);
      g += box(hx + colOf(i) * scale, top + colP(j) * scale, 6 * scale, 3 * scale, "var(--xr)", 0.75);
    });
    const c = 6 * mc * scale;
    g += `<line x1="${hx + c}" y1="${top}" x2="${hx + c}" y2="${top + N * scale}" stroke="var(--ink)" stroke-dasharray="3 3"/><line x1="${hx}" y1="${top + c}" x2="${hx + N * scale}" y2="${top + c}" stroke="var(--ink)" stroke-dasharray="3 3"/>`;
    /* S */
    if (ss > 0.5) {
      g += `<text x="${sxS}" y="${top - 10}">슈어 보수 S</text>`;
      g += `<rect x="${sxS}" y="${top}" width="${6 * mc * ss}" height="${6 * mc * ss}" fill="var(--plane)" stroke="var(--line)"/>`;
      free.forEach((a, ka) => free.forEach((b, kb) => { if (share[a][b]) g += box(sxS + 6 * kb * ss, top + 6 * ka * ss, 6 * ss, 6 * ss, a === b ? "var(--yel)" : "var(--xr)", a === b ? 1 : 0.75); }));
    }
    g += `<text x="${gap}" y="${H - 8}" fill="var(--mute)" style="font-size:12px">노랑 카메라 블록 · 파랑 점 블록 · 빨강 카메라-점 결합 · 점선 왼쪽/위가 카메라 변수</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => (el[i].value = o[i])); if (o.fix !== undefined) fix = o.fix; draw(); };
  fixBtn.addEventListener("click", () => { fix = !fix; draw(); });
  document.getElementById("win10").addEventListener("click", () => set({ m10: 8, n10: 30, w10: 3 }));
  document.getElementById("all10").addEventListener("click", () => set({ m10: 8, n10: 30, w10: 8 }));
  document.getElementById("reset10").addEventListener("click", () => set(def));
  const roLab10 = new ResizeObserver(draw);
  roLab10.observe(s);
  draw();
}
