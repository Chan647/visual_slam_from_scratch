/* 7강 시뮬레이터: 이진 디스크립터 매칭.
   두 이미지에서 같은 랜드마크 40개와 서로 무관한 잡동사니 점들을 만들고,
   256비트 디스크립터의 해밍 거리로 최근접 매칭을 한 뒤 비율 검사와 양방향 검사의 효과를 봄 */
{
  const s = document.getElementById("svg7");
  const { store } = window.SLAM;
  const ids = ["noise7", "ratio7", "maxd7", "rep7"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const crossBtn = document.getElementById("cross7");
  const def = { noise7: 0.12, ratio7: 1, maxd7: 128, rep7: 0.3, cross: false };
  const saved = store.get("slam.lab7", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });
  let cross = saved && saved.cross !== undefined ? saved.cross : def.cross;

  /* 재현 가능한 난수 */
  const rng = seed => () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
  const NL = 40, NC = 18, NB = 256;
  const base = (() => {
    const r = rng(11), pts = [], A = [], B = [];
    for (let i = 0; i < NL; i++) pts.push([0.08 + 0.84 * r(), 0.1 + 0.8 * r()]);
    const ang = 0.35, sc = 1.05;
    pts.forEach(p => {
      A.push(p);
      const x = p[0] - 0.5, y = p[1] - 0.5;
      B.push([0.5 + sc * (Math.cos(ang) * x - Math.sin(ang) * y) + 0.03, 0.5 + sc * (Math.sin(ang) * x + Math.cos(ang) * y) - 0.02]);
    });
    const clutA = [], clutB = [];
    for (let i = 0; i < NC; i++) { clutA.push([0.05 + 0.9 * r(), 0.08 + 0.84 * r()]); clutB.push([0.05 + 0.9 * r(), 0.08 + 0.84 * r()]); }
    /* 디스크립터 원형: 4개씩 묶은 무리는 서로 닮은 원형을 공유할 수 있음(반복 무늬) */
    const proto = [], group = [];
    for (let g = 0; g < NL / 4; g++) { const b = []; for (let k = 0; k < NB; k++) b.push(r() < 0.5 ? 1 : 0); group.push(b); }
    const own = [];
    for (let i = 0; i < NL + 2 * NC; i++) { const b = []; for (let k = 0; k < NB; k++) b.push(r() < 0.5 ? 1 : 0); own.push(b); }
    const u = []; for (let i = 0; i < (NL + 2 * NC) * NB * 2; i++) u.push(r());
    return { A, B, clutA, clutB, group, own, u };
  })();

  const draw = () => {
    const v = {};
    ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    v.cross = cross;
    store.set("slam.lab7", v);
    crossBtn.setAttribute("aria-pressed", cross ? "true" : "false");
    document.getElementById("noise7o").textContent = (v.noise7 * 100).toFixed(0) + "%";
    document.getElementById("ratio7o").textContent = v.ratio7 >= 1 ? "끔" : v.ratio7.toFixed(2);
    document.getElementById("maxd7o").textContent = v.maxd7.toFixed(0);
    document.getElementById("rep7o").textContent = (v.rep7 * 100).toFixed(0) + "%";

    /* 랜드마크 i의 원형 = (1 − rep)는 자기 고유 비트, rep는 무리 공통 비트 */
    let ui = 0;
    const flip = bits => bits.map(b => (base.u[ui++ % base.u.length] < v.noise7 ? 1 - b : b));
    const protoOf = i => base.own[i].map((b, k) => ((k / NB) < v.rep7 ? base.group[Math.floor(i / 4)][k] : b));
    const DA = [], DB = [];
    for (let i = 0; i < NL; i++) { const p = protoOf(i); DA.push(flip(p)); DB.push(flip(p)); }
    for (let i = 0; i < NC; i++) { DA.push(flip(base.own[NL + i])); DB.push(flip(base.own[NL + NC + i])); }
    const PA = base.A.concat(base.clutA), PB = base.B.concat(base.clutB);
    const ham = (a, b) => { let d = 0; for (let k = 0; k < NB; k++) d += a[k] !== b[k]; return d; };
    const Dm = DA.map(a => DB.map(b => ham(a, b)));
    const best = Dm.map(row => {
      let j1 = -1, d1 = 1e9, d2 = 1e9;
      row.forEach((d, j) => { if (d < d1) { d2 = d1; d1 = d; j1 = j; } else if (d < d2) d2 = d; });
      return { j: j1, d1, d2 };
    });
    const bestB = DB.map((_, j) => { let i1 = -1, d1 = 1e9; Dm.forEach((row, i) => { if (row[j] < d1) { d1 = row[j]; i1 = i; } }); return i1; });
    const M = [];
    best.forEach((b, i) => {
      if (b.d1 > v.maxd7) return;
      if (v.ratio7 < 1 && !(b.d1 < v.ratio7 * b.d2)) return;
      if (cross && bestB[b.j] !== i) return;
      M.push({ i, j: b.j, d: b.d1, ok: i < NL && b.j === i });
    });
    const good = M.filter(m => m.ok).length, bad = M.length - good;
    const prec = M.length ? good / M.length : 0, rec = good / NL;
    document.getElementById("res7").innerHTML = `${good} <i>정답</i> ${bad} <i>오답</i>`;
    const avg = arr => (arr.length ? (arr.reduce((a, b) => a + b, 0) / arr.length).toFixed(0) : "-");
    const dTrue = []; for (let i = 0; i < NL; i++) dTrue.push(Dm[i][i]);
    const dOther = []; for (let i = 0; i < NL; i++) for (let j = 0; j < NL; j++) if (i !== j && Math.floor(i / 4) === Math.floor(j / 4)) dOther.push(Dm[i][j]);
    const dRand = []; for (let i = 0; i < NL; i++) for (let j = NL; j < NL + NC; j++) dRand.push(Dm[i][j]);
    document.getElementById("mats7").innerHTML =
      `<div class="mat"><em>매칭 결과</em>채택 ${M.length}개\n정밀도 ${(prec * 100).toFixed(0)}%  (채택 중 정답)\n재현율 ${(rec * 100).toFixed(0)}%  (40개 중 찾은 정답)</div>` +
      `<div class="mat"><em>해밍 거리 평균 (256비트)</em>같은 점끼리 ${avg(dTrue)}\n같은 무늬의 다른 점 ${avg(dOther)}\n무관한 점 ${avg(dRand)}</div>` +
      `<div class="mat"><em>적용한 검사</em>최대 거리 ${v.maxd7.toFixed(0)}\n비율 검사 ${v.ratio7 >= 1 ? "끔" : v.ratio7.toFixed(2)}\n양방향 검사 ${cross ? "켬" : "끔"}</div>`;

    const W = s.clientWidth, H = s.clientHeight, gap = 16;
    const bw = (W - gap - 24) / 2, bh = Math.min(H - 60, bw * 0.75), top = 36;
    const L = p => [12 + p[0] * bw, top + p[1] * bh], R = p => [12 + bw + gap + p[0] * bw, top + p[1] * bh];
    let g = "";
    g += `<rect x="12" y="${top}" width="${bw}" height="${bh}" fill="var(--plane)" stroke="var(--line)"/>`;
    g += `<rect x="${12 + bw + gap}" y="${top}" width="${bw}" height="${bh}" fill="var(--plane)" stroke="var(--line)"/>`;
    g += `<text x="14" y="${top - 10}">이미지 A</text><text x="${14 + bw + gap}" y="${top - 10}">이미지 B (20° 회전, 1.05배)</text>`;
    M.forEach(m => {
      const a = L(PA[m.i]), b = R(PB[m.j]);
      g += `<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}" stroke="${m.ok ? "var(--yg)" : "var(--xr)"}" stroke-width="${m.ok ? 1.4 : 2}" opacity="${m.ok ? 0.75 : 0.9}"/>`;
    });
    const dot = (p, col, sq) => sq ? `<rect x="${p[0] - 3.5}" y="${p[1] - 3.5}" width="7" height="7" fill="${col}"/>` : `<circle cx="${p[0]}" cy="${p[1]}" r="3.6" fill="${col}"/>`;
    for (let i = 0; i < NL + NC; i++) { g += dot(L(PA[i]), i < NL ? "var(--ink)" : "var(--mute)", i >= NL); g += dot(R(PB[i]), i < NL ? "var(--ink)" : "var(--mute)", i >= NL); }
    g += `<text x="12" y="${top + bh + 22}" fill="var(--mute)">초록 정답 매칭 · 빨강 오답 · 검은 원 두 장 모두에 있는 점 · 회색 네모 한 장에만 있는 점</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  crossBtn.addEventListener("click", () => { cross = !cross; draw(); });
  const set = o => { ids.forEach(i => (el[i].value = o[i])); cross = o.cross; draw(); };
  document.getElementById("reset7").addEventListener("click", () => set(def));
  document.getElementById("clean7").addEventListener("click", () => set({ noise7: 0.12, ratio7: 0.8, maxd7: 64, rep7: 0.3, cross: true }));
  document.getElementById("hard7").addEventListener("click", () => set({ noise7: 0.22, ratio7: 1, maxd7: 128, rep7: 0.85, cross: false }));
  const roLab7 = new ResizeObserver(draw);
  roLab7.observe(s);
  draw();
}
