/* 13강 시뮬레이터: BoW 장소 인식의 점수 행렬.
   프레임 80개. 0~39는 장소 0~39를 지나고, 40~59는 장소 10~29를 다시 지나며(진짜 루프),
   60~79는 처음 가는 장소 40~59인데 그중 60~69는 장소 0~9와 단어를 공유하는 닮은 장소다.
   각 질의 프레임에서 15프레임 이전까지의 데이터베이스 중 점수 1등을 찾고,
   직전 프레임 점수로 나눈 정규화 점수가 문턱을 넘으면 루프 후보로 받아들인다 */
{
  const s = document.getElementById("svg13");
  const { store } = window.SLAM;
  const ids = ["rep13", "alias13", "thr13", "q13"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const conBtn = document.getElementById("con13"), geoBtn = document.getElementById("geo13");
  const def = { rep13: 70, alias13: 50, thr13: 0.6, q13: 45, con: true, geo: false };
  const saved = store.get("slam.lab13", null);
  let con = true, geo = false;
  if (saved) { ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; }); if (saved.con !== undefined) con = saved.con; if (saved.geo !== undefined) geo = saved.geo; }

  const NV = 600, NF = 80, NPW = 50, GAP = 15;
  const mkRand = seed => () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
  const pop = [...Array(NV)].map((_, w) => 1 / Math.pow(w + 1, 0.8));
  const popSum = pop.reduce((a, b) => a + b, 0);
  const cdf = []; pop.reduce((a, p, w) => (cdf[w] = a + p / popSum), 0);
  const draw1 = r => { const u = r(); let lo = 0, hi = NV - 1; while (lo < hi) { const m = (lo + hi) >> 1; if (cdf[m] < u) lo = m + 1; else hi = m; } return lo; };
  const sample = (r, n, avoid) => { const set = new Set(); let guard = 0; while (set.size < n && guard++ < 10000) { const w = draw1(r); if (!avoid || !avoid.has(w)) set.add(w); } return [...set]; };

  const build = (rep, alias) => {
    const r = mkRand(1313);
    const places = [];
    for (let k = 0; k < 60; k++) {          /* 이웃 장소와 75% 겹침(연속한 키프레임은 시야가 많이 겹침) */
      let words = [];
      if (k > 0 && k !== 40) { const prev = places[k - 1]; words = prev.filter(() => r() < 0.75); }
      const rest = sample(r, NPW - words.length, new Set(words));
      places.push([...words, ...rest]);
    }
    for (let i = 0; i < 10; i++) {          /* 닮은 장소: 장소 40+i가 장소 i의 단어를 alias 비율만큼 공유 */
      const src = places[i], keep = src.filter(() => r() < alias);
      const others = places[40 + i].filter(w => !keep.includes(w)).slice(0, NPW - keep.length);
      places[40 + i] = [...keep, ...others];
    }
    const placeOf = f => f < 40 ? f : f < 60 ? f - 30 : f - 20;
    const r2 = mkRand(777);
    const frames = [];
    for (let f = 0; f < NF; f++) {
      const rr = f >= 40 && f < 60 ? rep * 0.85 : rep;   /* 재방문은 시점이 조금 달라 덜 겹침 */
      const words = places[placeOf(f)].filter(() => r2() < rr);
      words.push(...sample(r2, 12));          /* 장소와 무관한 잡동사니(사람, 그림자) */
      frames.push(words);
    }
    /* TF-IDF: 전체 프레임에서 문서 빈도 */
    const df = new Float64Array(NV);
    frames.forEach(ws => new Set(ws).forEach(w => df[w]++));
    const vecs = frames.map(ws => {
      const v = new Map();
      ws.forEach(w => v.set(w, (v.get(w) || 0) + Math.log(NF / Math.max(df[w], 1)) / ws.length));
      let n = 0; v.forEach(x => (n += Math.abs(x)));
      v.forEach((x, w) => v.set(w, x / (n || 1)));
      return v;
    });
    const score = (a, b) => { let d = 0; a.forEach((x, w) => { d += Math.abs(x - (b.get(w) || 0)); }); b.forEach((x, w) => { if (!a.has(w)) d += Math.abs(x); }); return 1 - 0.5 * d; };
    const S = [...Array(NF)].map(() => new Float64Array(NF));
    for (let q = 0; q < NF; q++) for (let j = 0; j < q; j++) S[q][j] = S[j][q] = score(vecs[q], vecs[j]);
    return { S, placeOf, frames, places };
  };
  let cacheKey = "", data = null;

  const draw = () => {
    const rep = parseFloat(el.rep13.value) / 100, alias = parseFloat(el.alias13.value) / 100, thr = parseFloat(el.thr13.value), qs = parseInt(el.q13.value);
    store.set("slam.lab13", { rep13: el.rep13.value, alias13: el.alias13.value, thr13: thr, q13: qs, con, geo });
    document.getElementById("rep13o").textContent = Math.round(rep * 100) + "%";
    document.getElementById("alias13o").textContent = Math.round(alias * 100) + "%";
    document.getElementById("thr13o").textContent = thr.toFixed(2);
    document.getElementById("q13o").textContent = "#" + qs;
    conBtn.setAttribute("aria-pressed", con ? "true" : "false");
    conBtn.textContent = con ? "시간 일관성 검사 켬" : "시간 일관성 검사 끔";
    geoBtn.setAttribute("aria-pressed", geo ? "true" : "false");
    geoBtn.textContent = geo ? "기하 검증 켬" : "기하 검증 끔";
    const key = rep + "|" + alias;
    if (key !== cacheKey) { data = build(rep, alias); cacheKey = key; }
    const { S, placeOf, frames, places } = data;

    /* 질의마다 1등 후보와 정규화 점수 */
    const best = [], raw = [];
    for (let q = 0; q < NF; q++) {
      if (q < GAP + 5) { best.push(null); raw.push(false); continue; }
      let j = 0; for (let k = 1; k <= q - GAP; k++) if (S[q][k] > S[q][j]) j = k;
      const eta = S[q][j] / Math.max(S[q][q - 1], 1e-9);
      best.push({ j, sc: S[q][j], prev: S[q][q - 1], eta });
      raw.push(eta > thr);
    }
    const acc = raw.map((ok, q) => {
      if (!ok) return false;
      if (!con) return true;
      /* 직전 두 질의도 후보가 있었고, 그 후보가 지금 후보와 2프레임 안으로 이어져야 함 */
      for (const d of [1, 2]) { const b = best[q - d]; if (!b || !raw[q - d] || Math.abs(b.j - (best[q].j - d)) > 2) return false; }
      return true;
    });
    /* 기하 검증(모형): 공유 단어 가운데 같은 3D 점에서 나온 것, 즉 두 프레임이 정말 같은 장소의 단어를
       함께 본 것만 인라이어로 센다. 닮은 장소의 공유 단어는 서로 다른 3D 점이라 Sim(3) RANSAC에서 맞지 않음 */
    const inliers = q => {
      const j = best[q].j, pq = placeOf(q), pj = placeOf(j);
      if (Math.abs(pq - pj) > 1) return 0;
      const fj = new Set(frames[j]), pw = new Set(places[pq]);
      return frames[q].filter(w => fj.has(w) && pw.has(w)).length;
    };
    const MININ = 12;
    if (geo) acc.forEach((a, q) => { if (a && inliers(q) < MININ) acc[q] = false; });
    const truth = q => q >= 40 && q < 60;
    const correct = q => truth(q) && Math.abs(placeOf(best[q].j) - placeOf(q)) <= 1;
    let tp = 0, fp = 0;
    acc.forEach((a, q) => { if (a) { if (correct(q)) tp++; else fp++; } });
    document.getElementById("res13").innerHTML = `${tp}/20 <i>진짜 루프</i> · ${fp} <i>잘못된 검출</i>`;

    const b = best[qs];
    const verdict = !b ? "데이터베이스가 아직 짧음" : acc[qs] ? (correct(qs) ? "받아들임: 진짜 루프" : "받아들임: 잘못된 루프") : !raw[qs] ? "문턱 미달로 거부" : geo && inliers(qs) < MININ ? `기하 검증 실패 (인라이어 ${inliers(qs)}개 < ${MININ})` : "문턱은 넘었지만 일관성 검사에서 걸러짐";
    const what = qs < 40 ? "처음 지나는 길" : qs < 60 ? `장소 ${placeOf(qs)} 재방문 (정답 프레임 #${qs - 30})` : qs < 70 ? `닮은 장소 (원본: 장소 ${qs - 60})` : "처음 가는 장소";
    document.getElementById("mats13").innerHTML =
      `<div class="mat"><em>질의 #${qs}</em>${what}\n1등 후보 #${b ? b.j : "-"}\n${verdict}</div>` +
      `<div class="mat"><em>점수</em>s(질의, 1등) = ${b ? b.sc.toFixed(3) : "-"}\ns(질의, 직전 프레임) = ${b ? b.prev.toFixed(3) : "-"}\nη = ${b ? b.eta.toFixed(2) : "-"}  (문턱 ${thr.toFixed(2)})</div>` +
      `<div class="mat"><em>전체 결과</em>문턱 넘은 질의 ${raw.filter(Boolean).length}개\n받아들인 질의 ${tp + fp}개\n정밀도 ${tp + fp ? Math.round(tp / (tp + fp) * 100) + "%" : "-"} · 재현율 ${Math.round(tp / 20 * 100)}%</div>`;

    /* 그림: 점수 행렬 (행 = 질의, 열 = 데이터베이스) */
    const W = s.clientWidth, H = s.clientHeight;
    const size = Math.min(W - 70, H - 46), c = size / NF, ox = (W - size) / 2 + 14, oy = 16;
    let mx = 0; for (let q = GAP; q < NF; q++) for (let j = 0; j <= q - GAP; j++) mx = Math.max(mx, S[q][j]);
    let g = `<rect x="${ox}" y="${oy}" width="${size}" height="${size}" fill="none" stroke="var(--line)"/>`;
    for (let q = GAP; q < NF; q++) for (let j = 0; j <= q - GAP; j++) {
      const v = S[q][j] / mx;
      if (v > 0.12) g += `<rect x="${(ox + j * c).toFixed(1)}" y="${(oy + q * c).toFixed(1)}" width="${(c + 0.3).toFixed(1)}" height="${(c + 0.3).toFixed(1)}" fill="var(--blue)" fill-opacity="${Math.min(1, v * v * 1.1).toFixed(2)}"/>`;
    }
    g += `<line x1="${ox + 10 * c}" y1="${oy + 40 * c}" x2="${ox + 30 * c}" y2="${oy + 60 * c}" stroke="var(--mute)" stroke-dasharray="3 3"/>`;
    g += `<line x1="${ox}" y1="${oy}" x2="${ox + size}" y2="${oy + size}" stroke="var(--line)"/>`;
    acc.forEach((a, q) => { if (a) { const j = best[q].j; g += `<circle cx="${ox + (j + 0.5) * c}" cy="${oy + (q + 0.5) * c}" r="${Math.max(3, c * 0.75)}" fill="none" stroke="${correct(q) ? "var(--yg)" : "var(--xr)"}" stroke-width="2.2"/>`; } });
    g += `<rect x="${ox - 2}" y="${oy + qs * c}" width="${size + 4}" height="${c}" fill="none" stroke="var(--yel)" stroke-width="1.5"/>`;
    g += `<text x="${ox}" y="${oy + size + 14}" fill="var(--mute)" style="font-size:12px">데이터베이스 프레임 →</text>`;
    g += `<text x="${ox - 8}" y="${oy + 10}" fill="var(--mute)" style="font-size:12px" text-anchor="end">질의</text><text x="${ox - 8}" y="${oy + 24}" fill="var(--mute)" style="font-size:12px" text-anchor="end">↓</text>`;
    g += `<text x="${ox}" y="${oy + size + 30}" fill="var(--mute)" style="font-size:12px">진할수록 BoW 점수가 높음 · 점선: 진짜 루프 위치 · 초록 원: 맞게 받아들인 루프 · 빨간 원: 잘못 받아들인 루프 · 노란 줄: 살펴볼 질의</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  conBtn.addEventListener("click", () => { con = !con; draw(); });
  geoBtn.addEventListener("click", () => { geo = !geo; draw(); });
  document.getElementById("loose13").addEventListener("click", () => { el.thr13.value = 0.4; con = false; geo = false; draw(); });
  document.getElementById("reset13").addEventListener("click", () => { ids.forEach(i => (el[i].value = def[i])); con = def.con; geo = def.geo; draw(); });
  const roLab13 = new ResizeObserver(draw);
  roLab13.observe(s);
  draw();
}
