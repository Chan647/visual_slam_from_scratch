/* 4강 시뮬레이터: 2차원 가우시안 두 개(사전 분포와 측정)를 곱해 사후 분포를 구함.
   정보 형태 Σ = (Σ1⁻¹ + Σ2⁻¹)⁻¹, μ = Σ(Σ1⁻¹μ1 + Σ2⁻¹μ2)와 칼만 이득 K = Σ1(Σ1 + Σ2)⁻¹을 함께 보여 줌 */
{
  const s = document.getElementById("svg4");
  const { store } = window.SLAM;
  const ids = ["mx", "my", "sa", "sb", "ang"], el = {};
  ids.forEach(i => (el[i] = document.getElementById(i)));
  const def = { mx: 1.2, my: 0.8, sa: 0.5, sb: 1.6, ang: 10 };
  const saved = store.get("slam.lab4", null);
  if (saved) ids.forEach(i => { if (saved[i] !== undefined) el[i].value = saved[i]; });
  const D = Math.PI / 180;
  const z0 = v => (Math.abs(v) < 0.0005 ? 0 : v);
  const f3 = v => z0(v).toFixed(3);
  const f2 = v => z0(v).toFixed(2);

  /* 2×2 행렬 도우미: [[a, b], [c, d]] */
  const mul = (A, B) => [[A[0][0] * B[0][0] + A[0][1] * B[1][0], A[0][0] * B[0][1] + A[0][1] * B[1][1]],
                         [A[1][0] * B[0][0] + A[1][1] * B[1][0], A[1][0] * B[0][1] + A[1][1] * B[1][1]]];
  const add = (A, B) => [[A[0][0] + B[0][0], A[0][1] + B[0][1]], [A[1][0] + B[1][0], A[1][1] + B[1][1]]];
  const inv = A => { const d = A[0][0] * A[1][1] - A[0][1] * A[1][0]; return [[A[1][1] / d, -A[0][1] / d], [-A[1][0] / d, A[0][0] / d]]; };
  const mv = (A, v) => [A[0][0] * v[0] + A[0][1] * v[1], A[1][0] * v[0] + A[1][1] * v[1]];
  const tr = A => [[A[0][0], A[1][0]], [A[0][1], A[1][1]]];
  const cov = (sa, sb, a) => { const c = Math.cos(a), si = Math.sin(a), R = [[c, -si], [si, c]]; return mul(mul(R, [[sa * sa, 0], [0, sb * sb]]), tr(R)); };
  /* 대칭 2×2의 고윳값과 큰 고유벡터의 각도 */
  const eig = S => {
    const a = S[0][0], b = S[0][1], d = S[1][1], m = (a + d) / 2, r = Math.sqrt(((a - d) / 2) ** 2 + b * b);
    return { l1: m + r, l2: Math.max(m - r, 1e-12), th: 0.5 * Math.atan2(2 * b, a - d) };
  };

  const mu1 = [0, 0], S1 = cov(1.8, 0.6, 25 * D);   /* 사전 분포는 고정 */

  const mat = (sub, rows) => `<div class="mat"><em>${sub}</em>${rows.join("\n")}</div>`;
  const row = r => "[ " + r.map(x => f3(x).padStart(6)).join(" ") + " ]";

  const draw = () => {
    const v = {}; ids.forEach(i => (v[i] = parseFloat(el[i].value)));
    store.set("slam.lab4", v);
    document.getElementById("mxo").textContent = v.mx.toFixed(2);
    document.getElementById("myo").textContent = v.my.toFixed(2);
    document.getElementById("sao").textContent = v.sa.toFixed(2);
    document.getElementById("sbo").textContent = v.sb.toFixed(2);
    document.getElementById("ango").textContent = v.ang + "°";

    const mu2 = [v.mx, v.my], S2 = cov(v.sa, v.sb, v.ang * D);
    const I1 = inv(S1), I2 = inv(S2), S = inv(add(I1, I2));
    const a1 = mv(I1, mu1), a2 = mv(I2, mu2), mu = mv(S, [a1[0] + a2[0], a1[1] + a2[1]]);
    const K = mul(S1, inv(add(S1, S2)));
    const inn = [mu2[0] - mu1[0], mu2[1] - mu1[1]], Sinn = add(S1, S2), Si = inv(Sinn);
    const d2 = inn[0] * (Si[0][0] * inn[0] + Si[0][1] * inn[1]) + inn[1] * (Si[1][0] * inn[0] + Si[1][1] * inn[1]);
    const det = A => A[0][0] * A[1][1] - A[0][1] * A[1][0];
    const shrink = Math.sqrt(det(S) / det(S1));

    document.getElementById("pout").innerHTML = `<i>μ = (${f2(mu[0])}, ${f2(mu[1])})</i>`;
    const gate = document.getElementById("gate");
    gate.textContent = d2 < 5.991
      ? `혁신의 마할라노비스 거리 제곱 ${d2.toFixed(2)} < 5.99: 95% 게이트 안쪽이라 받아들임.`
      : `혁신의 마할라노비스 거리 제곱 ${d2.toFixed(2)} ≥ 5.99: 95% 게이트 밖이라 이상치로 의심함.`;

    document.getElementById("mats4").innerHTML =
      mat("Σ₁ 사전 (파랑)", S1.map(row)) +
      mat("Σ₂ 측정 (빨강)", S2.map(row)) +
      mat("K = Σ₁(Σ₁ + Σ₂)⁻¹", K.map(row)) +
      mat("Σ 사후 (노랑)", [...S.map(row), `넓이 비율 √(|Σ|/|Σ₁|) = ${shrink.toFixed(2)}`]);

    /* 화면: −4.5 ~ 4.5 m 정사각 영역 */
    const W = s.clientWidth, H = s.clientHeight, span = 9, k = Math.min(W, H) / span;
    const X = x => W / 2 + k * x, Y = y => H / 2 - k * y;
    let g = "";
    for (let i = -6; i <= 6; i++) {
      g += `<line x1="${X(i)}" y1="0" x2="${X(i)}" y2="${H}" stroke="var(--line)"/>`;
      g += `<line x1="0" y1="${Y(i)}" x2="${W}" y2="${Y(i)}" stroke="var(--line)"/>`;
    }
    g += `<line x1="${X(-6)}" y1="${Y(0)}" x2="${X(6)}" y2="${Y(0)}" stroke="var(--mute)" stroke-dasharray="4 4"/>`;
    g += `<line x1="${X(0)}" y1="${Y(-6)}" x2="${X(0)}" y2="${Y(6)}" stroke="var(--mute)" stroke-dasharray="4 4"/>`;

    const ell = (m, Sg, scale, col, fill, w, dash) => {
      const e = eig(Sg);
      return `<ellipse cx="${X(m[0])}" cy="${Y(m[1])}" rx="${k * scale * Math.sqrt(e.l1)}" ry="${k * scale * Math.sqrt(e.l2)}" transform="rotate(${-e.th / D} ${X(m[0])} ${Y(m[1])})" fill="${fill}" stroke="${col}" stroke-width="${w}"${dash ? ' stroke-dasharray="6 5"' : ""}/>`;
    };
    const c95 = Math.sqrt(5.991);
    g += ell(mu1, S1, c95, "var(--blue)", "none", 1.5, true) + ell(mu1, S1, 1, "var(--blue)", "none", 2.5);
    g += ell(mu2, S2, c95, "var(--xr)", "none", 1.5, true) + ell(mu2, S2, 1, "var(--xr)", "none", 2.5);
    g += ell(mu, S, c95, "#c9a800", "none", 1.5, true) + ell(mu, S, 1, "#111", "rgba(255,230,0,.55)", 2);
    const dot = (m, col, r) => `<circle cx="${X(m[0])}" cy="${Y(m[1])}" r="${r}" fill="${col}"/>`;
    g += dot(mu1, "var(--blue)", 5) + dot(mu2, "var(--xr)", 5) + dot(mu, "var(--ink)", 5);
    /* 칼만 갱신: 사전 평균에서 K·혁신만큼 이동 */
    g += `<line x1="${X(mu1[0])}" y1="${Y(mu1[1])}" x2="${X(mu2[0])}" y2="${Y(mu2[1])}" stroke="var(--mute)" stroke-dasharray="2 4"/>`;
    g += `<line x1="${X(mu1[0])}" y1="${Y(mu1[1])}" x2="${X(mu[0])}" y2="${Y(mu[1])}" stroke="var(--ink)" stroke-width="2.5"/>`;
    g += `<text x="${X(mu1[0]) - 8}" y="${Y(mu1[1]) + 20}" text-anchor="end" fill="var(--blue)">사전 μ₁</text>`;
    g += `<text x="${X(mu2[0]) + 8}" y="${Y(mu2[1]) - 8}" fill="var(--xr)">측정 μ₂</text>`;
    g += `<text x="${X(mu[0]) + 8}" y="${Y(mu[1]) + 18}" style="font-weight:700">사후 μ</text>`;
    g += `<text x="12" y="22" fill="var(--mute)">격자 1칸 = 1 m · 실선 1σ, 점선 95%</text>`;
    s.innerHTML = g;
  };

  ids.forEach(i => el[i].addEventListener("input", draw));
  const set = o => { ids.forEach(i => (el[i].value = o[i])); draw(); };
  document.getElementById("reset4").addEventListener("click", () => set(def));
  document.getElementById("sharp4").addEventListener("click", () => set({ mx: 1.2, my: 0.8, sa: 0.2, sb: 0.2, ang: 0 }));
  document.getElementById("cross4").addEventListener("click", () => set({ mx: 0.5, my: 0.5, sa: 0.4, sb: 2.4, ang: 25 }));
  document.getElementById("far4").addEventListener("click", () => set({ mx: -2.6, my: 2.6, sa: 0.5, sb: 0.5, ang: 0 }));
  const roLab4 = new ResizeObserver(draw);
  roLab4.observe(s);
  draw();
}
