/**
 * 张俊豪 · 嵌入式作品集交互脚本
 * 1. 双模式交互式工程示波器：
 *    - 模式 A：60GHz 雷达体征 & 非对称双尺度 EMA + 睡眠/起夜状态机实时演示
 *    - 模式 B：20kHz / 11-bit 冷暖双路 180° 错相 LEDC PWM 实时波形与削峰验证
 * 2. 智能实拍照片无缝接管：
 *    - 自动探测 images/ 目录下的成品与主板照片；有图自动覆盖默认矢量工程图并激活灯箱放大；
 *      无图时静默展示精致矢量工程图，保证离线 file:// 与 GitHub Pages 零破图、零报错。
 */

(function () {
  "use strict";

  /* ==================== 1. 智能实拍图探测与灯箱 ==================== */
  const lightbox = document.getElementById("lightbox");
  const lightboxImg = document.getElementById("lightboxImg");
  const lightboxCap = document.getElementById("lightboxCap");
  const lightboxClose = document.getElementById("lightboxClose");

  function openLightbox(src, caption) {
    if (!lightbox || !lightboxImg) return;
    lightboxImg.src = src;
    lightboxCap.textContent = caption || "";
    lightbox.classList.add("open");
  }

  function closeLightbox() {
    if (!lightbox) return;
    lightbox.classList.remove("open");
  }

  if (lightbox) {
    lightbox.addEventListener("click", (e) => {
      if (e.target === lightbox) closeLightbox();
    });
  }
  if (lightboxClose) lightboxClose.addEventListener("click", closeLightbox);
  window.addEventListener("keydown", (e) => {
    if (e.key === "Escape") closeLightbox();
  });

  // 自动检查所有声明了 data-photo-src 的展位（支持按顺序尝试 .jpg / .png / .webp）
  document.querySelectorAll(".media-slot[data-photo-base]").forEach((slot) => {
    const base = slot.getAttribute("data-photo-base");
    const caption = slot.getAttribute("data-caption") || "";
    const imgEl = slot.querySelector("img.real-photo");
    const tagEl = slot.querySelector(".media-tag");
    if (!base || !imgEl) return;

    const exts = [".jpg", ".jpeg", ".png", ".webp"];
    let idx = 0;

    function tryNext() {
      if (idx >= exts.length) return;
      const candidate = base + exts[idx++];
      const probe = new Image();
      probe.onload = function () {
        imgEl.src = candidate;
        imgEl.alt = caption;
        slot.classList.add("has-photo");
        if (tagEl) tagEl.textContent = "实拍高清图 · 点击放大";
        imgEl.addEventListener("click", () => openLightbox(candidate, caption));
      };
      probe.onerror = tryNext;
      probe.src = candidate;
    }

    tryNext();
  });

  /* ==================== 2. 交互式嵌入式示波器台 ==================== */
  const canvas = document.getElementById("scopeCanvas");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");

  const tabRadar = document.getElementById("tabRadar");
  const tabPwm = document.getElementById("tabPwm");
  const radarControls = document.getElementById("radarControls");
  const pwmControls = document.getElementById("pwmControls");
  const scopeBadge = document.getElementById("scopeBadge");
  const scopeReadout = document.getElementById("scopeReadout");

  // 雷达模拟状态
  let mode = "radar"; // 'radar' | 'pwm'
  const N = 160;
  const rawBuf = new Array(N).fill(3.2);
  const awakeEmaBuf = new Array(N).fill(3.2);
  const sleepEmaBuf = new Array(N).fill(3.4);

  let awakeEma = 3.2;
  let sleepEma = 3.4;
  let tick = 0;
  let burstType = "calm"; // 'calm' | 'turn' | 'getup'
  let burstRemaining = 0;
  let currentStage = "S2 浅睡稳态";
  let nightState = "kIdle";

  // PWM 模拟状态（20kHz, 11-bit = 2048, hpoint = 1024）
  let pwmBrightness = 65; // 5 ~ 100%
  let pwmWarmMix = 60; // 0(纯冷) ~ 100(纯暖)
  let pwmPhaseShift = true; // true = 180° 错相 (hpoint=1024)
  let pwmPhaseAnim = 0;

  function setMode(next) {
    mode = next;
    tabRadar.classList.toggle("active", mode === "radar");
    tabPwm.classList.toggle("active", mode === "pwm");
    radarControls.style.display = mode === "radar" ? "block" : "none";
    pwmControls.style.display = mode === "pwm" ? "block" : "none";
    scopeBadge.textContent =
      mode === "radar" ? "60GHz RADAR · 1Hz EMA" : "LEDC 20kHz · 11-BIT PWM";
    updateReadout();
    drawFrame();
  }

  tabRadar.addEventListener("click", () => setMode("radar"));
  tabPwm.addEventListener("click", () => setMode("pwm"));

  document.getElementById("btnCalm").addEventListener("click", () => {
    burstType = "calm";
    burstRemaining = 0;
    currentStage = "S2 浅睡稳态（呼吸包络平滑）";
    nightState = "kIdle";
    updateReadout();
  });

  document.getElementById("btnTurn").addEventListener("click", () => {
    burstType = "turn";
    burstRemaining = 12;
    currentStage = "短翻身余波减免（≤5s 免扣净安静）";
    nightState = "kIdle";
    updateReadout();
  });

  document.getElementById("btnGetup").addEventListener("click", () => {
    burstType = "getup";
    burstRemaining = 26;
    currentStage = "离床起身检测（DP11=1→0 确认）";
    nightState = "kProbe → kHold (5%最暖微光)";
    updateReadout();
  });

  const sliderBright = document.getElementById("sliderBright");
  const sliderWarm = document.getElementById("sliderWarm");
  const valBright = document.getElementById("valBright");
  const valWarm = document.getElementById("valWarm");
  const btnTogglePhase = document.getElementById("btnTogglePhase");

  sliderBright.addEventListener("input", () => {
    pwmBrightness = Number(sliderBright.value);
    valBright.textContent = pwmBrightness + "%";
    updateReadout();
  });

  sliderWarm.addEventListener("input", () => {
    pwmWarmMix = Number(sliderWarm.value);
    valWarm.textContent = pwmWarmMix + "%";
    updateReadout();
  });

  btnTogglePhase.addEventListener("click", () => {
    pwmPhaseShift = !pwmPhaseShift;
    btnTogglePhase.textContent = pwmPhaseShift
      ? "当前：180° 错相 (hpoint=1024)"
      : "当前：同相叠加 (hpoint=0)";
    updateReadout();
  });

  function updateReadout() {
    if (mode === "radar") {
      scopeReadout.innerHTML =
        `<span>状态机：<strong>${currentStage}</strong></span>` +
        `<span>起夜链路：<strong>${nightState}</strong></span>` +
        `<span>moveAwakeEMA(α=0.3)：<strong>${awakeEma.toFixed(1)}</strong></span>` +
        `<span>moveSleepEMA(α=0.01)：<strong>${sleepEma.toFixed(1)}</strong></span>`;
    } else {
      const totalDuty = Math.round((pwmBrightness / 100) * 2048);
      const warmDuty = Math.round((totalDuty * pwmWarmMix) / 100);
      const coldDuty = totalDuty - warmDuty;
      const overlap = pwmPhaseShift
        ? Math.max(0, warmDuty + coldDuty - 1024)
        : Math.min(warmDuty, coldDuty);
      const peakRatio = pwmPhaseShift
        ? overlap > 0
          ? "中低重叠（削峰显著）"
          : "零重叠（瞬态纹波减半）"
        : "双路同步拉流（峰值电流叠加）";
      scopeReadout.innerHTML =
        `<span>暖路 CH2：<strong>${warmDuty}/2048</strong></span>` +
        `<span>冷路 CH3：<strong>${coldDuty}/2048</strong></span>` +
        `<span>电源瞬态评估：<strong>${peakRatio}</strong></span>`;
    }
  }

  function stepRadar() {
    tick++;
    let raw = 2.6 + Math.sin(tick * 0.14) * 0.9 + (Math.random() - 0.5) * 1.1;

    if (burstRemaining > 0) {
      if (burstType === "turn") {
        // 模拟短翻身尖峰 + 快速回落
        raw = burstRemaining > 6 ? 24 + Math.random() * 14 : 4.2 + Math.random() * 2;
      } else if (burstType === "getup") {
        // 模拟高体动持续起夜触发
        raw = 48 + Math.random() * 24;
      }
      burstRemaining--;
      if (burstRemaining === 0 && burstType === "turn") {
        currentStage = "余波回静 · 恢复 S2 助眠";
      } else if (burstRemaining === 0 && burstType === "getup") {
        currentStage = "回床静止确认 · 20s 缓动渐灭";
        nightState = "kReturning → kIdle";
      }
    }

    raw = Math.max(0.5, Math.min(82, raw));
    awakeEma = 0.3 * raw + 0.7 * awakeEma;
    sleepEma = 0.025 * raw + 0.975 * sleepEma;

    rawBuf.push(raw);
    rawBuf.shift();
    awakeEmaBuf.push(awakeEma);
    awakeEmaBuf.shift();
    sleepEmaBuf.push(sleepEma);
    sleepEmaBuf.shift();

    if (tick % 4 === 0) updateReadout();
  }

  function resizeCanvas() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  function drawGrid(w, h) {
    ctx.fillStyle = "#070b12";
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = "rgba(34, 48, 71, 0.55)";
    ctx.lineWidth = 1;
    const cols = 10;
    const rows = 5;
    for (let i = 1; i < cols; i++) {
      const x = Math.round((w / cols) * i) + 0.5;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
    }
    for (let j = 1; j < rows; j++) {
      const y = Math.round((h / rows) * j) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }
  }

  function drawRadar(w, h) {
    drawGrid(w, h);
    const padX = 14;
    const padTop = 24;
    const padBot = 20;
    const plotW = w - padX * 2;
    const plotH = h - padTop - padBot;

    const toY = (v) => padTop + plotH - (Math.min(85, Math.max(0, v)) / 85) * plotH;

    // 起夜阈值虚线 (45)
    const y45 = toY(45);
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = "rgba(245, 158, 11, 0.55)";
    ctx.beginPath();
    ctx.moveTo(padX, y45);
    ctx.lineTo(w - padX, y45);
    ctx.stroke();
    ctx.fillStyle = "#fbbf24";
    ctx.font = "10.5px Consolas, monospace";
    ctx.fillText("kProbe 阈值 (45)", padX + 4, y45 - 5);
    ctx.restore();

    // 原始体动柱状底纹
    ctx.strokeStyle = "rgba(127, 145, 173, 0.35)";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    for (let i = 0; i < N; i++) {
      const x = padX + (i / (N - 1)) * plotW;
      const y = toY(rawBuf[i]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();

    // 快 EMA (觉醒检测 α=0.3)
    ctx.strokeStyle = "#22d3ee";
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (let i = 0; i < N; i++) {
      const x = padX + (i / (N - 1)) * plotW;
      const y = toY(awakeEmaBuf[i]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();

    // 慢 EMA (入睡基线 α=0.01)
    ctx.strokeStyle = "#3b82f6";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    for (let i = 0; i < N; i++) {
      const x = padX + (i / (N - 1)) * plotW;
      const y = toY(sleepEmaBuf[i]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();

    // 图例
    ctx.font = "11px Segoe UI, Microsoft YaHei, sans-serif";
    ctx.fillStyle = "#94a3b8";
    ctx.fillText("— 原始体动", padX, 14);
    ctx.fillStyle = "#22d3ee";
    ctx.fillText("— 快EMA (觉醒)", padX + 78, 14);
    ctx.fillStyle = "#60a5fa";
    ctx.fillText("— 慢EMA (入睡)", padX + 182, 14);
  }

  function drawPwm(w, h) {
    drawGrid(w, h);
    const padX = 16;
    const plotW = w - padX * 2;
    const periods = 3;

    const totalFrac = pwmBrightness / 100;
    const warmFrac = totalFrac * (pwmWarmMix / 100);
    const coldFrac = totalFrac * (1 - pwmWarmMix / 100);
    const coldShift = pwmPhaseShift ? 0.5 : 0.0;

    function drawChannel(yBase, amp, duty, shift, color, label) {
      ctx.fillStyle = color;
      ctx.font = "11px Consolas, Microsoft YaHei, sans-serif";
      ctx.fillText(label, padX, yBase - amp - 6);

      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      const steps = 260;
      for (let i = 0; i <= steps; i++) {
        const x = padX + (i / steps) * plotW;
        const phase = ((i / steps) * periods + pwmPhaseAnim - shift + 10) % 1;
        const high = duty > 0.002 && phase < duty;
        const y = high ? yBase - amp : yBase;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    drawChannel(82, 34, warmFrac, 0, "#f59e0b", "CH2 暖光 GPIO12 (hpoint=0)");
    drawChannel(
      148,
      34,
      coldFrac,
      coldShift,
      "#38bdf8",
      pwmPhaseShift ? "CH3 冷光 GPIO11 (hpoint=1024 · 180°错相)" : "CH3 冷光 GPIO11 (hpoint=0 · 同相)"
    );

    // 合成电源瞬态电流轮廓
    const ySumBase = 214;
    const ampSum = 22;
    ctx.fillStyle = "#a7f3d0";
    ctx.font = "11px Consolas, Microsoft YaHei, sans-serif";
    ctx.fillText("+5V 总瞬态电流合成轮廓（错相削减双路同时拉流）", padX, ySumBase - ampSum * 2 - 4);

    ctx.strokeStyle = "#10b981";
    ctx.lineWidth = 2;
    ctx.beginPath();
    const steps = 260;
    for (let i = 0; i <= steps; i++) {
      const x = padX + (i / steps) * plotW;
      const p1 = ((i / steps) * periods + pwmPhaseAnim + 10) % 1;
      const p2 = ((i / steps) * periods + pwmPhaseAnim - coldShift + 10) % 1;
      const sum = (warmFrac > 0.002 && p1 < warmFrac ? 1 : 0) + (coldFrac > 0.002 && p2 < coldFrac ? 1 : 0);
      const y = ySumBase - sum * ampSum;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  function drawFrame() {
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0) return;
    if (mode === "radar") drawRadar(rect.width, rect.height);
    else drawPwm(rect.width, rect.height);
  }

  resizeCanvas();
  window.addEventListener("resize", () => {
    resizeCanvas();
    drawFrame();
  });

  // 尊重系统减少动效偏好，但保证首屏静态波形清晰可读
  const reducedMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  for (let i = 0; i < 40; i++) stepRadar();
  updateReadout();
  drawFrame();

  if (!reducedMotion) {
    setInterval(() => {
      if (mode === "radar") {
        stepRadar();
      } else {
        pwmPhaseAnim = (pwmPhaseAnim + 0.008) % 1;
      }
      drawFrame();
    }, 85);
  }
})();
