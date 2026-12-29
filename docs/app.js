/**
 * 张俊豪 · 嵌入式软件与智能硬件作品集交互引擎
 * 1. 灯箱高清预览（支持全部上线小程序截图与硬件实拍图）
 * 2. 5 屏上线商业小程序真机交互切换展台
 * 3. 极简影棚实拍图槽位无感接管（有图秒变大片，无图优雅静音）
 * 4. 曜石暗室双模式高精度嵌入式示波器（60GHz 雷达 EMA + 20kHz 错相 PWM）
 */

(function () {
  "use strict";

  /* ==================== 1. 灯箱高清预览 ==================== */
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

  // Hero 三联手机真机图点击放大
  document.querySelectorAll("[data-lightbox-src]").forEach((el) => {
    el.addEventListener("click", () => {
      openLightbox(el.getAttribute("data-lightbox-src"), el.getAttribute("data-lightbox-cap") || "");
    });
  });

  /* ==================== 2. 上线商业小程序 5 屏交互切换（桌面+手机双向联动） ==================== */
  const activeScreen = document.getElementById("activeScreenImg");
  const activeCaption = document.getElementById("activeScreenCap");
  const screenCards = Array.from(document.querySelectorAll(".screen-card[data-src]"));
  const mobileTabs = Array.from(document.querySelectorAll(".mobile-tab[data-idx]"));
  const mobTitle = document.getElementById("mobileScreenTitle");
  const mobMeta = document.getElementById("mobileScreenMeta");
  const mobDesc = document.getElementById("mobileScreenDesc");

  if (activeScreen && screenCards.length) {
    let currentIdx = 0;
    let currentSrc = activeScreen.getAttribute("src");
    let currentCap = activeCaption ? activeCaption.textContent : "";

    activeScreen.addEventListener("click", () => openLightbox(currentSrc, currentCap));

    function selectScreen(idx) {
      const card = screenCards[idx];
      if (!card) return;
      const nextSrc = card.getAttribute("data-src");
      const nextCap = card.getAttribute("data-cap") || "";
      if (!nextSrc) return;

      currentIdx = idx;
      screenCards.forEach((c, i) => c.classList.toggle("active", i === idx));
      mobileTabs.forEach((t) => t.classList.toggle("active", Number(t.getAttribute("data-idx")) === idx));

      if (mobTitle) mobTitle.textContent = card.querySelector("h3")?.textContent || "";
      if (mobMeta) mobMeta.textContent = card.querySelector(".screen-meta")?.textContent || "";
      if (mobDesc) mobDesc.textContent = card.querySelector("p")?.textContent || "";

      if (nextSrc === currentSrc) return;
      activeScreen.style.opacity = "0.28";
      setTimeout(() => {
        currentSrc = nextSrc;
        currentCap = nextCap;
        activeScreen.src = nextSrc;
        activeScreen.alt = nextCap;
        if (activeCaption) activeCaption.textContent = nextCap;
        activeScreen.style.opacity = "1";
      }, 110);
    }

    screenCards.forEach((card, idx) => {
      card.addEventListener("click", () => selectScreen(idx));
    });
    mobileTabs.forEach((tab) => {
      tab.addEventListener("click", () => selectScreen(Number(tab.getAttribute("data-idx"))));
    });
  }

  /* ==================== 3. 硬件影棚实拍槽位无感接管 ==================== */
  document.querySelectorAll(".studio-slot[data-photo-base]").forEach((slot) => {
    const base = slot.getAttribute("data-photo-base");
    const caption = slot.getAttribute("data-caption") || "";
    const imgEl = slot.querySelector("img.studio-photo");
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
        imgEl.addEventListener("click", () => openLightbox(candidate, caption));
      };
      probe.onerror = tryNext;
      probe.src = candidate;
    }

    tryNext();
  });

  /* ==================== 4. 曜石暗室精密示波器 ==================== */
  const canvas = document.getElementById("scopeCanvas");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");

  const tabRadar = document.getElementById("tabRadar");
  const tabPwm = document.getElementById("tabPwm");
  const radarControls = document.getElementById("radarControls");
  const pwmControls = document.getElementById("pwmControls");
  const scopeBadge = document.getElementById("scopeBadge");
  const scopeReadout = document.getElementById("scopeReadout");

  let mode = "radar"; // 'radar' | 'pwm'
  const N = 160;
  const rawBuf = new Array(N).fill(3.2);
  const awakeEmaBuf = new Array(N).fill(3.2);
  const sleepEmaBuf = new Array(N).fill(3.4);

  let awakeEma = 3.2;
  let sleepEma = 3.4;
  let tick = 0;
  let burstType = "calm";
  let burstRemaining = 0;
  let currentStage = "S2 浅睡稳态";
  let nightState = "kIdle";

  let pwmBrightness = 65;
  let pwmWarmMix = 60;
  let pwmPhaseShift = true;
  let pwmPhaseAnim = 0;

  function setMode(next) {
    mode = next;
    tabRadar.classList.toggle("active", mode === "radar");
    tabPwm.classList.toggle("active", mode === "pwm");
    radarControls.style.display = mode === "radar" ? "block" : "none";
    pwmControls.style.display = mode === "pwm" ? "block" : "none";
    scopeBadge.textContent = mode === "radar" ? "60GHz RADAR · 1Hz EMA" : "LEDC 20kHz · 11-BIT PWM";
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
    nightState = "kProbe → kHold (5% 最暖微光)";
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
      ? "180° 错相 (hpoint=1024)"
      : "同相叠加 (hpoint=0)";
    btnTogglePhase.classList.toggle("accent", pwmPhaseShift);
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
      const overlap = pwmPhaseShift ? Math.max(0, warmDuty + coldDuty - 1024) : Math.min(warmDuty, coldDuty);
      const peakRatio = pwmPhaseShift
        ? overlap > 0
          ? "中低重叠（削峰显著）"
          : "零重叠（瞬态纹波减半）"
        : "双路同步拉流（峰值叠加）";
      scopeReadout.innerHTML =
        `<span>暖路 CH2：<strong>${warmDuty}/2048</strong></span>` +
        `<span>冷路 CH3：<strong>${coldDuty}/2048</strong></span>` +
        `<span>相位模式：<strong>${pwmPhaseShift ? "180° 错相" : "同相"}</strong></span>` +
        `<span>+5V 电流轮廓：<strong>${peakRatio}</strong></span>`;
    }
  }

  function resizeCanvas() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  function stepRadar() {
    tick++;
    let raw = 2.6 + Math.sin(tick * 0.25) * 1.1 + (Math.random() - 0.5) * 1.8;
    if (burstRemaining > 0) {
      burstRemaining--;
      if (burstType === "turn") {
        raw = 36 + Math.sin(burstRemaining * 0.8) * 18 + Math.random() * 8;
        if (burstRemaining === 0) {
          burstType = "calm";
          currentStage = "S2 浅睡稳态（余波已自动减免）";
        }
      } else if (burstType === "getup") {
        raw = 68 + Math.sin(burstRemaining * 0.6) * 20 + Math.random() * 10;
        if (burstRemaining === 0) {
          burstType = "calm";
          currentStage = "S2 浅睡稳态（回床渐隐）";
          nightState = "kHold → kFadeOut";
        }
      }
    }
    raw = Math.max(0, Math.min(100, raw));

    awakeEma = 0.3 * raw + 0.7 * awakeEma;
    const sleepAlpha = raw > 45 ? 0.008 : 0.035;
    sleepEma = sleepAlpha * raw + (1 - sleepAlpha) * sleepEma;

    rawBuf.shift(); rawBuf.push(raw);
    awakeEmaBuf.shift(); awakeEmaBuf.push(awakeEma);
    sleepEmaBuf.shift(); sleepEmaBuf.push(sleepEma);

    if (tick % 4 === 0) updateReadout();
  }

  function drawGrid(w, h) {
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = "#0b0b0e";
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = "rgba(255,255,255,0.055)";
    ctx.lineWidth = 1;
    for (let x = 0; x <= w; x += Math.max(48, w / 10)) {
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
    }
    for (let y = 0; y <= h; y += h / 5) {
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    }
  }

  function drawSeries(arr, w, h, color, lineWidth, padY) {
    const plotH = h - padY * 2;
    ctx.strokeStyle = color;
    ctx.lineWidth = lineWidth;
    ctx.lineJoin = "round";
    ctx.beginPath();
    arr.forEach((v, i) => {
      const x = (i / (arr.length - 1)) * w;
      const y = h - padY - (v / 100) * plotH;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  function drawRadar(w, h) {
    drawGrid(w, h);
    const padY = 24;
    const plotH = h - padY * 2;

    const threshY = h - padY - (45 / 100) * plotH;
    ctx.setLineDash([4, 5]);
    ctx.strokeStyle = "rgba(255, 159, 10, 0.55)";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(0, threshY); ctx.lineTo(w, threshY); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#ff9f0a";
    ctx.font = "11px SF Mono, Consolas, Microsoft YaHei, sans-serif";
    ctx.fillText("kProbe 触发阈值 (45)", 12, threshY - 7);

    drawSeries(rawBuf, w, h, "rgba(161, 161, 166, 0.42)", 1.3, padY);
    drawSeries(sleepEmaBuf, w, h, "#0a84ff", 2.2, padY);
    drawSeries(awakeEmaBuf, w, h, "#64d2ff", 2.5, padY);

    ctx.font = "11.5px SF Mono, Consolas, Microsoft YaHei, sans-serif";
    ctx.fillStyle = "rgba(161, 161, 166, 0.85)";
    ctx.fillText("— 原始体动", 12, 18);
    ctx.fillStyle = "#64d2ff";
    ctx.fillText("— 快 EMA（觉醒响应）", 96, 18);
    ctx.fillStyle = "#0a84ff";
    ctx.fillText("— 慢 EMA（入睡稳态）", 238, 18);
  }

  function drawPwm(w, h) {
    drawGrid(w, h);
    const padX = 16;
    const plotW = w - padX * 2;
    const totalDuty = (pwmBrightness / 100) * 2048;
    const warmFrac = Math.min(1, ((totalDuty * pwmWarmMix) / 100) / 2048);
    const coldFrac = Math.min(1, (totalDuty - (totalDuty * pwmWarmMix) / 100) / 2048);
    const coldShift = pwmPhaseShift ? 0.5 : 0;
    const periods = 4;

    function plotWave(baseY, amp, frac, shift, color, label) {
      ctx.fillStyle = color;
      ctx.font = "11px SF Mono, Consolas, Microsoft YaHei, sans-serif";
      ctx.fillText(label, padX, baseY - amp - 7);
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.1;
      ctx.beginPath();
      const steps = 280;
      for (let i = 0; i <= steps; i++) {
        const x = padX + (i / steps) * plotW;
        const ph = ((i / steps) * periods + pwmPhaseAnim - shift + 10) % 1;
        const high = frac > 0.002 && ph < frac;
        const y = high ? baseY - amp : baseY;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    const r1 = Math.round(h * 0.28);
    const r2 = Math.round(h * 0.58);
    const r3 = Math.round(h * 0.90);
    const amp = Math.round(h * 0.14);

    plotWave(r1, amp, warmFrac, 0, "#ff9f0a", "CH2 暖光 GPIO12（hpoint=0 · 基准相）");
    plotWave(
      r2,
      amp,
      coldFrac,
      coldShift,
      "#64d2ff",
      pwmPhaseShift ? "CH3 冷光 GPIO11（hpoint=1024 · 180° 错相）" : "CH3 冷光 GPIO11（hpoint=0 · 同相）"
    );

    const ampSum = Math.round(h * 0.09);
    ctx.fillStyle = "#30d158";
    ctx.font = "11px SF Mono, Consolas, Microsoft YaHei, sans-serif";
    ctx.fillText("+5V 总瞬态电流合成轮廓（错相显著削减双路同时拉流峰值）", padX, r3 - ampSum * 2 - 7);

    ctx.strokeStyle = "#30d158";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    const steps = 280;
    for (let i = 0; i <= steps; i++) {
      const x = padX + (i / steps) * plotW;
      const p1 = ((i / steps) * periods + pwmPhaseAnim + 10) % 1;
      const p2 = ((i / steps) * periods + pwmPhaseAnim - coldShift + 10) % 1;
      const sum = (warmFrac > 0.002 && p1 < warmFrac ? 1 : 0) + (coldFrac > 0.002 && p2 < coldFrac ? 1 : 0);
      const y = r3 - sum * ampSum;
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

  const reducedMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  for (let i = 0; i < 42; i++) stepRadar();
  updateReadout();
  drawFrame();

  if (!reducedMotion) {
    setInterval(() => {
      if (mode === "radar") stepRadar();
      else pwmPhaseAnim = (pwmPhaseAnim + 0.008) % 1;
      drawFrame();
    }, 85);
  }
})();
