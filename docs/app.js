/**
 * 张俊豪 · 嵌入式软件与智能硬件作品集交互与动效引擎
 * 1. 顶部滚动进度光带 + 三联真机平滑视差
 * 2. IntersectionObserver 全站丝滑渐显 + 首屏核心数字 Count-Up 递增
 * 3. Bento 卡片鼠标径向微光追踪
 * 4. 5 屏上线商业小程序桌面+手机双向联动切换 + 全屏高清灯箱
 * 5. 曜石暗室 · 全链路交互系统架构剧场（3 场景 × 4 节点深度剖析）
 */

(function () {
  "use strict";

  const reducedMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  /* ==================== 1. 全屏高清灯箱 ==================== */
  const lightbox = document.getElementById("lightbox");
  const lightboxImg = document.getElementById("lightboxImg");
  const lightboxCap = document.getElementById("lightboxCap");
  const lightboxClose = document.getElementById("lightboxClose");

  function openLightbox(src, caption) {
    if (!lightbox || !lightboxImg || !src) return;
    lightboxImg.src = src;
    lightboxCap.textContent = caption || "";
    lightbox.classList.add("open");
  }

  function closeLightbox() {
    if (lightbox) lightbox.classList.remove("open");
  }

  if (lightbox) lightbox.addEventListener("click", (e) => { if (e.target === lightbox) closeLightbox(); });
  if (lightboxClose) lightboxClose.addEventListener("click", closeLightbox);
  window.addEventListener("keydown", (e) => { if (e.key === "Escape") closeLightbox(); });

  document.querySelectorAll("[data-lightbox-src]").forEach((el) => {
    el.addEventListener("click", () => {
      openLightbox(el.getAttribute("data-lightbox-src"), el.getAttribute("data-lightbox-cap") || "");
    });
  });

  /* ==================== 2. 滚动进度光带与三联视差 ==================== */
  const progressBar = document.getElementById("scrollProgress");
  const trioLeft = document.getElementById("trioLeft");
  const trioRight = document.getElementById("trioRight");
  const trioCenter = document.getElementById("trioCenter");
  let scrollTicking = false;

  function onScrollUpdate() {
    scrollTicking = false;
    const docH = document.documentElement.scrollHeight - window.innerHeight;
    const pct = docH > 0 ? Math.min(100, Math.max(0, (window.scrollY / docH) * 100)) : 0;
    if (progressBar) progressBar.style.width = pct.toFixed(2) + "%";

    if (!reducedMotion && window.innerWidth > 680 && trioLeft && trioRight && trioCenter) {
      const y = Math.min(600, window.scrollY);
      const offset = y * 0.045;
      trioLeft.style.transform = `translateY(${(offset * 0.85).toFixed(1)}px)`;
      trioRight.style.transform = `translateY(${(offset * 0.85).toFixed(1)}px)`;
      trioCenter.style.transform = `translateY(${(-16 - offset * 0.45).toFixed(1)}px)`;
    }
  }

  window.addEventListener("scroll", () => {
    if (!scrollTicking) {
      scrollTicking = true;
      window.requestAnimationFrame(onScrollUpdate);
    }
  }, { passive: true });
  onScrollUpdate();

  /* ==================== 3. 全站丝滑渐显（IntersectionObserver + 首帧兜底） ==================== */
  const revealEls = Array.from(document.querySelectorAll(".reveal"));
  if (reducedMotion || !("IntersectionObserver" in window)) {
    revealEls.forEach((el) => el.classList.add("in-view"));
  } else {
    const io = new IntersectionObserver((entries) => {
      entries.forEach((entry) => {
        if (entry.isIntersecting) {
          entry.target.classList.add("in-view");
          io.unobserve(entry.target);
        }
      });
    }, { rootMargin: "120px 0px", threshold: 0.02 });
    revealEls.forEach((el) => io.observe(el));
    setTimeout(() => {
      revealEls.forEach((el) => {
        const rect = el.getBoundingClientRect();
        if (rect.top < window.innerHeight + 240) el.classList.add("in-view");
      });
    }, 500);
  }

  /* ==================== 4. 首屏大数字 Count-Up 动画 ==================== */
  const countEls = document.querySelectorAll("[data-count-to]");
  if (!reducedMotion) {
    countEls.forEach((el) => {
      const target = Number(el.getAttribute("data-count-to"));
      const decimals = Number(el.getAttribute("data-decimals") || 0);
      const prefix = el.getAttribute("data-prefix") || "";
      const suffix = el.getAttribute("data-suffix") || "";
      const dur = 1050;
      const start = performance.now();

      function tick(now) {
        const t = Math.min(1, (now - start) / dur);
        const ease = 1 - Math.pow(1 - t, 3);
        const val = (target * ease).toFixed(decimals);
        el.textContent = prefix + val + suffix;
        if (t < 1) requestAnimationFrame(tick);
      }
      requestAnimationFrame(tick);
    });
  }

  /* ==================== 5. Bento 卡片鼠标径向微光追踪 ==================== */
  if (!reducedMotion) {
    document.querySelectorAll(".bento-card").forEach((card) => {
      card.addEventListener("pointermove", (e) => {
        const rect = card.getBoundingClientRect();
        card.style.setProperty("--mx", `${(e.clientX - rect.left).toFixed(0)}px`);
        card.style.setProperty("--my", `${(e.clientY - rect.top).toFixed(0)}px`);
      });
    });
  }

  /* ==================== 6. 上线商业小程序 5 屏双向联动展台 ==================== */
  const activeScreen = document.getElementById("activeScreenImg");
  const activeCaption = document.getElementById("activeScreenCap");
  const screenCards = Array.from(document.querySelectorAll(".screen-card[data-src]"));
  const mobileTabs = Array.from(document.querySelectorAll(".mobile-tab[data-idx]"));
  const mobTitle = document.getElementById("mobileScreenTitle");
  const mobMeta = document.getElementById("mobileScreenMeta");
  const mobDesc = document.getElementById("mobileScreenDesc");

  if (activeScreen && screenCards.length) {
    let currentSrc = activeScreen.getAttribute("src");
    let currentCap = activeCaption ? activeCaption.textContent : "";
    activeScreen.addEventListener("click", () => openLightbox(currentSrc, currentCap));

    function selectScreen(idx) {
      const card = screenCards[idx];
      if (!card) return;
      const nextSrc = card.getAttribute("data-src");
      const nextCap = card.getAttribute("data-cap") || "";
      screenCards.forEach((c, i) => c.classList.toggle("active", i === idx));
      mobileTabs.forEach((t) => t.classList.toggle("active", Number(t.getAttribute("data-idx")) === idx));

      if (mobTitle) mobTitle.textContent = card.querySelector("h3")?.textContent || "";
      if (mobMeta) mobMeta.textContent = card.querySelector(".screen-meta")?.textContent || "";
      if (mobDesc) mobDesc.textContent = card.querySelector("p")?.textContent || "";

      if (nextSrc === currentSrc) return;
      activeScreen.style.opacity = "0.28";
      activeScreen.style.transform = "scale(0.985)";
      setTimeout(() => {
        currentSrc = nextSrc;
        currentCap = nextCap;
        activeScreen.src = nextSrc;
        activeScreen.alt = nextCap;
        if (activeCaption) activeCaption.textContent = nextCap;
        activeScreen.style.opacity = "1";
        activeScreen.style.transform = "scale(1)";
      }, 120);
    }

    screenCards.forEach((card, idx) => card.addEventListener("click", () => selectScreen(idx)));
    mobileTabs.forEach((tab) => tab.addEventListener("click", () => selectScreen(Number(tab.getAttribute("data-idx")))));
  }

  /* ==================== 7. 曜石暗室 · 全链路交互系统架构剧场 ==================== */
  const ARCH_DATA = {
    "radar-net": {
      nodes: [
        {
          tag: "NODE 01 · SENSE",
          title: "GPIO45 一码多板 & 雷达",
          short: "自动识别 4G / Wi-Fi 底板与多型号模组",
          badge: "硬件自适应 · PASS",
          desc: "上电读取 GPIO45 硬件电平自动区分 ML307C 4G 板型与纯 Wi-Fi 板型，无需分叉维护两套固件；同一协议框架兼容 R60ABD1（睡眠）、R60AFD1 / R60BFD1（跌倒与轨迹）三款 60GHz 雷达。",
          metrics: [["GPIO45", "全低=4G / 全高=Wi-Fi"], ["3 型号", "睡眠 / 跌倒 / 轨迹"], ["115200", "UART1 8N1 稳定直采"]],
        },
        {
          tag: "NODE 02 · PARSE",
          title: "按长度收帧 & 回归验证",
          short: "杜绝负载字节误判帧尾截断",
          badge: "32 万+ 项自动化回归",
          desc: "排查并修复旧版串口解析将负载字节误判为帧尾导致的数据截断，重构为按帧长严格收帧 + 坏包自动重同步状态机，离线跑通 22 万+ 收帧与 10.5 万+ 心率窗口 Python 自动化回归。",
          metrics: [["22 万+", "串口收帧回归项"], ["10.5 万+", "心率窗口回归项"], ["32 条", "环形事件防丢队列"]],
        },
        {
          tag: "NODE 03 · FAILOVER",
          title: "Wi-Fi / 4G 双网容灾",
          short: "3s 探测切网与 60s 周期回切",
          badge: "高可用在线链路",
          desc: "4G 装配优先探测稳定 3 秒的 Wi-Fi 链路，异常时无感回退至 ML307C 4G 模组，并在后台每 60 秒尝试优雅回切 Wi-Fi；叠加 QoS0/QoS1 差异化投递与 AT 限频恢复，杜绝射频瞬态掉线。",
          metrics: [["3 s", "Wi-Fi 连通稳定探测"], ["60 s", "周期无感回切周期"], ["QoS0 / 1", "遥测与告警分级投递"]],
        },
        {
          tag: "NODE 04 · OTA & CLOUD",
          title: "11KB 低堆直写 & 云平台",
          short: "esp_ota_* 底层直写与 EMQX 入库",
          badge: "极限低内存量产级",
          desc: "面对剩余仅 11KB 内部堆导致常规 OTA 失败的难题，重构为 esp_ota_* 底层直写（4KB 栈缓冲 + MD5 + 0xE9 镜像头校验）；云端经 EMQX 汇入 MySQL 与 TDengine 时序库，实时驱动小程序。",
          metrics: [["11 KB", "可用内部堆稳定升级"], ["4 KB", "栈缓冲直写分片"], ["TDengine", "高频体征时序入库"]],
        },
      ],
    },
    "lamp-core": {
      nodes: [
        {
          tag: "NODE 01 · RADAR EMA",
          title: "非对称双尺度体动 EMA",
          short: "区分短翻身余波与真实起身动作",
          badge: "夜测防误触发",
          desc: "基于 60GHz 侧装雷达在床帧与体动能量，构建快（α=0.3）慢（α=0.01）双尺度指数移动平均滤波，加入短翻身余波减免与 NVS 基线持久化，避免重启抖动或夜间正常翻身误亮灯。",
          metrics: [["α=0.3 / 0.01", "快慢双尺度平滑"], ["S0 ~ S4", "五级渐进声光助眠"], ["4 态", "双路径起夜微光保护"]],
        },
        {
          tag: "NODE 02 · DRAM GATE",
          title: "内部 DRAM 安全网关",
          short: "规避无 XIP-from-PSRAM 写 Flash 崩溃",
          badge: "零崩溃内存架构",
          desc: "针对 ESP32-S3 无 XIP-from-PSRAM 写 Flash 引发的致命异常，将 NVS 与 OTA 写入统一投递至内部 DRAM 栈任务，并在入口执行 esp_ptr_in_dram() 强制校验，同时将 MQTT 缓冲迁入 PSRAM。",
          metrics: [["DRAM 栈", "强制写 Flash 安全投递"], ["esp_ptr_in_dram", "运行态指针强校验"], ["28%", "瘦身 11.4 万行后余量"]],
        },
        {
          tag: "NODE 03 · AUDIO & LIGHT",
          title: "错相 PWM 与音频流管线",
          short: "20kHz 180° 错相 + 256KB 双缓冲",
          badge: "硬件改版零微闪",
          desc: "采用 20kHz / 11-bit 冷暖双路 180° 错相 LEDC PWM 显著削减 +5V 瞬态纹波，配合星型供电改版解决雷达 300mA 脉冲微闪；音频落地 256KB 双缓冲 + 2MB 预取 HTTPS Range 云音乐与语音抢占续播。",
          metrics: [["20 kHz / 180°", "11-bit 双路错相调光"], ["300 mA", "雷达脉冲耦合定位"], ["256 KB + 2 MB", "双缓冲与云音乐预取"]],
        },
        {
          tag: "NODE 04 · BOARD COMPAT",
          title: "双代主板与 I2C 自愈",
          short: "HTR3229 / TM1637 与 SC09B 兼容",
          badge: "量产多批次兼容",
          desc: "一套代码同时适配 1/2 号板（HTR3229 共 I2C1 总线）与 3 号板（TM1637 两线接口），为 SC09B 与 HTR3229 补齐总线互斥锁与异常上电锁死自动清障机制，大幅提升样机夜测良率。",
          metrics: [["2 代主板", "HTR3229 / TM1637"], ["100 kHz", "I2C1 互斥与锁清障"], ["PUBACK", "MQTT 确认防丢包"]],
        },
      ],
    },
    "ble-loop": {
      nodes: [
        {
          tag: "NODE 01 · ADV",
          title: "7 字节兼容广播锁存",
          short: "双网切换不漂移设备型号身份",
          badge: "多产品族统一协议",
          desc: "设计向后兼容旧版小程序的 7 字节 BLE 广播包，并将 PID 与设备能力位持久化锁存于 NVS 板型记录中；即使 4G 与 Wi-Fi 反复切换，手机端识别的产品型号依然稳如磐石。",
          metrics: [["7 Byte", "兼容旧版 BLE 广播"], ["NVS 锁存", "PID 与能力位固化"], ["双网无感", "设备型号零漂移"]],
        },
        {
          tag: "NODE 02 · ASYNC ACK",
          title: "先回 PROCESSING 异步应答",
          short: "防蓝牙超时断开与弱网假成功",
          badge: "消除配置假成功",
          desc: "小程序通过 BLE TLV 下发安装高度、检测范围或区域学习指令后，固件不再同步阻塞蓝牙线程，而是立即回传 PROCESSING 状态帧，转入后台队列串行执行硬件指令。",
          metrics: [["异步解耦", "不阻塞 BLE 主回调"], ["TLV 编码", "强类型字段扩展"], ["零假成功", "状态机严格闭环"]],
        },
        {
          tag: "NODE 03 · VERIFY",
          title: "UART 写入并强制回读",
          short: "写入雷达寄存器后再读回比对",
          badge: "参数一致性校验",
          desc: "后台任务通过 UART 将配置帧写入 60GHz 雷达模组后，必须执行强制回读指令并与目标参数逐项比对一致，只有核验通过才允许写入 NVS 落盘并上报成功态。",
          metrics: [["Write→Read", "强制双步核验闭环"], ["区域学习", "R60BFD1 边界自适应"], ["NVS 落盘", "校验通过后持久化"]],
        },
        {
          tag: "NODE 04 · SYNC",
          title: "小程序与云端状态同步",
          short: "报告、告警与设备控制一致呈现",
          badge: "全链路联调验收",
          desc: "打通微信小程序、Spring Boot 后端（EMQX + MySQL + TDengine）与终端固件物模型字段表，闭环修复睡眠报告异常切段、跌倒告警延迟及状态不同步等线上缺陷。",
          metrics: [["45 min", "睡眠会话防误切窗口"], ["多端同步", "BLE / MQTT 状态一致"], ["全链路", "已上线商业小程序"]],
        },
      ],
    },
  };

  const sceneBtns = Array.from(document.querySelectorAll(".seg-btn[data-scene]"));
  const pipeNodes = Array.from(document.querySelectorAll(".arch-node[data-node]"));
  const insTitle = document.getElementById("insTitle");
  const insBadge = document.getElementById("insBadge");
  const insDesc = document.getElementById("insDesc");
  const insMetrics = document.getElementById("insMetrics");
  const inspector = document.getElementById("archInspector");

  let activeScene = "radar-net";
  let activeNodeIdx = 0;

  function renderArch(animate) {
    const scene = ARCH_DATA[activeScene];
    if (!scene) return;
    pipeNodes.forEach((btn, i) => {
      const n = scene.nodes[i];
      if (!n) return;
      btn.classList.toggle("active", i === activeNodeIdx);
      btn.querySelector(".node-tag").textContent = n.tag;
      btn.querySelector("h3").textContent = n.title;
      btn.querySelector("p").textContent = n.short;
    });

    const cur = scene.nodes[activeNodeIdx];
    if (!cur || !inspector) return;
    const apply = () => {
      insTitle.textContent = cur.title;
      insBadge.textContent = cur.badge;
      insDesc.textContent = cur.desc;
      insMetrics.innerHTML = cur.metrics
        .map(([val, lbl]) => `<div><div class="ins-metric-val">${val}</div><div class="ins-metric-label">${lbl}</div></div>`)
        .join("");
      inspector.style.opacity = "1";
    };
    if (animate && !reducedMotion) {
      inspector.style.opacity = "0.25";
      setTimeout(apply, 110);
    } else {
      apply();
    }
  }

  if (sceneBtns.length && pipeNodes.length) {
    sceneBtns.forEach((btn) => {
      btn.addEventListener("click", () => {
        activeScene = btn.getAttribute("data-scene");
        activeNodeIdx = 0;
        sceneBtns.forEach((b) => b.classList.toggle("active", b === btn));
        renderArch(true);
      });
    });
    pipeNodes.forEach((btn, idx) => {
      btn.addEventListener("click", () => {
        activeNodeIdx = idx;
        renderArch(true);
      });
    });
    renderArch(false);
  }

  /* ==================== 7. 顶部导航滚动质感、章节高亮与一键复制联系方式 ==================== */
  const siteNav = document.getElementById("siteNav");
  const navLinks = Array.from(document.querySelectorAll(".nav-menu a[data-nav-target]"));
  const navSections = navLinks
    .map((a) => ({ link: a, el: document.getElementById(a.getAttribute("data-nav-target")) }))
    .filter((item) => item.el);

  function syncNavState() {
    const sy = window.scrollY;
    if (siteNav) siteNav.classList.toggle("scrolled", sy > 18);
    if (!navSections.length) return;
    let activeId = "";
    const probe = sy + 140;
    for (let i = 0; i < navSections.length; i++) {
      if (probe >= navSections[i].el.offsetTop) {
        activeId = navSections[i].el.id;
      }
    }
    navSections.forEach(({ link, el }) => {
      link.classList.toggle("is-active", el.id === activeId);
    });
  }
  window.addEventListener("scroll", syncNavState, { passive: true });
  syncNavState();

  const navContactTrigger = document.getElementById("navContactTrigger");
  const contactDock = document.getElementById("contact-dock");
  if (navContactTrigger && contactDock) {
    navContactTrigger.addEventListener("click", () => {
      contactDock.classList.remove("is-flash");
      void contactDock.offsetWidth;
      contactDock.classList.add("is-flash");
    });
  }

  const copyToast = document.getElementById("copyToast");
  let toastTimer = null;
  function showToast(msg) {
    if (!copyToast) return;
    copyToast.textContent = msg;
    copyToast.classList.add("show");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => copyToast.classList.remove("show"), 2000);
  }

  async function copyText(text) {
    if (navigator.clipboard && window.isSecureContext) {
      await navigator.clipboard.writeText(text);
      return;
    }
    const ta = document.createElement("textarea");
    ta.value = text;
    ta.style.position = "fixed";
    ta.style.opacity = "0";
    document.body.appendChild(ta);
    ta.select();
    document.execCommand("copy");
    document.body.removeChild(ta);
  }

  document.querySelectorAll("[data-copy]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const value = btn.getAttribute("data-copy");
      const label = btn.getAttribute("data-copy-label") || "内容";
      try {
        await copyText(value);
        showToast(`已复制${label}：${value}`);
        const hint = btn.querySelector(".contact-hint");
        if (hint) {
          btn.classList.add("is-copied");
          hint.textContent = "已复制";
          setTimeout(() => {
            btn.classList.remove("is-copied");
            hint.textContent = "复制";
          }, 1800);
        }
      } catch (_) {
        showToast(`请手动复制${label}：${value}`);
      }
    });
  });
})();
