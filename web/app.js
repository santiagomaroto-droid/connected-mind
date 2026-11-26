import { DigitalTwin3D } from "/static/twin3d.js";
import { I18N } from "/static/i18n.js";

const STATUS_META = [
  { key: "IDLE", label: "Idle", color: "#64748b" },
  { key: "MOVING", label: "MAPF", color: "#38bdf8" },
  { key: "STAGING", label: "Staging", color: "#f97316" },
  { key: "COOPERATING", label: "Coop", color: "#22d3ee" },
  { key: "WORKING", label: "Working", color: "#10b981" },
  { key: "CHARGING", label: "Charging", color: "#a855f7" },
  { key: "FAULT", label: "Fault", color: "#f43f5e" },
  { key: "CARRYING", label: "Carry", color: "#fbbf24" },
];

const canvas = document.getElementById("arena-canvas");
const ctx = canvas.getContext("2d");
const sparkCanvas = document.getElementById("sparkline-canvas");
const sparkCtx = sparkCanvas.getContext("2d");
const wrapper = document.getElementById("canvas-wrapper");
const twin3d = new DigitalTwin3D();

let lang = "es";
let viewMode = "3d";
let latestFrame = null;
let selectedRobotId = null;
let obstacleMode = false;
let showDagLines = true;
let showPaths = true;
let ws = null;
let perceptionWaves = [];
let knownDiscoveredObs = new Set();
let telemetryHistory = []; // { prog, rf, wrench }

// Auto-Demo state
let demoTimers = [];
let demoActive = false;

// 3D Orbit pointer state
let isDragging = false;
let dragMoved = false;
let lastMouseX = 0;
let lastMouseY = 0;

// UI refs
const elMissionTitle = document.getElementById("mission-title");
const elMissionClock = document.getElementById("mission-clock");
const elMissionBar = document.getElementById("mission-progress-bar");
const elModeBadge = document.getElementById("mode-badge");
const elBrandPulse = document.getElementById("brand-pulse");
const elKpiFleet = document.getElementById("kpi-fleet");
const elKpiPayloads = document.getElementById("kpi-payloads");
const elKpiMapf = document.getElementById("kpi-mapf");
const elKpiTasks = document.getElementById("kpi-tasks");
const elKpiCbba = document.getElementById("kpi-cbba");
const elKpiWrench = document.getElementById("kpi-wrench");
const elDagPercent = document.getElementById("dag-percent");
const elDagList = document.getElementById("dag-list");
const elEventFeed = document.getElementById("event-feed");
const elBusCount = document.getElementById("bus-count");
const elInspector = document.getElementById("robot-inspector");
const elObsBanner = document.getElementById("obstacle-hint-banner");
const elMeshBanner = document.getElementById("mesh-mode-banner");
const elPartitionBanner = document.getElementById("partition-banner");
const elDoneBanner = document.getElementById("mission-done-banner");
const elDemoBanner = document.getElementById("autodemo-banner");
const btnPause = document.getElementById("btn-pause");
const btnObstacleMode = document.getElementById("btn-obstacle-mode");
const btnCloudOutage = document.getElementById("btn-cloud-outage");
const btnPartition = document.getElementById("btn-partition");
const btnView3D = document.getElementById("btn-view-3d");
const btnView2D = document.getElementById("btn-view-2d");
const btnLangEn = document.getElementById("btn-lang-en");
const btnLangEs = document.getElementById("btn-lang-es");
const btnAutoDemo = document.getElementById("btn-autodemo");
const sliderLoss = document.getElementById("slider-loss");
const elLossVal = document.getElementById("loss-val");

let lastDomSync = 0;

function tDict() {
  return I18N[lang] || I18N.es;
}

async function applyLanguage(newLang) {
  lang = newLang;
  await apiPost("/api/control/language", { lang: newLang });
  const d = tDict();
  btnLangEn.classList.toggle("active", lang === "en");
  btnLangEs.classList.toggle("active", lang === "es");

  document.getElementById("ui-subtitle").textContent = d.subtitle;
  document.getElementById("ui-fleet-lbl").textContent = d.fleet;
  document.getElementById("ui-speed-lbl").textContent = d.speed;
  document.getElementById("ui-planner-title").textContent = d.plannerTitle;
  document.getElementById("ui-preset-lbl").textContent = d.presetLabel;
  document.getElementById("ui-custom-lbl").textContent = d.customLabel;
  document.getElementById("custom-goal").placeholder = d.customPlaceholder;
  document.getElementById("btn-launch").textContent = d.launchBtn;
  document.getElementById("ui-chaos-title").textContent = d.chaosTitle;
  document.getElementById("ui-loss-lbl").textContent = d.lossLabel;
  document.getElementById("btn-fault").textContent = d.faultBtn;
  document.getElementById("btn-repair").textContent = d.repairBtn;
  document.getElementById("btn-obstacle-mode").textContent = d.obsBtn;
  document.getElementById("btn-clear-obs").textContent = d.clearObsBtn;
  document.getElementById("ui-show-paths").textContent = d.showPaths;
  document.getElementById("ui-show-mesh").textContent = d.showMesh;
  document.getElementById("ui-inspector-title").textContent = d.inspectorTitle;
  const hint = document.getElementById("ui-inspector-hint");
  if (hint) hint.textContent = d.inspectorHint;

  document.getElementById("ui-kpi-fleet").textContent = d.kpiFleet;
  document.getElementById("ui-kpi-payloads").textContent = d.kpiPayloads;
  document.getElementById("ui-kpi-mapf").textContent = d.kpiMapf;
  document.getElementById("ui-kpi-tasks").textContent = d.kpiTasks;
  document.getElementById("ui-kpi-cbba").textContent = d.kpiCbba;
  document.getElementById("ui-kpi-wrench").textContent = d.kpiWrench;

  elPartitionBanner.textContent = d.bannerPart;
  elMeshBanner.textContent = d.bannerMesh;
  elObsBanner.textContent = d.bannerObs;
  elDoneBanner.textContent = d.bannerDone;

  document.getElementById("ui-leg-carry").textContent = d.legCarry;
  document.getElementById("ui-leg-coop").textContent = d.legCoop;
  document.getElementById("ui-leg-work").textContent = d.legWork;
  document.getElementById("ui-leg-move").textContent = d.legMove;
  document.getElementById("ui-leg-stage").textContent = d.legStage;
  document.getElementById("ui-leg-charge").textContent = d.legCharge;
  document.getElementById("ui-leg-fault").textContent = d.legFault;
  document.getElementById("ui-dag-title").textContent = d.dagTitle;
  document.getElementById("ui-bus-title").textContent = d.busTitle;
  document.getElementById("ui-telemetry-title").textContent = d.telemetryTitle;

  const sel = document.getElementById("preset-select");
  for (const opt of sel.options) {
    if (d.presets[opt.value]) opt.textContent = d.presets[opt.value];
  }

  btnAutoDemo.textContent = demoActive ? d.demoStop : d.demoStart;
  if (latestFrame) syncDomPanels(latestFrame);
}

function resizeCanvas() {
  const rect = wrapper.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.max(1, Math.floor(rect.width * dpr));
  canvas.height = Math.max(1, Math.floor(rect.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  const sRect = sparkCanvas.getBoundingClientRect();
  sparkCanvas.width = Math.max(1, Math.floor(sRect.width * dpr));
  sparkCanvas.height = Math.max(1, Math.floor(58 * dpr));
  sparkCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
}

window.addEventListener("resize", resizeCanvas);
resizeCanvas();

async function apiPost(url, body = {}) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  return res.json();
}

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onmessage = (evt) => {
    const data = JSON.parse(evt.data);
    if (data.type === "frame") handleFrame(data);
  };
  ws.onclose = () => setTimeout(connectWebSocket, 1000);
}

function handleFrame(frame) {
  latestFrame = frame;
  for (const obs of frame.obstacles || []) {
    if (obs.discovered && !knownDiscoveredObs.has(obs.id)) {
      knownDiscoveredObs.add(obs.id);
      perceptionWaves.push({ x: obs.x, y: obs.y, r: obs.radius, alpha: 0.9 });
    }
  }
  const now = performance.now();
  if (now - lastDomSync > 240) {
    lastDomSync = now;
    const m = frame.metrics;
    telemetryHistory.push({
      prog: m.overall_progress * 100,
      rf: (m.network && m.network.delivery_pct) || 100,
      wrench: Math.min(100, ((m.max_wrench_n || 0) / 500) * 100),
    });
    if (telemetryHistory.length > 70) telemetryHistory.shift();
    syncDomPanels(frame);
    drawSparklines();
  }
}

function drawSparklines() {
  const rect = sparkCanvas.getBoundingClientRect();
  const w = rect.width;
  const h = 58;
  sparkCtx.clearRect(0, 0, w, h);
  if (telemetryHistory.length < 2) return;

  const drawSeries = (key, color) => {
    sparkCtx.beginPath();
    sparkCtx.strokeStyle = color;
    sparkCtx.lineWidth = 1.6;
    for (let i = 0; i < telemetryHistory.length; i++) {
      const x = (i / (telemetryHistory.length - 1)) * (w - 8) + 4;
      const y = h - 6 - (telemetryHistory[i][key] / 100) * (h - 12);
      if (i === 0) sparkCtx.moveTo(x, y);
      else sparkCtx.lineTo(x, y);
    }
    sparkCtx.stroke();
  };
  drawSeries("prog", "#10b981");
  drawSeries("rf", "#a855f7");
  drawSeries("wrench", "#fbbf24");
}

function syncDomPanels(frame) {
  const d = tDict();
  const m = frame.metrics;
  const net = m.network || { delivery_pct: 100, partition_active: false };
  const pct = Math.round(m.overall_progress * 100);
  const isMesh = !m.cloud_online;
  const isPart = Boolean(net.partition_active);

  elMissionTitle.textContent = frame.mission.title;
  elMissionClock.textContent = `${m.sim_time.toFixed(1)}s`;
  elMissionBar.style.width = `${pct}%`;

  elModeBadge.textContent = isPart ? d.badgePart : isMesh ? d.badgeMesh : d.badgeCloud;
  elModeBadge.classList.toggle("mesh-active", isMesh && !isPart);
  elModeBadge.classList.toggle("partition-active", isPart);
  elBrandPulse.classList.toggle("mesh", isMesh && !isPart);
  elBrandPulse.classList.toggle("partition", isPart);

  btnCloudOutage.classList.toggle("active", isMesh);
  btnCloudOutage.textContent = isMesh ? d.cloudRestore : d.cloudCut;

  btnPartition.classList.toggle("active", isPart);
  btnPartition.textContent = isPart ? d.partMerge : d.partCut;

  elPartitionBanner.classList.toggle("hidden", !isPart || obstacleMode || m.mission_completed);
  elMeshBanner.classList.toggle("hidden", !isMesh || isPart || obstacleMode || m.mission_completed);
  elDoneBanner.classList.toggle("hidden", !m.mission_completed);

  elKpiFleet.textContent = m.fleet_size;
  elKpiPayloads.textContent = `${m.payloads_delivered} (${m.rigid_transports})`;
  elKpiMapf.textContent = m.mapf_conflicts_avoided;
  elKpiTasks.textContent = `${m.completed_tasks}/${m.total_tasks}`;
  elKpiCbba.textContent = `${net.delivery_pct.toFixed(0)}% · ${m.cbba_rounds}`;
  elKpiWrench.textContent = `${m.impedance_brakes || 0} · ${(m.max_wrench_n || 0).toFixed(0)}N`;

  elDagPercent.textContent = `${pct}%`;
  elBusCount.textContent = `${m.bus_messages} msgs`;
  btnPause.textContent = m.paused ? d.resume : d.pause;

  document.querySelectorAll(".fleet-btn").forEach((b) => {
    b.classList.toggle("active", Number(b.dataset.size) === m.fleet_size);
  });

  renderDagPanel(frame.tasks);
  renderEventFeed(frame.events);
  if (selectedRobotId) refreshInspector(selectedRobotId);
}

function renderDagPanel(tasks) {
  const phases = new Map();
  for (const t of tasks) {
    if (!phases.has(t.phase)) phases.set(t.phase, { name: t.phase_name, tasks: [] });
    phases.get(t.phase).tasks.push(t);
  }
  let html = "";
  for (const [, group] of [...phases.entries()].sort((a, b) => a[0] - b[0])) {
    const done = group.tasks.filter((t) => t.status === "COMPLETED").length;
    const avgProg = group.tasks.reduce((acc, t) => acc + t.progress, 0) / group.tasks.length;
    html += `<div class="phase-group">
      <div class="phase-head">
        <span>${group.name}</span>
        <span class="mono">${done}/${group.tasks.length}</span>
      </div>
      <div class="phase-bar"><div style="width:${Math.round(avgProg * 100)}%"></div></div>`;
    for (const t of group.tasks.slice(0, 3)) {
      const icon = t.status === "COMPLETED" ? "✅" : t.status === "IN_PROGRESS" ? "⚙️" : t.status === "PENDING" ? "⏳" : "🔒";
      const badge = t.required_robots > 1 ? `<span class="task-badge">🤝 ${t.required_robots}</span>` : (t.material_type ? `<span class="task-badge">📦 BOM</span>` : "");
      html += `<div class="task-row"><span class="task-name">${icon} ${t.name}</span>${badge}</div>`;
    }
    if (group.tasks.length > 3) {
      html += `<div class="task-row"><span class="muted">+ ${group.tasks.length - 3} parallel tasks...</span></div>`;
    }
    html += `</div>`;
  }
  elDagList.innerHTML = html;
}

function renderEventFeed(events) {
  let html = "";
  for (const ev of events.slice(0, 20)) {
    html += `<div class="event-item ${ev.severity}">
      <div class="event-top">
        <span class="event-cat">[${ev.category}]</span>
        <span class="mono">${ev.sim_time.toFixed(1)}s</span>
      </div>
      <div>${ev.message}</div>
    </div>`;
  }
  elEventFeed.innerHTML = html;
}

async function refreshInspector(robotId) {
  try {
    const res = await fetch(`/api/robots/${robotId}`);
    if (!res.ok) { selectedRobotId = null; return; }
    const r = await res.json();
    const caps = r.capabilities.map((c) => `<span class="cap-tag">${c}</span>`).join("");
    elInspector.innerHTML = `
      <div style="display:flex;justify-content:space-between;align-items:center;">
        <strong style="font-size:13px;color:#22d3ee">${r.id}</strong>
        <span class="mono" style="font-size:10px;color:#94a3b8">${r.model_name}</span>
      </div>
      <div class="hint">S2: <strong style="color:#e2e8f0">${r.s2_model}</strong> · ${r.manufacturer}</div>
      <div class="inspector-grid">
        <div class="ins-box"><span>S1 State</span><strong>${r.status}</strong></div>
        <div class="ins-box"><span>Battery</span><strong>${r.battery.toFixed(1)}%</strong></div>
        <div class="ins-box"><span>Payload</span><strong>${r.carrying_payload_id || "None"}</strong></div>
        <div class="ins-box"><span>MAPF WPs</span><strong>${r.waypoints_remaining}</strong></div>
      </div>
      <div class="ins-box" style="margin-top:4px;">
        <span>HTN Task · Squad ${r.squad_id || "Solo"}</span>
        <strong>${r.current_task_name || "Standby"}</strong>
      </div>
      <div class="cap-tags">${caps}</div>
    `;
  } catch { /* ignore */ }
}

/* 45-Second Choreographed Executive Auto-Demo */
function stopAutoDemo() {
  for (const id of demoTimers) clearTimeout(id);
  demoTimers = [];
  demoActive = false;
  twin3d.autoOrbit = false;
  elDemoBanner.classList.add("hidden");
  btnAutoDemo.classList.remove("active");
  btnAutoDemo.textContent = tDict().demoStart;
}

async function startAutoDemo() {
  if (demoActive) {
    stopAutoDemo();
    return;
  }
  demoActive = true;
  viewMode = "3d";
  btnView3D.classList.add("active");
  btnView2D.classList.remove("active");
  btnAutoDemo.classList.add("active");
  btnAutoDemo.textContent = tDict().demoStop;
  elDemoBanner.classList.remove("hidden");
  twin3d.resetCamera();
  twin3d.autoOrbit = true;
  telemetryHistory = [];

  const setDemoText = (esTxt, enTxt) => {
    elDemoBanner.textContent = lang === "en" ? enTxt : esTxt;
  };

  setDemoText(
    "🎬 DEMO 1/4 · Centro de Datos IA (200 Humanoides · Transporte Rígido 140kg)",
    "🎬 DEMO 1/4 · AI Data Center (200 Humanoids · 140kg Rigid GPU Rack Transport)"
  );
  await apiPost("/api/network/packet-loss", { rate: 0.0 });
  sliderLoss.value = "0";
  elLossVal.textContent = "0%";
  await apiPost("/api/control/speed", { speed_multiplier: 2.0 });
  document.querySelectorAll(".speed-btn").forEach((b) => b.classList.toggle("active", b.dataset.speed === "2"));
  await apiPost("/api/mission", { preset_id: "datacenter", fleet_size: 200, lang });

  demoTimers.push(setTimeout(async () => {
    setDemoText(
      "🎬 DEMO 2/4 · Partición Split-Brain RF + 25% Pérdida Paquetes (CBBA sin Nube)",
      "🎬 DEMO 2/4 · Split-Brain RF Partition + 25% Packet Loss (Cloudless CBBA Mesh)"
    );
    await apiPost("/api/network/packet-loss", { rate: 0.25 });
    sliderLoss.value = "25";
    elLossVal.textContent = "25%";
    await apiPost("/api/network/partition");
  }, 12000));

  demoTimers.push(setTimeout(async () => {
    setDemoText(
      "🎬 DEMO 3/4 · Avería Súbita 10% Flota → Freno de Impedancia y Auto-Recuperación",
      "🎬 DEMO 3/4 · Sudden 10% Fleet Fault → Impedance Safe-Hold Brake & Auto-Recovery"
    );
    await apiPost("/api/chaos/fault", { fraction: 0.10 });
  }, 24000));

  demoTimers.push(setTimeout(async () => {
    setDemoText(
      "🎬 DEMO 4/4 · Reunificación de Islas RF + Escalado en Caliente a 500 Humanoides",
      "🎬 DEMO 4/4 · RF Island Merge + Hot-Scaling Live to 500 Humanoids"
    );
    await apiPost("/api/network/partition");
    await apiPost("/api/chaos/repair");
    await apiPost("/api/fleet/scale", { fleet_size: 500 });
  }, 34000));

  demoTimers.push(setTimeout(() => {
    stopAutoDemo();
  }, 45000));
}

/* 2D Engineering Radar Fallback */
function getTransform2D() {
  const rect = wrapper.getBoundingClientRect();
  const arenaW = latestFrame ? latestFrame.arena.width : 1200;
  const arenaH = latestFrame ? latestFrame.arena.height : 800;
  const scale = Math.min(rect.width / arenaW, rect.height / arenaH);
  const ox = (rect.width - arenaW * scale) / 2;
  const oy = (rect.height - arenaH * scale) / 2;
  return { scale, ox, oy, width: rect.width, height: rect.height, arenaW, arenaH };
}

function draw2D() {
  const t = getTransform2D();
  ctx.clearRect(0, 0, t.width, t.height);
  ctx.save();
  ctx.translate(t.ox, t.oy);
  ctx.scale(t.scale, t.scale);

  ctx.fillStyle = "#070c17";
  ctx.fillRect(0, 0, t.arenaW, t.arenaH);
  ctx.strokeStyle = "rgba(30, 45, 77, 0.36)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = 0; x <= t.arenaW; x += 40) { ctx.moveTo(x, 0); ctx.lineTo(x, t.arenaH); }
  for (let y = 0; y <= t.arenaH; y += 40) { ctx.moveTo(0, y); ctx.lineTo(t.arenaW, y); }
  ctx.stroke();

  if (!latestFrame) { ctx.restore(); return; }
  const nowSec = performance.now() / 1000;

  for (const z of latestFrame.zones) {
    ctx.save();
    ctx.fillStyle = `${z.color}10`;
    ctx.strokeStyle = `${z.color}70`;
    ctx.lineWidth = 1.4;
    ctx.fillRect(z.x, z.y, z.width, z.height);
    ctx.strokeRect(z.x, z.y, z.width, z.height);
    if (z.progress > 0) {
      ctx.fillStyle = `${z.color}22`;
      ctx.fillRect(z.x, z.y + z.height * (1 - z.progress), z.width, z.height * z.progress);
    }
    ctx.fillStyle = "#e2e8f0";
    ctx.font = "600 11.5px Inter, sans-serif";
    ctx.fillText(z.name, z.x + 8, z.y + 17);
    ctx.fillStyle = z.color;
    ctx.font = "700 11px Consolas, monospace";
    ctx.fillText(`${Math.round(z.progress * 100)}%`, z.x + z.width - 36, z.y + 17);
    ctx.restore();
  }

  for (const w of latestFrame.walls || []) {
    ctx.fillStyle = "#1e293b";
    ctx.strokeStyle = "#475569";
    ctx.lineWidth = 1.6;
    ctx.fillRect(w.x, w.y, w.width, w.height);
    ctx.strokeRect(w.x, w.y, w.width, w.height);
  }

  if (showPaths && latestFrame.sample_paths) {
    ctx.save();
    ctx.strokeStyle = "rgba(56, 189, 248, 0.28)";
    ctx.lineWidth = 1.2;
    ctx.setLineDash([4, 4]);
    for (const path of latestFrame.sample_paths) {
      if (path.length < 2) continue;
      ctx.beginPath();
      ctx.moveTo(path[0][0], path[0][1]);
      for (let i = 1; i < path.length; i++) ctx.lineTo(path[i][0], path[i][1]);
      ctx.stroke();
    }
    ctx.restore();
  }

  if (showDagLines && latestFrame.mesh_links && latestFrame.mesh_links.length > 0) {
    ctx.save();
    ctx.strokeStyle = `rgba(192, 132, 252, ${0.42 + 0.3 * Math.sin(nowSec * 5)})`;
    ctx.lineWidth = 1.3;
    for (const seg of latestFrame.mesh_links) {
      ctx.beginPath();
      ctx.moveTo(seg[0], seg[1]);
      ctx.lineTo(seg[2], seg[3]);
      ctx.stroke();
    }
    ctx.restore();
  }

  if (latestFrame.metrics.network && latestFrame.metrics.network.partition_active) {
    const px = latestFrame.metrics.network.partition_x || 600;
    ctx.save();
    ctx.strokeStyle = "#f43f5e";
    ctx.lineWidth = 3;
    ctx.setLineDash([8, 6]);
    ctx.beginPath();
    ctx.moveTo(px, 0);
    ctx.lineTo(px, t.arenaH);
    ctx.stroke();
    ctx.restore();
  }

  for (const bay of latestFrame.charging_bays) {
    ctx.save();
    ctx.beginPath();
    ctx.arc(bay.x, bay.y, 20, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(168, 85, 247, 0.14)";
    ctx.fill();
    ctx.strokeStyle = "rgba(168, 85, 247, 0.72)";
    ctx.stroke();
    ctx.fillStyle = "#d8b4fe";
    ctx.font = "700 10px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.fillText("⚡", bay.x, bay.y + 4);
    ctx.restore();
  }

  for (const obs of latestFrame.obstacles) {
    ctx.save();
    ctx.beginPath();
    ctx.arc(obs.x, obs.y, obs.radius, 0, Math.PI * 2);
    ctx.fillStyle = obs.discovered ? "rgba(244, 63, 94, 0.25)" : "rgba(245, 158, 11, 0.14)";
    ctx.strokeStyle = obs.discovered ? "#f43f5e" : "#f59e0b";
    ctx.lineWidth = 2;
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  for (const pl of latestFrame.payloads || []) {
    const isHeavy = pl.mass_kg >= 80;
    const isCarried = pl.carrier_ids && pl.carrier_ids.length > 0;
    ctx.save();
    ctx.translate(pl.x, pl.y);
    ctx.rotate(pl.heading || 0);
    if (isHeavy) {
      const len = pl.length || 44;
      ctx.fillStyle = pl.installed ? "rgba(16,185,129,0.75)" : isCarried ? "#fbbf24" : "rgba(245,158,11,0.55)";
      ctx.strokeStyle = isCarried ? "#fef08a" : "#f59e0b";
      ctx.fillRect(-len / 2, -5, len, 10);
      ctx.strokeRect(-len / 2, -5, len, 10);
    } else if (!pl.installed) {
      ctx.fillStyle = isCarried ? "#38bdf8" : "rgba(56,189,248,0.45)";
      ctx.fillRect(-5, -5, 10, 10);
    }
    ctx.restore();
  }

  const robotPos = new Map();
  for (const rb of latestFrame.robots) robotPos.set(rb[0], rb);

  if (showDagLines) {
    for (const sq of latestFrame.squads) {
      const isT = sq.stage === "RIGID_TRANSPORT";
      ctx.save();
      ctx.strokeStyle = isT ? "#fbbf24" : sq.synchronized ? "#22d3ee" : "rgba(249,115,22,0.5)";
      ctx.lineWidth = isT ? 2.2 : 1.6;
      for (const rid of sq.member_ids) {
        const rb = robotPos.get(rid);
        if (!rb) continue;
        ctx.beginPath();
        ctx.moveTo(sq.center_x, sq.center_y);
        ctx.lineTo(rb[1], rb[2]);
        ctx.stroke();
      }
      ctx.restore();
    }
  }

  const rRad = latestFrame.robots.length > 300 ? 3.8 : latestFrame.robots.length > 120 ? 5.0 : 6.2;
  for (const rb of latestFrame.robots) {
    const [id, x, y, statusCode] = rb;
    const meta = STATUS_META[statusCode] || STATUS_META[0];
    ctx.beginPath();
    ctx.arc(x, y, rRad, 0, Math.PI * 2);
    ctx.fillStyle = meta.color;
    ctx.fill();
    if (id === selectedRobotId) {
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 2;
      ctx.stroke();
    }
  }
  ctx.restore();
}

function drawLoop() {
  requestAnimationFrame(drawLoop);
  const rect = wrapper.getBoundingClientRect();
  if (viewMode === "3d") {
    twin3d.render(ctx, rect.width, rect.height, latestFrame, {
      statusMeta: STATUS_META,
      selectedRobotId,
      showPaths,
      showDagLines,
      perceptionWaves,
      labels: tDict(),
    });
  } else {
    draw2D();
  }
}

/* Pointer Orbit / Zoom / Click */
canvas.addEventListener("mousedown", (e) => {
  if (viewMode === "3d") {
    isDragging = true;
    dragMoved = false;
    lastMouseX = e.clientX;
    lastMouseY = e.clientY;
  }
});

window.addEventListener("mousemove", (e) => {
  if (!isDragging || viewMode !== "3d") return;
  const dx = e.clientX - lastMouseX;
  const dy = e.clientY - lastMouseY;
  if (Math.hypot(dx, dy) > 2) dragMoved = true;
  twin3d.orbit(dx, dy);
  lastMouseX = e.clientX;
  lastMouseY = e.clientY;
});

window.addEventListener("mouseup", () => { isDragging = false; });

canvas.addEventListener("wheel", (e) => {
  if (viewMode !== "3d") return;
  e.preventDefault();
  twin3d.adjustZoom(e.deltaY);
}, { passive: false });

canvas.addEventListener("dblclick", () => {
  if (viewMode === "3d") twin3d.resetCamera();
});

canvas.addEventListener("click", async (e) => {
  if (!latestFrame || dragMoved) return;
  const rect = canvas.getBoundingClientRect();
  const sx = e.clientX - rect.left;
  const sy = e.clientY - rect.top;

  if (obstacleMode) {
    let ax, ay;
    if (viewMode === "3d") {
      const floor = twin3d.screenToFloor(sx, sy, rect.width, rect.height);
      ax = floor.x;
      ay = floor.y;
    } else {
      const t = getTransform2D();
      ax = (sx - t.ox) / t.scale;
      ay = (sy - t.oy) / t.scale;
    }
    await apiPost("/api/world/obstacle", {
      x: Math.max(30, Math.min(latestFrame.arena.width - 30, ax)),
      y: Math.max(30, Math.min(latestFrame.arena.height - 30, ay)),
      radius: 44,
      label: "Corridor Hazard",
      immediate: false,
    });
    return;
  }

  if (viewMode === "3d") {
    selectedRobotId = twin3d.pickRobot(sx, sy);
  } else {
    const t = getTransform2D();
    const ax = (sx - t.ox) / t.scale;
    const ay = (sy - t.oy) / t.scale;
    let bestId = null;
    let bestDist = 22;
    for (const rb of latestFrame.robots) {
      const d = Math.hypot(rb[1] - ax, rb[2] - ay);
      if (d < bestDist) { bestDist = d; bestId = rb[0]; }
    }
    selectedRobotId = bestId;
  }
  if (selectedRobotId) refreshInspector(selectedRobotId);
});

/* Controls */
btnLangEn.addEventListener("click", () => applyLanguage("en"));
btnLangEs.addEventListener("click", () => applyLanguage("es"));
btnAutoDemo.addEventListener("click", startAutoDemo);

btnView3D.addEventListener("click", () => {
  viewMode = "3d";
  btnView3D.classList.add("active");
  btnView2D.classList.remove("active");
});

btnView2D.addEventListener("click", () => {
  viewMode = "2d";
  btnView2D.classList.add("active");
  btnView3D.classList.remove("active");
});

document.getElementById("btn-launch").addEventListener("click", async () => {
  stopAutoDemo();
  const preset = document.getElementById("preset-select").value;
  const customGoal = document.getElementById("custom-goal").value.trim();
  const activeFleetBtn = document.querySelector(".fleet-btn.active");
  const fleetSize = activeFleetBtn ? Number(activeFleetBtn.dataset.size) : 60;
  knownDiscoveredObs.clear();
  perceptionWaves = [];
  telemetryHistory = [];
  selectedRobotId = null;
  await apiPost("/api/mission", {
    preset_id: preset,
    fleet_size: fleetSize,
    custom_objective: customGoal || null,
    lang,
  });
});

document.querySelectorAll(".fleet-btn").forEach((btn) => {
  btn.addEventListener("click", async () => {
    const size = Number(btn.dataset.size);
    document.querySelectorAll(".fleet-btn").forEach((b) => b.classList.remove("active"));
    btn.classList.add("active");
    await apiPost("/api/fleet/scale", { fleet_size: size });
  });
});

document.querySelectorAll(".speed-btn").forEach((btn) => {
  btn.addEventListener("click", async () => {
    const spd = Number(btn.dataset.speed);
    document.querySelectorAll(".speed-btn").forEach((b) => b.classList.remove("active"));
    btn.classList.add("active");
    await apiPost("/api/control/speed", { speed_multiplier: spd });
  });
});

btnPause.addEventListener("click", async () => { await apiPost("/api/control/pause"); });
btnCloudOutage.addEventListener("click", async () => { await apiPost("/api/control/cloud-outage"); });
btnPartition.addEventListener("click", async () => { await apiPost("/api/network/partition"); });

sliderLoss.addEventListener("input", () => { elLossVal.textContent = `${sliderLoss.value}%`; });
sliderLoss.addEventListener("change", async () => {
  await apiPost("/api/network/packet-loss", { rate: Number(sliderLoss.value) / 100.0 });
});

document.getElementById("btn-fault").addEventListener("click", async () => {
  await apiPost("/api/chaos/fault", { fraction: 0.1 });
});
document.getElementById("btn-repair").addEventListener("click", async () => {
  await apiPost("/api/chaos/repair");
});
btnObstacleMode.addEventListener("click", () => {
  obstacleMode = !obstacleMode;
  btnObstacleMode.classList.toggle("active", obstacleMode);
  elObsBanner.classList.toggle("hidden", !obstacleMode);
});
document.getElementById("btn-clear-obs").addEventListener("click", async () => {
  await fetch("/api/world/obstacles", { method: "DELETE" });
  knownDiscoveredObs.clear();
});
document.getElementById("toggle-dag-lines").addEventListener("change", (e) => { showDagLines = e.target.checked; });
document.getElementById("toggle-paths").addEventListener("change", (e) => { showPaths = e.target.checked; });

connectWebSocket();
requestAnimationFrame(drawLoop);
