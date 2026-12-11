#!/usr/bin/env python3
"""
GD350 TMR — Interface Gráfica Web em Tempo Real (Wireframe 3D + Telemetria + Injeção de Falhas)
===============================================================================================

Servida diretamente em http://localhost:8765 (sem dependências externas — stdlib Python + HTML5/Canvas).
"""

from __future__ import annotations

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import TYPE_CHECKING, Any, Dict

if TYPE_CHECKING:
    from tmr_bench import TmrHardwareBench


UI_HTML = r"""<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>GD350 TMR — Simulador 3× Pixhawk em Ethernet</title>
<style>
  :root {
    --bg: #0b101b;
    --panel: #111827;
    --panel-2: #161f33;
    --border: #24304a;
    --text: #e5edf7;
    --muted: #8b9bb4;
    --fc0: #ff5252;
    --fc1: #22c55e;
    --fc2: #a855f7;
    --gold: #fbbf24;
    --danger: #ef4444;
    --ok: #10b981;
    --warn: #f59e0b;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: "Segoe UI", Inter, system-ui, -apple-system, sans-serif;
    overflow-x: hidden;
  }
  header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 12px 20px;
    background: #0e1525;
    border-bottom: 1px solid var(--border);
    gap: 12px;
    flex-wrap: wrap;
  }
  .brand {
    display: flex;
    align-items: center;
    gap: 12px;
  }
  .brand h1 {
    margin: 0;
    font-size: 16px;
    letter-spacing: 0.4px;
    font-weight: 700;
  }
  .brand .sub {
    font-size: 12px;
    color: var(--muted);
  }
  .status-pills {
    display: flex;
    align-items: center;
    gap: 10px;
    flex-wrap: wrap;
  }
  .pill {
    padding: 5px 11px;
    border-radius: 999px;
    font-size: 12px;
    font-weight: 600;
    background: var(--panel-2);
    border: 1px solid var(--border);
    display: inline-flex;
    align-items: center;
    gap: 6px;
  }
  .pill.ok { border-color: #059669; color: #34d399; background: rgba(16,185,129,0.12); }
  .pill.warn { border-color: #d97706; color: #fbbf24; background: rgba(245,158,11,0.12); }
  .pill.danger {
    border-color: #dc2626;
    color: #fca5a5;
    background: rgba(239,68,68,0.22);
    animation: pulse-danger 0.8s infinite alternate;
  }
  @keyframes pulse-danger {
    from { box-shadow: 0 0 0 0 rgba(239,68,68,0.5); }
    to { box-shadow: 0 0 14px 2px rgba(239,68,68,0.65); }
  }
  .dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    display: inline-block;
  }

  .layout {
    display: grid;
    grid-template-columns: minmax(460px, 1.25fr) minmax(420px, 1fr);
    gap: 14px;
    padding: 14px;
    max-width: 1700px;
    margin: 0 auto;
  }
  @media (max-width: 1080px) {
    .layout { grid-template-columns: 1fr; }
  }

  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 14px;
    position: relative;
  }
  .card-title {
    display: flex;
    align-items: center;
    justify-content: space-between;
    margin: 0 0 10px;
    font-size: 13px;
    font-weight: 700;
    color: #cbd5e1;
    text-transform: uppercase;
    letter-spacing: 0.6px;
  }
  .card-title .hint {
    font-size: 11px;
    font-weight: 400;
    color: var(--muted);
    text-transform: none;
    letter-spacing: 0;
  }

  /* 3D Wireframe Canvas */
  .viewport-wrap {
    position: relative;
    border-radius: 8px;
    overflow: hidden;
    background: radial-gradient(circle at 50% 42%, #131f38 0%, #090e18 75%);
    border: 1px solid #1e2a42;
  }
  #wireframeCanvas {
    width: 100%;
    height: 430px;
    display: block;
    cursor: grab;
  }
  #wireframeCanvas:active { cursor: grabbing; }
  .viewport-hud {
    position: absolute;
    left: 12px;
    top: 10px;
    pointer-events: none;
    font-size: 12px;
    line-height: 1.5;
    color: #cbd5e1;
    text-shadow: 0 1px 4px rgba(0,0,0,0.8);
    max-width: 66%;
  }
  .hud-test-box {
    margin-top: 6px;
    padding: 5px 9px;
    border-radius: 6px;
    background: rgba(11, 16, 27, 0.84);
    border: 1px solid rgba(56, 189, 248, 0.45);
    display: inline-block;
    max-width: 100%;
  }
  .hud-test-title {
    font-size: 12px;
    font-weight: 700;
    color: #f8fafc;
  }
  .hud-test-tag {
    color: #38bdf8;
    text-transform: uppercase;
    letter-spacing: 0.5px;
    margin-right: 5px;
  }
  .hud-test-step {
    font-size: 11px;
    color: #94a3b8;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    max-width: 420px;
  }
  .viewport-legend {
    position: absolute;
    right: 12px;
    bottom: 10px;
    display: flex;
    gap: 12px;
    font-size: 11px;
    background: rgba(11,16,27,0.78);
    padding: 5px 10px;
    border-radius: 6px;
    border: 1px solid rgba(255,255,255,0.08);
  }
  .legend-item { display: inline-flex; align-items: center; gap: 5px; }
  .viewport-btns {
    position: absolute;
    right: 10px;
    top: 10px;
    display: flex;
    gap: 6px;
  }
  .mini-btn {
    background: rgba(17,24,39,0.85);
    color: #cbd5e1;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 4px 8px;
    font-size: 11px;
    cursor: pointer;
  }
  .mini-btn:hover { background: #1e293b; color: #fff; }

  /* FC Cards */
  .fc-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 10px;
    margin-bottom: 12px;
  }
  @media (max-width: 720px) {
    .fc-grid { grid-template-columns: 1fr; }
  }
  .fc-card {
    background: var(--panel-2);
    border: 1.5px solid var(--border);
    border-radius: 10px;
    padding: 11px;
    transition: border-color 0.2s, box-shadow 0.2s, opacity 0.2s;
  }
  .fc-card.leader {
    border-color: var(--gold);
    box-shadow: 0 0 18px rgba(251, 191, 36, 0.25);
  }
  .fc-card.offline {
    opacity: 0.55;
    border-style: dashed;
    border-color: #64748b;
  }
  .fc-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    margin-bottom: 8px;
  }
  .fc-name {
    display: flex;
    align-items: center;
    gap: 7px;
    font-weight: 700;
    font-size: 14px;
  }
  .fc-badge {
    font-size: 10px;
    font-weight: 700;
    padding: 2px 7px;
    border-radius: 999px;
    text-transform: uppercase;
  }
  .fc-badge.leader { background: rgba(251,191,36,0.2); color: #fcd34d; border: 1px solid #f59e0b; }
  .fc-badge.slave { background: rgba(148,163,184,0.14); color: #94a3b8; border: 1px solid #334155; }
  .fc-badge.offline { background: rgba(239,68,68,0.18); color: #fca5a5; border: 1px solid #ef4444; }

  .kv {
    display: flex;
    justify-content: space-between;
    font-size: 12px;
    padding: 2px 0;
    color: #cbd5e1;
  }
  .kv span:first-child { color: var(--muted); }
  .score-bar-bg {
    height: 7px;
    background: #0b101b;
    border-radius: 4px;
    margin: 6px 0 8px;
    position: relative;
    overflow: hidden;
  }
  .score-bar-fill {
    height: 100%;
    border-radius: 4px;
    transition: width 0.15s;
  }
  .score-bar-mark {
    position: absolute;
    top: 0;
    bottom: 0;
    width: 1.5px;
    background: rgba(255,255,255,0.45);
  }
  .fc-actions {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 5px;
    margin-top: 8px;
  }
  button.btn {
    border: 1px solid var(--border);
    background: #1c2840;
    color: var(--text);
    border-radius: 6px;
    padding: 5px 7px;
    font-size: 11px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.15s, border-color 0.15s;
  }
  button.btn:hover { background: #263656; border-color: #475569; }
  button.btn:disabled { opacity: 0.42; cursor: not-allowed; }
  button.btn.warn { background: rgba(245,158,11,0.16); border-color: #b45309; color: #fcd34d; }
  button.btn.warn:hover { background: rgba(245,158,11,0.28); }
  button.btn.danger { background: rgba(239,68,68,0.16); border-color: #b91c1c; color: #fca5a5; }
  button.btn.danger:hover { background: rgba(239,68,68,0.3); }
  button.btn.ok { background: rgba(16,185,129,0.16); border-color: #047857; color: #6ee7b7; }
  button.btn.ok:hover { background: rgba(16,185,129,0.3); }

  /* Charts */
  .chart-canvas {
    width: 100%;
    height: 155px;
    display: block;
    background: #0c1322;
    border: 1px solid #1e2a42;
    border-radius: 6px;
  }

  /* Controls & Console */
  .row {
    display: flex;
    gap: 8px;
    align-items: center;
    flex-wrap: wrap;
    margin-bottom: 8px;
  }
  input, select {
    background: #0c1322;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 5px 8px;
    font-size: 12px;
  }
  input[type="number"] { width: 70px; }
  .log-box {
    background: #090e18;
    border: 1px solid #1e2a42;
    border-radius: 6px;
    padding: 8px;
    height: 145px;
    overflow-y: auto;
    font-family: Consolas, "Cascadia Code", monospace;
    font-size: 11px;
    line-height: 1.45;
    color: #cbd5e1;
  }
  .log-line.fault { color: #fca5a5; }
  .log-line.recovery { color: #6ee7b7; }
  .log-line.phase { color: #93c5fd; }
</style>
</head>
<body>

<header>
  <div class="brand">
    <div>
      <h1>GD350 TMR — Bancada 3× Pixhawk em Ethernet Virtual</h1>
      <div class="sub">Switch virtual <code>br-tmr</code> (UDP 14560) • 3 instâncias PX4 SITL reais (SIH + EKF2 + ControlAllocator)</div>
    </div>
  </div>
  <div class="status-pills">
    <span id="pillCluster" class="pill ok"><span class="dot" style="background:#34d399"></span>CONSENSO 3/3</span>
    <span id="pillLeader" class="pill"><span class="dot" style="background:#fbbf24"></span>Líder: —</span>
    <span id="pillEpoch" class="pill">Epoch: 0</span>
    <span id="pillMetrics" class="pill">Discord: 0ms | Split-Brain: 0ms</span>
    <button class="btn danger" onclick="shutdownBench()">Encerrar &amp; Salvar Relatório</button>
  </div>
</header>

<div class="layout">
  <!-- COLUNA ESQUERDA: Wireframe 3D + Gráficos ao vivo -->
  <div style="display:flex; flex-direction:column; gap:14px;">
    <div class="card">
      <div class="card-title">
        <span>GD350 Heavy Lifter — Wireframe 3D &amp; Arquitetura TMR</span>
        <span class="hint">Arraste para girar • Scroll para zoom • Pulsos = controle nos ESCs</span>
      </div>
      <div class="viewport-wrap">
        <canvas id="wireframeCanvas"></canvas>
        <div class="viewport-hud" id="hudOverlay">Aguardando telemetria...</div>
        <div class="viewport-btns">
          <button class="mini-btn" style="border-color:#047857;color:#6ee7b7" onclick="doAction({action:'takeoff'})">Decolar (5m)</button>
          <button class="mini-btn" style="border-color:#b45309;color:#fcd34d" onclick="doAction({action:'land'})">Pousar</button>
          <button class="mini-btn" onclick="resetCam()">Reset Câmera</button>
          <button class="mini-btn" onclick="toggleTopView()">Vista Topo</button>
        </div>
        <div class="viewport-legend">
          <span class="legend-item"><span class="dot" style="background:var(--fc0)"></span>PX4 #0</span>
          <span class="legend-item"><span class="dot" style="background:var(--fc1)"></span>PX4 #1</span>
          <span class="legend-item"><span class="dot" style="background:var(--fc2)"></span>PX4 #2</span>
          <span class="legend-item"><span class="dot" style="background:var(--gold)"></span>Líder Ativo</span>
        </div>
      </div>
    </div>

    <div class="card">
      <div class="card-title">
        <span>EKF Filtered Score (últimos 20s)</span>
        <span class="hint">Linha tracejada amarela = 0.35 (saudável) • vermelha = 0.75 (emergência)</span>
      </div>
      <canvas id="scoreChart" class="chart-canvas"></canvas>
    </div>

    <div class="card">
      <div class="card-title">
        <span>Líder Confirmado por Controladora (últimos 20s)</span>
        <span class="hint">Sobreposição das 3 linhas = consenso unânime</span>
      </div>
      <canvas id="leaderChart" class="chart-canvas" style="height:125px;"></canvas>
    </div>
  </div>

  <!-- COLUNA DIREITA: Cards das 3 FCs + Switch tc netem + Terminal NSH + Eventos -->
  <div style="display:flex; flex-direction:column; gap:14px;">
    <div class="card">
      <div class="card-title">
        <span>Controladoras de Voo (Injeção de Falhas em Tempo Real)</span>
        <span class="hint">Ações reais em <code>ip link</code>, <code>tc netem</code>, <code>SIGKILL</code> e NSH</span>
      </div>
      <div class="fc-grid" id="fcGrid"></div>
    </div>

    <div class="card">
      <div class="card-title">
        <span>Switch Ethernet Virtual (<code>tc qdisc netem</code>)</span>
        <span class="hint">Simula congestionamento, jitter e perda de pacotes UDP</span>
      </div>
      <div class="row">
        <label style="font-size:12px;color:var(--muted)">Alvo:</label>
        <select id="netemTarget">
          <option value="all">Todas (0, 1, 2)</option>
          <option value="0">PX4 #0</option>
          <option value="1">PX4 #1</option>
          <option value="2">PX4 #2</option>
        </select>
        <label style="font-size:12px;color:var(--muted)">Delay(ms):</label>
        <input id="netemDelay" type="number" value="1" min="0" step="1" />
        <label style="font-size:12px;color:var(--muted)">Jitter(ms):</label>
        <input id="netemJitter" type="number" value="0.5" min="0" step="0.5" />
        <label style="font-size:12px;color:var(--muted)">Perda(%):</label>
        <input id="netemLoss" type="number" value="0" min="0" max="100" step="1" />
        <button class="btn warn" onclick="applyNetem()">Aplicar</button>
        <button class="btn ok" onclick="resetNetem()">Normal (1ms/0%)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-title">
        <span>Console NSH Direto nas Pixhawks</span>
        <span class="hint">Ex: <code>sensor_can_publisher status</code>, <code>listener ekf_score -n 1</code></span>
      </div>
      <div class="row">
        <select id="cmdNode">
          <option value="0">PX4 #0</option>
          <option value="1">PX4 #1</option>
          <option value="2">PX4 #2</option>
        </select>
        <input id="cmdText" type="text" style="flex:1;min-width:180px" value="sensor_can_publisher status"
               onkeydown="if(event.key==='Enter') sendNshCmd()" />
        <button class="btn ok" onclick="sendNshCmd()">Enviar</button>
      </div>
      <div class="log-box" id="nshOutput">Saída dos comandos NSH aparecerá aqui...</div>
    </div>

    <div class="card">
      <div class="card-title">
        <span>Log de Eventos da Bancada</span>
        <span class="hint">Transições, falhas e recuperações</span>
      </div>
      <div class="log-box" id="eventLog" style="height:125px;"></div>
    </div>
  </div>
</div>

<script>
const FC_COLORS = ["#ff5252", "#22c55e", "#a855f7"];
const FC_RGB    = [[255,82,82], [34,197,94], [168,85,247]];

let state = null;
let camYaw = -0.62;
let camPitch = 0.48;
let camZoom = 0.94;
let dragging = false;
let lastMouse = {x: 0, y: 0};
let animTime = 0;

function resetCam() { camYaw = -0.62; camPitch = 0.48; camZoom = 0.94; }
function toggleTopView() {
  if (Math.abs(camPitch - 1.48) < 0.1) { resetCam(); }
  else { camYaw = 0.0; camPitch = 1.48; camZoom = 0.96; }
}

const wfCanvas = document.getElementById("wireframeCanvas");
wfCanvas.addEventListener("mousedown", e => { dragging = true; lastMouse = {x: e.clientX, y: e.clientY}; });
window.addEventListener("mouseup", () => { dragging = false; });
window.addEventListener("mousemove", e => {
  if (!dragging) return;
  camYaw += (e.clientX - lastMouse.x) * 0.008;
  camPitch = Math.max(-1.45, Math.min(1.52, camPitch + (e.clientY - lastMouse.y) * 0.008));
  lastMouse = {x: e.clientX, y: e.clientY};
});
wfCanvas.addEventListener("wheel", e => {
  e.preventDefault();
  camZoom = Math.max(0.55, Math.min(2.0, camZoom * (e.deltaY > 0 ? 0.93 : 1.07)));
}, { passive: false });

// --- Matemática 3D (rotação por quatérnio + câmera orbital) ---
function quatToMat(q) {
  const [w, x, y, z] = q;
  const n = Math.hypot(w, x, y, z) || 1;
  const qw=w/n, qx=x/n, qy=y/n, qz=z/n;
  return [
    [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
    [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
    [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
  ];
}
function mulMatVec(m, v) {
  return [
    m[0][0]*v[0] + m[0][1]*v[1] + m[0][2]*v[2],
    m[1][0]*v[0] + m[1][1]*v[1] + m[1][2]*v[2],
    m[2][0]*v[0] + m[2][1]*v[1] + m[2][2]*v[2],
  ];
}
function project3D(pt, W, H, attMat) {
  // Corpo NED -> cena visual (x=frente, y=direita, z=cima)
  let p = attMat ? mulMatVec(attMat, pt) : pt;
  // Rotação da câmera (yaw em Z, pitch em X)
  const cy = Math.cos(camYaw), sy = Math.sin(camYaw);
  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const x1 = p[0]*cy - p[1]*sy;
  const y1 = p[0]*sy + p[1]*cy;
  const z1 = p[2];
  const y2 = y1*cp - z1*sp;
  const z2 = y1*sp + z1*cp;

  const dist = 6.2 / camZoom;
  const fov = Math.min(W, H) * 1.06;
  const depth = dist + y2;
  const scale = fov / Math.max(0.4, depth);
  return { x: W * 0.5 + x1 * scale, y: H * 0.56 - z2 * scale, depth, scale };
}

function drawLine3D(ctx, a, b, W, H, attMat, color, width=1.4, dash=[]) {
  const pa = project3D(a, W, H, attMat);
  const pb = project3D(b, W, H, attMat);
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  if (dash.length) ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(pa.x, pa.y);
  ctx.lineTo(pb.x, pb.y);
  ctx.stroke();
  ctx.restore();
}

function drawBox3D(ctx, cx, cy, cz, sx, sy, sz, W, H, attMat, strokeCol, fillCol, lineW=1.6, dash=[]) {
  const hx=sx/2, hy=sy/2, hz=sz/2;
  const v = [
    [cx-hx, cy-hy, cz-hz], [cx+hx, cy-hy, cz-hz], [cx+hx, cy+hy, cz-hz], [cx-hx, cy+hy, cz-hz],
    [cx-hx, cy-hy, cz+hz], [cx+hx, cy-hy, cz+hz], [cx+hx, cy+hy, cz+hz], [cx-hx, cy+hy, cz+hz],
  ];
  const pv = v.map(p => project3D(p, W, H, attMat));
  const faces = [
    [0,1,2,3], [4,5,6,7], [0,1,5,4], [2,3,7,6], [1,2,6,5], [0,3,7,4]
  ];
  if (fillCol) {
    ctx.save();
    ctx.fillStyle = fillCol;
    for (const f of faces) {
      ctx.beginPath();
      ctx.moveTo(pv[f[0]].x, pv[f[0]].y);
      for (let i=1; i<4; i++) ctx.lineTo(pv[f[i]].x, pv[f[i]].y);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }
  const edges = [
    [0,1],[1,2],[2,3],[3,0], [4,5],[5,6],[6,7],[7,4], [0,4],[1,5],[2,6],[3,7]
  ];
  ctx.save();
  ctx.strokeStyle = strokeCol;
  ctx.lineWidth = lineW;
  if (dash.length) ctx.setLineDash(dash);
  ctx.beginPath();
  for (const [i,j] of edges) {
    ctx.moveTo(pv[i].x, pv[i].y);
    ctx.lineTo(pv[j].x, pv[j].y);
  }
  ctx.stroke();
  ctx.restore();
  return project3D([cx, cy, cz + hz + 0.08], W, H, attMat);
}

function drawCircle3D(ctx, cx, cy, cz, r, segs, W, H, attMat, color, width=1.3, dash=[]) {
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  if (dash.length) ctx.setLineDash(dash);
  ctx.beginPath();
  for (let i=0; i<=segs; i++) {
    const a = (i / segs) * Math.PI * 2;
    const p = project3D([cx + Math.cos(a)*r, cy + Math.sin(a)*r, cz], W, H, attMat);
    if (i === 0) ctx.moveTo(p.x, p.y);
    else ctx.lineTo(p.x, p.y);
  }
  ctx.stroke();
  ctx.restore();
}

function renderWireframe() {
  const rect = wfCanvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const W = Math.max(300, Math.floor(rect.width));
  const H = Math.max(300, Math.floor(rect.height));
  if (wfCanvas.width !== W * dpr || wfCanvas.height !== H * dpr) {
    wfCanvas.width = W * dpr;
    wfCanvas.height = H * dpr;
  }
  const ctx = wfCanvas.getContext("2d");
  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, W, H);

  // Grade de referência no solo (estática)
  for (let g = -2.5; g <= 2.51; g += 0.5) {
    drawLine3D(ctx, [g, -2.5, -0.58], [g, 2.5, -0.58], W, H, null, "rgba(100,116,139,0.14)", 1.0);
    drawLine3D(ctx, [-2.5, g, -0.58], [2.5, g, -0.58], W, H, null, "rgba(100,116,139,0.14)", 1.0);
  }

  // Atitude vinda do líder (ou identidade se indisponível)
  let attMat = null;
  if (state && state.leader_q && state.leader_q.every(Number.isFinite)) {
    // Converte NED -> cena visual (inverte y e z do quatérnio para visualização intuitiva)
    const [qw, qx, qy, qz] = state.leader_q;
    attMat = quatToMat([qw, qx, -qy, -qz]);
  }

  const leaderId = state ? state.consensus_leader : -1;
  const leaderCol = leaderId >= 0 ? FC_COLORS[leaderId] : "#64748b";
  const nodes = state ? state.nodes : {};
  const pulse = 0.5 + 0.5 * Math.sin(animTime * 6.0);

  // Elevação visual da aeronave acima do solo proporcional à altitude real (0..5m -> 0..1.15 unid. 3D)
  const altM = (state && Number.isFinite(state.altitude_m)) ? state.altitude_m : 0.0;
  const liftZ = Math.min(1.25, altM * 0.22);
  const inFlight = !!(state && state.in_flight);

  function liftPt(pt) {
    return [pt[0], pt[1], pt[2] + liftZ];
  }
  function projAir(pt, m) {
    const rot = m ? mulMatVec(m, pt) : pt;
    return project3D([rot[0], rot[1], rot[2] + liftZ], W, H, null);
  }
  function drawAirLine(a, b, color, width=1.4, dash=[]) {
    const pa = projAir(a, attMat), pb = projAir(b, attMat);
    ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width;
    if (dash.length) ctx.setLineDash(dash);
    ctx.beginPath(); ctx.moveTo(pa.x, pa.y); ctx.lineTo(pb.x, pb.y); ctx.stroke(); ctx.restore();
  }
  // Linha vertical de referência até a sombra no solo quando em voo
  if (liftZ > 0.03) {
    const pAir = project3D([0, 0, liftZ - 0.20], W, H, null);
    const pGnd = project3D([0, 0, -0.58], W, H, null);
    ctx.save();
    ctx.strokeStyle = "rgba(56,189,248,0.45)";
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(pAir.x, pAir.y); ctx.lineTo(pGnd.x, pGnd.y); ctx.stroke();
    ctx.fillStyle = "rgba(56,189,248,0.22)";
    ctx.beginPath(); ctx.ellipse(pGnd.x, pGnd.y, 38, 14, 0, 0, Math.PI * 2); ctx.fill();
    ctx.restore();
  }

  // Wrapper de projeto elevando toda a aeronave por liftZ
  const _origProj = project3D;
  const projectAir = (pt, w2, h2, m) => {
    const r = m ? mulMatVec(m, pt) : pt;
    return _origProj([r[0], r[1], r[2] + liftZ], w2, h2, null);
  };
  const drawLineAir = (c, a, b, w2, h2, m, col, lw=1.4, d=[]) => {
    const pa = projectAir(a, w2, h2, m), pb = projectAir(b, w2, h2, m);
    c.save(); c.strokeStyle = col; c.lineWidth = lw;
    if (d.length) c.setLineDash(d);
    c.beginPath(); c.moveTo(pa.x, pa.y); c.lineTo(pb.x, pb.y); c.stroke(); c.restore();
  };
  const drawCircleAir = (c, cx, cy, cz, r, segs, w2, h2, m, col, lw=1.3, d=[]) => {
    c.save(); c.strokeStyle = col; c.lineWidth = lw;
    if (d.length) c.setLineDash(d);
    c.beginPath();
    for (let i=0; i<=segs; i++) {
      const ang = (i/segs)*Math.PI*2;
      const p = projectAir([cx+Math.cos(ang)*r, cy+Math.sin(ang)*r, cz], w2, h2, m);
      if (i===0) c.moveTo(p.x, p.y); else c.lineTo(p.x, p.y);
    }
    c.stroke(); c.restore();
  };
  const drawBoxAir = (c, cx, cy, cz, sx, sy, sz, w2, h2, m, scol, fcol, lw=1.6, d=[]) => {
    const hx=sx/2, hy=sy/2, hz=sz/2;
    const v = [
      [cx-hx,cy-hy,cz-hz],[cx+hx,cy-hy,cz-hz],[cx+hx,cy+hy,cz-hz],[cx-hx,cy+hy,cz-hz],
      [cx-hx,cy-hy,cz+hz],[cx+hx,cy-hy,cz+hz],[cx+hx,cy+hy,cz+hz],[cx-hx,cy+hy,cz+hz],
    ];
    const pv = v.map(p => projectAir(p, w2, h2, m));
    if (fcol) {
      c.save(); c.fillStyle = fcol;
      for (const f of [[0,1,2,3],[4,5,6,7],[0,1,5,4],[2,3,7,6],[1,2,6,5],[0,3,7,4]]) {
        c.beginPath(); c.moveTo(pv[f[0]].x, pv[f[0]].y);
        for (let k=1; k<4; k++) c.lineTo(pv[f[k]].x, pv[f[k]].y);
        c.closePath(); c.fill();
      }
      c.restore();
    }
    c.save(); c.strokeStyle = scol; c.lineWidth = lw;
    if (d.length) c.setLineDash(d);
    c.beginPath();
    for (const [i,j] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]) {
      c.moveTo(pv[i].x, pv[i].y); c.lineTo(pv[j].x, pv[j].y);
    }
    c.stroke(); c.restore();
    return projectAir([cx, cy, cz + hz + 0.08], w2, h2, m);
  };

  // --- Helpers de malha wireframe 3D para o GD350 Heavy Lifter (VTOL QuadPlane Coaxial) ---
  const drawQuadAir = (pts, strokeCol, fillCol, lw=1.2) => {
    const pv = pts.map(p => projectAir(p, W, H, attMat));
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(pv[0].x, pv[0].y);
    for (let i = 1; i < pv.length; i++) ctx.lineTo(pv[i].x, pv[i].y);
    ctx.closePath();
    if (fillCol) { ctx.fillStyle = fillCol; ctx.fill(); }
    if (strokeCol) { ctx.strokeStyle = strokeCol; ctx.lineWidth = lw; ctx.stroke(); }
    ctx.restore();
  };

  // Disco circular no plano YZ (para hélices puller frontal e pusher traseira)
  const drawCircleYZAir = (cx, cy, cz, r, segs, col, lw=1.1, dash=[]) => {
    ctx.save();
    ctx.strokeStyle = col;
    ctx.lineWidth = lw;
    if (dash.length) ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i <= segs; i++) {
      const ang = (i / segs) * Math.PI * 2;
      const p = projectAir([cx, cy + Math.cos(ang) * r, cz + Math.sin(ang) * r], W, H, attMat);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  };

  // Seção transversal octogonal arredondada da fuselagem em uma estação X
  const fuseRing = (x, wy, zTop, zBot) => {
    const zm = (zTop + zBot) * 0.5;
    const hz = (zTop - zBot) * 0.5;
    const c = 0.72;
    return [
      [x, -wy * c, zTop],
      [x,  wy * c, zTop],
      [x,  wy,     zm + hz * 0.42],
      [x,  wy,     zm - hz * 0.42],
      [x,  wy * c, zBot],
      [x, -wy * c, zBot],
      [x, -wy,     zm - hz * 0.42],
      [x, -wy,     zm + hz * 0.42],
    ];
  };

  // 1) FUSELAGEM CENTRAL AERODINÂMICA (nariz branco, centro verde, cauda branca)
  const fuseStations = [
    { x:  1.02, wy: 0.05, zt:  0.04, zb: -0.05, seg: "nose" },
    { x:  0.88, wy: 0.17, zt:  0.11, zb: -0.14, seg: "nose" },
    { x:  0.56, wy: 0.27, zt:  0.19, zb: -0.19, seg: "nose" },
    { x:  0.34, wy: 0.30, zt:  0.22, zb: -0.20, seg: "mid"  },
    { x: -0.26, wy: 0.30, zt:  0.22, zb: -0.20, seg: "mid"  },
    { x: -0.58, wy: 0.24, zt:  0.18, zb: -0.15, seg: "tail" },
    { x: -0.82, wy: 0.08, zt:  0.08, zb: -0.04, seg: "tail" },
  ];
  const rings = fuseStations.map(s => fuseRing(s.x, s.wy, s.zt, s.zb));
  for (let si = 0; si < rings.length; si++) {
    const r = rings[si];
    const isMid = fuseStations[si].seg === "mid";
    const ringCol = isMid ? "rgba(34,197,94,0.62)" : "rgba(203,213,225,0.48)";
    for (let k = 0; k < r.length; k++) {
      drawLineAir(ctx, r[k], r[(k + 1) % r.length], W, H, attMat, ringCol, isMid ? 1.3 : 1.05);
    }
    if (si < rings.length - 1) {
      const rNext = rings[si + 1];
      const greenSpan = (fuseStations[si].seg === "mid" && fuseStations[si + 1].seg === "mid");
      const strCol = greenSpan ? "rgba(34,197,94,0.58)" : "rgba(203,213,225,0.44)";
      const fillSpan = greenSpan ? "rgba(22,163,74,0.09)" : "rgba(148,163,184,0.05)";
      for (let k = 0; k < r.length; k++) {
        const kn = (k + 1) % r.length;
        drawQuadAir([r[k], r[kn], rNext[kn], rNext[k]], null, fillSpan, 0);
        drawLineAir(ctx, r[k], rNext[k], W, H, attMat, strCol, greenSpan ? 1.35 : 1.1);
      }
    }
  }
  // Escotilha superior da baia de aviônica (quadrado cinza no topo verde da foto)
  drawQuadAir(
    [[0.16, -0.12, 0.225], [0.16, 0.12, 0.225], [-0.10, 0.12, 0.225], [-0.10, -0.12, 0.225]],
    "rgba(226,232,240,0.55)", "rgba(148,163,184,0.14)", 1.1
  );

  // Seta discreta indicando FRENTE / PROA
  drawLineAir(ctx, [1.14, 0, 0.02], [1.46, 0, 0.02], W, H, attMat, "#38bdf8", 1.8);
  drawLineAir(ctx, [1.46, 0, 0.02], [1.35, 0.07, 0.02], W, H, attMat, "#38bdf8", 1.8);
  drawLineAir(ctx, [1.46, 0, 0.02], [1.35, -0.07, 0.02], W, H, attMat, "#38bdf8", 1.8);
  const noseP = projectAir([1.60, 0, 0.04], W, H, attMat);
  ctx.fillStyle = "#38bdf8";
  ctx.font = "bold 10px Segoe UI";
  ctx.textAlign = "center";
  ctx.fillText("FRENTE", noseP.x, noseP.y);

  // 2) PROPULSORES DE CRUZEIRO: Puller (nariz) + Pusher (cauda)
  const cruiseSpin = animTime * (inFlight ? 14.0 : 2.5);
  // Puller frontal
  drawCircleYZAir(1.06, 0, -0.01, 0.24, 18, "rgba(148,163,184,0.38)", 1.0, [4, 4]);
  drawLineAir(ctx, [1.06, -Math.cos(cruiseSpin)*0.23, -0.01 - Math.sin(cruiseSpin)*0.23],
                   [1.06,  Math.cos(cruiseSpin)*0.23, -0.01 + Math.sin(cruiseSpin)*0.23],
                   W, H, attMat, "rgba(226,232,240,0.72)", 2.0);
  // Pusher traseiro
  drawCircleYZAir(-0.86, 0, 0.02, 0.22, 18, "rgba(148,163,184,0.38)", 1.0, [4, 4]);
  drawLineAir(ctx, [-0.86, -Math.cos(-cruiseSpin)*0.21, 0.02 - Math.sin(-cruiseSpin)*0.21],
                   [-0.86,  Math.cos(-cruiseSpin)*0.21, 0.02 + Math.sin(-cruiseSpin)*0.21],
                   W, H, attMat, "rgba(226,232,240,0.72)", 2.0);

  // 3) ASA PRINCIPAL ALTA (seção central verde + pontas longas amarelas afiladas)
  const drawWingSegment = (y0, le0, te0, z0, th0, y1, le1, te1, z1, th1, strokeCol, fillCol) => {
    const mid0 = (le0 + te0) * 0.5 + (le0 - te0) * 0.16;
    const mid1 = (le1 + te1) * 0.5 + (le1 - te1) * 0.16;
    const sec0 = [[le0, y0, z0], [mid0, y0, z0 + th0], [te0, y0, z0], [mid0, y0, z0 - th0 * 0.45]];
    const sec1 = [[le1, y1, z1], [mid1, y1, z1 + th1], [te1, y1, z1], [mid1, y1, z1 - th1 * 0.45]];
    // Faces translúcidas superior/inferior
    drawQuadAir([sec0[0], sec0[1], sec1[1], sec1[0]], null, fillCol, 0);
    drawQuadAir([sec0[1], sec0[2], sec1[2], sec1[1]], null, fillCol, 0);
    // Longarinas e bordos (LE, spar, TE)
    drawLineAir(ctx, sec0[0], sec1[0], W, H, attMat, strokeCol, 1.8);
    drawLineAir(ctx, sec0[1], sec1[1], W, H, attMat, strokeCol, 1.15);
    drawLineAir(ctx, sec0[2], sec1[2], W, H, attMat, strokeCol, 1.5);
    drawLineAir(ctx, sec0[3], sec1[3], W, H, attMat, strokeCol, 0.9);
    // Costelas nas duas extremidades
    for (const s of [sec0, sec1]) {
      for (let k = 0; k < 4; k++) {
        drawLineAir(ctx, s[k], s[(k + 1) % 4], W, H, attMat, strokeCol, 1.05);
      }
    }
  };
  for (const side of [-1, 1]) {
    // Raiz verde (do centro até o boom)
    drawWingSegment(
      side * 0.28, 0.34, -0.24, 0.18, 0.065,
      side * 0.80, 0.32, -0.22, 0.18, 0.060,
      "rgba(34,197,94,0.82)", "rgba(34,197,94,0.12)"
    );
    // Seção externa amarela 1 (boom -> meio da asa)
    drawWingSegment(
      side * 0.80, 0.32, -0.22, 0.18, 0.060,
      side * 1.58, 0.24, -0.17, 0.20, 0.048,
      "rgba(250,204,21,0.84)", "rgba(250,204,21,0.11)"
    );
    // Seção externa amarela 2 (meio -> ponta de asa)
    drawWingSegment(
      side * 1.58, 0.24, -0.17, 0.20, 0.048,
      side * 2.38, 0.15, -0.13, 0.22, 0.032,
      "rgba(250,204,21,0.88)", "rgba(250,204,21,0.13)"
    );
  }

  // 4) BOOMS DUPLOS LONGITUDINAIS + ESTRUTURA DE APOIO (V-struts até a fuselagem) + CAUDA EM H
  const boomY = 0.78;
  const boomZ = -0.02;
  for (const side of [-1, 1]) {
    const by = side * boomY;
    // Viga principal do boom (da ponta VTOL dianteira até o estabilizador vertical)
    drawBoxAir(ctx, -0.16, by, boomZ, 2.74, 0.09, 0.08, W, H, attMat, "rgba(203,213,225,0.68)", "rgba(148,163,184,0.12)", 1.3);
    // Pylon conectando o boom à parte inferior da asa
    drawBoxAir(ctx, 0.05, by, 0.08, 0.42, 0.07, 0.14, W, H, attMat, "rgba(148,163,184,0.55)", "rgba(30,41,59,0.22)", 1.1);
    // Hastes diagonais (struts) da barriga da fuselagem aos booms (visível na foto)
    drawLineAir(ctx, [0.46, side * 0.22, -0.18], [0.64, by, boomZ - 0.04], W, H, attMat, "rgba(203,213,225,0.58)", 1.6);
    drawLineAir(ctx, [-0.24, side * 0.22, -0.18], [-0.36, by, boomZ - 0.04], W, H, attMat, "rgba(203,213,225,0.48)", 1.4);

    // Estabilizador vertical (deriva superior + aleta ventral inferior como na foto)
    const finUpper = [
      [-1.18, by, boomZ + 0.04],
      [-1.50, by, boomZ + 0.04],
      [-1.60, by, 0.56],
      [-1.30, by, 0.56],
    ];
    drawQuadAir(finUpper, "rgba(203,213,225,0.78)", "rgba(203,213,225,0.10)", 1.5);
    // Detalhe verde/amarelo no topo da deriva
    drawQuadAir(
      [[-1.27, by, 0.43], [-1.57, by, 0.43], [-1.60, by, 0.56], [-1.30, by, 0.56]],
      "rgba(34,197,94,0.72)", "rgba(34,197,94,0.18)", 1.1
    );
    // Aleta ventral inferior
    const finLower = [
      [-1.26, by, boomZ - 0.04],
      [-1.50, by, boomZ - 0.04],
      [-1.54, by, -0.34],
      [-1.40, by, -0.34],
    ];
    drawQuadAir(finLower, "rgba(203,213,225,0.68)", "rgba(148,163,184,0.08)", 1.3);
  }

  // Estabilizador horizontal alto (amarelo) unindo as duas derivas (H-tail)
  const htailSegs = [-boomY, -boomY * 0.35, boomY * 0.35, boomY];
  for (let hi = 0; hi < htailSegs.length - 1; hi++) {
    drawWingSegment(
      htailSegs[hi],     -1.30, -1.60, 0.56, 0.025,
      htailSegs[hi + 1], -1.30, -1.60, 0.56, 0.025,
      "rgba(250,204,21,0.86)", "rgba(250,204,21,0.14)"
    );
  }

  // 5) 4 CONJUNTOS DE ROTORES VTOL COAXIAIS (8 hélices: superior + inferior em cada ponto)
  const vtolPods = [
    { x:  1.14, y:  boomY, label: "M1" },
    { x: -0.92, y: -boomY, label: "M2" },
    { x:  1.14, y: -boomY, label: "M3" },
    { x: -0.92, y:  boomY, label: "M4" },
  ];

  // Controladoras Pixhawk (#0, #1, #2) posicionadas no CENTRO da fuselagem
  const fcPositions = [
    { id: 0, x:  0.04, y: -0.15, z: 0.02 },
    { id: 1, x:  0.04, y:  0.00, z: 0.02 },
    { id: 2, x:  0.04, y:  0.15, z: 0.02 },
  ];

  for (let ai = 0; ai < vtolPods.length; ai++) {
    const pod = vtolPods[ai];
    const zTop = boomZ + 0.09;
    const zBot = boomZ - 0.11;
    const rotorColor = leaderId >= 0 ? leaderCol : "rgba(148,163,184,0.35)";

    // Eixo/cubo coaxial atravessando o boom
    drawLineAir(ctx, [pod.x, pod.y, zBot], [pod.x, pod.y, zTop], W, H, attMat, "#cbd5e1", 2.2);
    drawCircleAir(ctx, pod.x, pod.y, zTop, 0.075, 12, W, H, attMat, "#94a3b8", 1.3);
    drawCircleAir(ctx, pod.x, pod.y, zBot, 0.075, 12, W, H, attMat, "#94a3b8", 1.2);

    // Discos das hélices coaxiais (superior e inferior)
    drawCircleAir(ctx, pod.x, pod.y, zTop, 0.42, 24, W, H, attMat, rotorColor, leaderId >= 0 ? 1.45 : 1.0, [5, 4]);
    drawCircleAir(ctx, pod.x, pod.y, zBot, 0.42, 24, W, H, attMat, rotorColor, leaderId >= 0 ? 1.05 : 0.75, [3, 5]);

    // Pás giratórias coaxiais em contra-rotação
    const rate = inFlight ? 26.0 : (leaderId >= 0 ? 8.5 : 1.5);
    const spinTop = animTime * rate * (ai % 2 === 0 ? 1 : -1) + ai * 0.9;
    const spinBot = -animTime * rate * (ai % 2 === 0 ? 1 : -1) + ai * 0.9 + 1.1;
    drawLineAir(ctx,
      [pod.x - Math.cos(spinTop)*0.40, pod.y - Math.sin(spinTop)*0.40, zTop],
      [pod.x + Math.cos(spinTop)*0.40, pod.y + Math.sin(spinTop)*0.40, zTop],
      W, H, attMat, "rgba(241,245,249,0.82)", 2.0
    );
    drawLineAir(ctx,
      [pod.x - Math.cos(spinBot)*0.40, pod.y - Math.sin(spinBot)*0.40, zBot],
      [pod.x + Math.cos(spinBot)*0.40, pod.y + Math.sin(spinBot)*0.40, zBot],
      W, H, attMat, "rgba(203,213,225,0.58)", 1.6
    );

    const mp = projectAir([pod.x + (pod.x > 0 ? 0.14 : -0.14), pod.y * 1.16, zTop + 0.12], W, H, attMat);
    ctx.fillStyle = "rgba(148,163,184,0.8)";
    ctx.font = "bold 10px monospace";
    ctx.textAlign = "center";
    ctx.fillText(`${pod.label}×2`, mp.x, mp.y);

    // Pulso animado do LÍDER (centro da fuselagem) para os 4 conjuntos coaxiais (ESCs)
    if (leaderId >= 0) {
      const lfc = fcPositions[leaderId];
      const frac = (animTime * 1.45 + ai * 0.14) % 1.0;
      const px = lfc.x + (pod.x - lfc.x) * frac;
      const py = lfc.y + (pod.y - lfc.y) * frac;
      const pz = lfc.z + (boomZ - lfc.z) * frac;
      drawLineAir(ctx, [lfc.x, lfc.y, lfc.z], [pod.x, pod.y, boomZ], W, H, attMat, `rgba(${FC_RGB[leaderId].join(",")},0.30)`, 1.2, [4, 4]);
      const pp = projectAir([px, py, pz], W, H, attMat);
      ctx.save();
      ctx.fillStyle = "#fde047";
      ctx.shadowColor = leaderCol;
      ctx.shadowBlur = 10;
      ctx.beginPath();
      ctx.arc(pp.x, pp.y, 3.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }
  }

  // --- Barramento Ethernet Virtual (dentro da baia central, logo atrás das 3 FCs) ---
  const swPt = [-0.20, 0, 0.01];
  drawBoxAir(ctx, swPt[0], swPt[1], swPt[2], 0.09, 0.36, 0.05, W, H, attMat, "#38bdf8", "rgba(56,189,248,0.18)", 1.2);
  for (const fc of fcPositions) {
    const info = nodes[String(fc.id)];
    const linkUp = info ? info.link_up && info.online : false;
    drawLineAir(
      ctx,
      [fc.x - 0.13, fc.y, fc.z],
      [swPt[0] + 0.045, fc.y, swPt[2]],
      W, H, attMat,
      linkUp ? FC_COLORS[fc.id] : "rgba(239,68,68,0.45)",
      linkUp ? 1.8 : 1.2,
      linkUp ? [] : [3, 4]
    );
    // Pulso ciano de sincronia Ethernet (LPI da líder -> switch -> servas online)
    if (linkUp && leaderId >= 0) {
      const f = (animTime * 2.2 + fc.id * 0.3) % 1.0;
      const tPos = (fc.id === leaderId) ? f : (1.0 - f);
      const ex = (fc.x - 0.13) + ((swPt[0] + 0.045) - (fc.x - 0.13)) * tPos;
      const ez = fc.z + (swPt[2] - fc.z) * tPos;
      const ep = projectAir([ex, fc.y, ez], W, H, attMat);
      ctx.save();
      ctx.fillStyle = "#38bdf8";
      ctx.beginPath();
      ctx.arc(ep.x, ep.y, 2.3, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }
  }

  // --- Desenha as 3 Controladoras (Pixhawks) no CENTRO da fuselagem com destaque total na Líder ---
  const sortedFcs = [...fcPositions].sort((a, b) =>
    projectAir([b.x, b.y, b.z], W, H, attMat).depth - projectAir([a.x, a.y, a.z], W, H, attMat).depth
  );

  for (const fc of sortedFcs) {
    const info = nodes[String(fc.id)] || {};
    const online = !!info.online;
    const isLeader = online && (fc.id === leaderId || info.actuating);
    const col = FC_COLORS[fc.id];
    const rgb = FC_RGB[fc.id];

    if (isLeader) {
      // Halo pulsante dourado + cor da líder
      const centerP = projectAir([fc.x, fc.y, fc.z], W, H, attMat);
      ctx.save();
      const grad = ctx.createRadialGradient(centerP.x, centerP.y, 4, centerP.x, centerP.y, 38 + pulse * 14);
      grad.addColorStop(0, `rgba(${rgb.join(",")},0.62)`);
      grad.addColorStop(0.55, "rgba(251,191,36,0.32)");
      grad.addColorStop(1, "rgba(251,191,36,0)");
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(centerP.x, centerP.y, 38 + pulse * 14, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();

      // Caixa externa dourada de destaque + corpo da Pixhawk líder
      drawBoxAir(ctx, fc.x, fc.y, fc.z + 0.02, 0.30, 0.13, 0.11, W, H, attMat, "#fbbf24", null, 2.2);
      const topP = drawBoxAir(
        ctx, fc.x, fc.y, fc.z + 0.02, 0.26, 0.10, 0.08, W, H, attMat,
        col, `rgba(${rgb.join(",")},0.55)`, 2.4
      );

      // Etiqueta flutuante destacada
      ctx.save();
      ctx.font = "bold 11px Segoe UI";
      const label = info.sensor_fault ? `★ PX4 #${fc.id} (LÍDER ⚠)` : `★ PX4 #${fc.id} (LÍDER)`;
      const tw = ctx.measureText(label).width + 14;
      ctx.fillStyle = "rgba(15,23,42,0.94)";
      ctx.strokeStyle = info.sensor_fault ? "#f59e0b" : "#fbbf24";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      if (ctx.roundRect) ctx.roundRect(topP.x - tw/2, topP.y - 34, tw, 20, 5);
      else ctx.rect(topP.x - tw/2, topP.y - 34, tw, 20);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#fde047";
      ctx.textAlign = "center";
      ctx.fillText(label, topP.x, topP.y - 20);
      ctx.restore();
    } else if (online) {
      const topP = drawBoxAir(
        ctx, fc.x, fc.y, fc.z, 0.24, 0.10, 0.075, W, H, attMat,
        info.sensor_fault ? "#f59e0b" : col, `rgba(${rgb.join(",")},0.28)`, 1.7
      );
      ctx.save();
      ctx.font = "bold 10px Segoe UI";
      ctx.fillStyle = info.sensor_fault ? "#fbbf24" : col;
      ctx.textAlign = "center";
      ctx.fillText(info.sensor_fault ? `PX4 #${fc.id} ⚠` : `PX4 #${fc.id}`, topP.x, topP.y - 8);
      ctx.restore();
    } else {
      const topP = drawBoxAir(
        ctx, fc.x, fc.y, fc.z, 0.24, 0.10, 0.075, W, H, attMat,
        "rgba(148,163,184,0.45)", "rgba(30,41,59,0.20)", 1.3, [4, 3]
      );
      ctx.save();
      ctx.font = "bold 10px Segoe UI";
      ctx.fillStyle = "#f87171";
      ctx.textAlign = "center";
      ctx.fillText(`PX4 #${fc.id} OFF`, topP.x, topP.y - 8);
      ctx.restore();
    }
  }

  ctx.restore();
}

// --- Gráficos 2D em Tempo Real ---
function renderCharts() {
  if (!state || !state.history) return;
  const hist = state.history;
  const tNow = state.now_s || 0;
  const tMin = Math.max(0, tNow - 20.0);
  const span = Math.max(2.0, tNow - tMin);

  // 1) Score Chart
  {
    const c = document.getElementById("scoreChart");
    const rect = c.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const W = Math.floor(rect.width), H = Math.floor(rect.height);
    if (c.width !== W*dpr || c.height !== H*dpr) { c.width = W*dpr; c.height = H*dpr; }
    const ctx = c.getContext("2d");
    ctx.save(); ctx.scale(dpr, dpr); ctx.clearRect(0,0,W,H);

    const ml=42, mr=10, mt=10, mb=20, pw=W-ml-mr, ph=H-mt-mb;
    let yMax = 0.9;
    for (const id of ["0","1","2"]) {
      for (const pt of (hist[id] || [])) {
        if (pt[0] >= tMin && Number.isFinite(pt[1])) yMax = Math.max(yMax, Math.min(2.5, pt[1]*1.15));
      }
    }
    const sx = t => ml + ((t - tMin) / span) * pw;
    const sy = v => mt + ph - (Math.max(0, Math.min(v, yMax)) / yMax) * ph;

    // Linhas de limiar 0.35 e 0.75
    for (const [val, col, txt] of [[0.35, "rgba(251,191,36,0.55)", "0.35"], [0.75, "rgba(239,68,68,0.55)", "0.75"]]) {
      if (val <= yMax) {
        ctx.save(); ctx.strokeStyle = col; ctx.setLineDash([4,4]);
        ctx.beginPath(); ctx.moveTo(ml, sy(val)); ctx.lineTo(ml+pw, sy(val)); ctx.stroke();
        ctx.fillStyle = col; ctx.font = "10px monospace"; ctx.fillText(txt, 4, sy(val)+3);
        ctx.restore();
      }
    }
    ctx.fillStyle = "#64748b"; ctx.font = "10px monospace";
    ctx.fillText(yMax.toFixed(2), 4, mt+9);
    ctx.fillText("0.00", 4, mt+ph);

    for (let i=0; i<3; i++) {
      const pts = (hist[String(i)] || []).filter(p => p[0] >= tMin && Number.isFinite(p[1]));
      if (pts.length < 2) continue;
      ctx.strokeStyle = FC_COLORS[i];
      ctx.lineWidth = (state.consensus_leader === i) ? 2.4 : 1.5;
      ctx.beginPath();
      pts.forEach((p, idx) => {
        if (idx === 0) ctx.moveTo(sx(p[0]), sy(p[1]));
        else ctx.lineTo(sx(p[0]), sy(p[1]));
      });
      ctx.stroke();
    }
    ctx.restore();
  }

  // 2) Leader Chart
  {
    const c = document.getElementById("leaderChart");
    const rect = c.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const W = Math.floor(rect.width), H = Math.floor(rect.height);
    if (c.width !== W*dpr || c.height !== H*dpr) { c.width = W*dpr; c.height = H*dpr; }
    const ctx = c.getContext("2d");
    ctx.save(); ctx.scale(dpr, dpr); ctx.clearRect(0,0,W,H);

    const ml=42, mr=10, mt=10, mb=18, pw=W-ml-mr, ph=H-mt-mb;
    const sx = t => ml + ((t - tMin) / span) * pw;
    const sy = v => mt + ph - ((v + 1.2) / 3.6) * ph;

    for (const yv of [-1, 0, 1, 2]) {
      ctx.strokeStyle = "rgba(148,163,184,0.14)";
      ctx.beginPath(); ctx.moveTo(ml, sy(yv)); ctx.lineTo(ml+pw, sy(yv)); ctx.stroke();
      ctx.fillStyle = "#64748b"; ctx.font = "10px monospace";
      ctx.fillText(yv === -1 ? "NONE" : `PX4 ${yv}`, 3, sy(yv)+3);
    }

    for (let i=0; i<3; i++) {
      const pts = (hist[String(i)] || []).filter(p => p[0] >= tMin);
      if (pts.length < 2) continue;
      const off = (i - 1) * 0.08;
      ctx.strokeStyle = FC_COLORS[i];
      ctx.lineWidth = 1.9;
      ctx.beginPath();
      for (let k=0; k<pts.length; k++) {
        const x = sx(pts[k][0]), y = sy(pts[k][2] + off);
        if (k === 0) ctx.moveTo(x, y);
        else { ctx.lineTo(x, sy(pts[k-1][2] + off)); ctx.lineTo(x, y); }
      }
      ctx.stroke();
    }
    ctx.restore();
  }
}

// --- Criação única dos 3 cards (atualizados in-place para nunca engolir cliques!) ---
function escHtml(s) {
  return String(s).replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;");
}

function initFcCards() {
  const grid = document.getElementById("fcGrid");
  let html = "";
  for (let i = 0; i < 3; i++) {
    const col = FC_COLORS[i];
    html += `
      <div class="fc-card" id="fcCard${i}">
        <div class="fc-head">
          <div class="fc-name"><span class="dot" style="background:${col};width:10px;height:10px"></span>PX4 #${i}</div>
          <span class="fc-badge slave" id="fcBadge${i}">—</span>
        </div>
        <div class="kv"><span>IP / Link</span><span id="fcLink${i}">192.168.0.${10+i} • —</span></div>
        <div class="kv"><span>Score (filt/raw)</span><b id="fcScore${i}">—</b></div>
        <div class="score-bar-bg">
          <div class="score-bar-fill" id="fcBar${i}" style="width:0%;background:${col}"></div>
          <div class="score-bar-mark" style="left:35%" title="0.35"></div>
          <div class="score-bar-mark" style="left:75%" title="0.75"></div>
        </div>
        <div class="kv"><span>Conf / Voto / Ep</span><span id="fcCons${i}">—</span></div>
        <div class="kv"><span>Atuação (ESCs)</span><b id="fcAct${i}" style="color:#64748b">NO</b></div>
        <div class="kv"><span>Taxa / Idade</span><span id="fcRate${i}">—</span></div>
        <div class="fc-actions">
          <button class="btn warn" id="btnCable${i}" onclick="toggleCable(${i})">Cortar Cabo</button>
          <button class="btn danger" id="btnPower${i}" onclick="togglePower(${i})">Kill (Energia)</button>
          <button class="btn warn" id="btnFault${i}" onclick="toggleFault(${i})">Falha GPS+Baro</button>
          <button class="btn" id="btnStat${i}" onclick="quickStatus(${i})">NSH Status</button>
        </div>
      </div>`;
  }
  grid.innerHTML = html;
}

function toggleCable(i) {
  const n = state && state.nodes ? state.nodes[String(i)] : null;
  doAction({ action: (n && n.link_up) ? "cut" : "replug", node: i });
}
function togglePower(i) {
  const n = state && state.nodes ? state.nodes[String(i)] : null;
  if (n && n.rebooting) return;
  doAction({ action: (n && n.proc_alive) ? "kill" : "reboot", node: i });
}
function toggleFault(i) {
  const n = state && state.nodes ? state.nodes[String(i)] : null;
  doAction({ action: (n && n.sensor_fault) ? "fault_off" : "fault_on", node: i });
}

let lastEventCount = -1;

// --- Atualização dos Cards e HUD ---
function updateDOM() {
  if (!state) return;

  const leader = state.consensus_leader;
  const onlineCount = Object.values(state.nodes).filter(n => n.online).length;
  const pillCluster = document.getElementById("pillCluster");
  if (state.split_brain_now) {
    pillCluster.className = "pill danger";
    pillCluster.innerHTML = `<span class="dot" style="background:#ef4444"></span>SPLIT-BRAIN!`;
  } else if (state.disagreement_now) {
    pillCluster.className = "pill warn";
    pillCluster.innerHTML = `<span class="dot" style="background:#f59e0b"></span>TRANSIÇÃO (${onlineCount}/3)`;
  } else if (onlineCount === 3) {
    pillCluster.className = "pill ok";
    pillCluster.innerHTML = `<span class="dot" style="background:#34d399"></span>CONSENSO 3/3`;
  } else {
    pillCluster.className = "pill warn";
    pillCluster.innerHTML = `<span class="dot" style="background:#f59e0b"></span>DEGRADADO ${onlineCount}/3`;
  }

  const pillLeader = document.getElementById("pillLeader");
  if (leader >= 0) {
    pillLeader.innerHTML = `<span class="dot" style="background:${FC_COLORS[leader]}"></span>Líder: PX4 #${leader}`;
    pillLeader.style.borderColor = FC_COLORS[leader];
  } else {
    pillLeader.innerHTML = `<span class="dot" style="background:#64748b"></span>Líder: NENHUM`;
    pillLeader.style.borderColor = "#334155";
  }

  document.getElementById("pillEpoch").textContent = `Epoch: ${state.max_epoch}`;
  document.getElementById("pillMetrics").textContent =
    `Discord: ${state.disagreement_ms.toFixed(0)}ms | Split-Brain: ${state.split_brain_ms.toFixed(0)}ms`;

  const lpos = state.leader_pos || [0,0,0];
  const altM = Number.isFinite(state.altitude_m) ? state.altitude_m : Math.max(0, -lpos[2]);
  const fltTag = state.in_flight ? `<b style="color:#34d399">EM VOO</b>` : `<b style="color:#94a3b8">SOLO</b>`;
  const testName = state.current_test || "—";
  const testDesc = state.current_test_desc || "";
  const testStep = state.current_test_step || "";
  const testLabel = testDesc ? `${testName} — ${testDesc}` : testName;
  document.getElementById("hudOverlay").innerHTML =
    `<b>t = ${state.now_s.toFixed(1)}s</b> • ${fltTag} • Alt: <b>${altM.toFixed(2)} m</b><br>` +
    `Líder Ativo: <b style="color:${leader>=0?FC_COLORS[leader]:'#94a3b8'}">${leader>=0?'PX4 #'+leader:'NENHUM'}</b> ` +
    `(Epoch ${state.max_epoch}) • Pkts: ${state.total_packets}<br>` +
    `Odometria LPI: X=${lpos[0].toFixed(2)}m Y=${lpos[1].toFixed(2)}m Z=${lpos[2].toFixed(2)}m` +
    `<div class="hud-test-box">` +
      `<div class="hud-test-title"><span class="hud-test-tag">Teste:</span>${escHtml(testLabel)}</div>` +
      (testStep ? `<div class="hud-test-step">${escHtml(testStep)}</div>` : ``) +
    `</div>`;

  // Atualiza os 3 cards in-place (preserva foco/cliques dos botões)
  for (let i = 0; i < 3; i++) {
    const n = state.nodes[String(i)] || {};
    const online = !!n.online;
    const isLeader = online && (i === leader || n.actuating);
    const filt = Number.isFinite(n.filtered_score) ? n.filtered_score : 0;
    const raw  = Number.isFinite(n.raw_score) ? n.raw_score : 0;
    const barPct = Math.min(100, (filt / 1.0) * 100);

    document.getElementById(`fcCard${i}`).className =
      isLeader ? "fc-card leader" : (online ? "fc-card" : "fc-card offline");

    const badge = document.getElementById(`fcBadge${i}`);
    badge.className = isLeader ? "fc-badge leader" : (online ? "fc-badge slave" : "fc-badge offline");
    badge.textContent = isLeader ? "★ Líder" : (online ? (n.sensor_fault ? "Serva ⚠" : "Serva") : (n.rebooting ? "Boot..." : "Offline"));

    document.getElementById(`fcLink${i}`).textContent = `192.168.0.${10+i} • ${n.link_up ? "UP" : "DOWN"}`;
    document.getElementById(`fcScore${i}`).textContent = online ? `${filt.toFixed(3)} / ${raw.toFixed(3)}` : "—";
    document.getElementById(`fcBar${i}`).style.width = `${online ? barPct : 0}%`;
    document.getElementById(`fcCons${i}`).textContent = online ? `${n.confirmed_leader} / ${n.voted_leader} / ${n.leader_epoch}` : "—";

    const actEl = document.getElementById(`fcAct${i}`);
    actEl.textContent = n.actuating ? "YES (LÍDER)" : "NO";
    actEl.style.color = n.actuating ? "#fde047" : "#64748b";

    document.getElementById(`fcRate${i}`).textContent =
      `${(n.rate_hz || 0).toFixed(0)} Hz • ${online ? n.age_ms.toFixed(0) + "ms" : "—"}`;

    const btnCable = document.getElementById(`btnCable${i}`);
    btnCable.className = n.link_up ? "btn warn" : "btn ok";
    btnCable.textContent = n.link_up ? "Cortar Cabo" : "Reconectar Cabo";

    const btnPower = document.getElementById(`btnPower${i}`);
    if (n.rebooting) {
      btnPower.className = "btn";
      btnPower.textContent = "Reiniciando...";
      btnPower.disabled = true;
    } else {
      btnPower.disabled = false;
      btnPower.className = n.proc_alive ? "btn danger" : "btn ok";
      btnPower.textContent = n.proc_alive ? "Kill (Energia)" : "Reboot PX4";
    }

    const btnFault = document.getElementById(`btnFault${i}`);
    btnFault.disabled = !n.proc_alive;
    btnFault.className = n.sensor_fault ? "btn ok" : "btn warn";
    btnFault.textContent = n.sensor_fault ? "Restaurar Sens." : "Falha GPS+Baro";

    document.getElementById(`btnStat${i}`).disabled = !n.proc_alive;
  }

  // Atualiza log de eventos apenas quando houver novos eventos (não reseta scroll do usuário)
  const evs = state.events || [];
  if (evs.length !== lastEventCount) {
    lastEventCount = evs.length;
    const evBox = document.getElementById("eventLog");
    evBox.innerHTML = evs.slice(-40).reverse().map(ev =>
      `<div class="log-line ${escHtml(ev.kind)}">[t=${ev.t_s.toFixed(2)}s] ${escHtml(ev.label)}</div>`
    ).join("");
  }
}

async function doAction(payload) {
  try {
    const res = await fetch("/api/action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    if (data.output) {
      const box = document.getElementById("nshOutput");
      box.textContent = data.output;
      box.scrollTop = box.scrollHeight;
    }
  } catch (e) {
    console.error(e);
  }
}

function quickStatus(nodeId) {
  document.getElementById("cmdNode").value = String(nodeId);
  document.getElementById("cmdText").value = "sensor_can_publisher status";
  sendNshCmd();
}

function sendNshCmd() {
  const node = parseInt(document.getElementById("cmdNode").value, 10);
  const cmd = document.getElementById("cmdText").value.trim();
  if (!cmd) return;
  document.getElementById("nshOutput").textContent = `[PX4 #${node}] Executando: ${cmd}...`;
  doAction({ action: "cmd", node, cmd });
}

function applyNetem() {
  const target = document.getElementById("netemTarget").value;
  const delay  = parseFloat(document.getElementById("netemDelay").value) || 0;
  const jitter = parseFloat(document.getElementById("netemJitter").value) || 0;
  const loss   = parseFloat(document.getElementById("netemLoss").value) || 0;
  doAction({ action: "netem", target, delay, jitter, loss });
}
function resetNetem() {
  document.getElementById("netemDelay").value = "1";
  document.getElementById("netemJitter").value = "0.5";
  document.getElementById("netemLoss").value = "0";
  applyNetem();
}
function shutdownBench() {
  if (confirm("Encerrar as 3 Pixhawks e salvar o relatório HTML + CSV + ULogs?")) {
    doAction({ action: "shutdown" });
  }
}

let pollFailures = 0;

async function pollState() {
  try {
    const res = await fetch("/api/state", { cache: "no-store" });
    if (res.ok) {
      pollFailures = 0;
      state = await res.json();
      updateDOM();
      renderCharts();
    }
  } catch (e) {
    pollFailures++;
    if (pollFailures >= 5) {
      const pill = document.getElementById("pillCluster");
      pill.className = "pill danger";
      pill.innerHTML = `<span class="dot" style="background:#ef4444"></span>DESCONECTADO`;
    }
  }
}

async function pollLoop() {
  await pollState();
  setTimeout(pollLoop, 120);
}

function animate(ts) {
  animTime = ts * 0.001;
  renderWireframe();
  requestAnimationFrame(animate);
}

initFcCards();
pollLoop();
requestAnimationFrame(animate);
</script>
</body>
</html>
"""


class TmrWebUiServer:
    """Servidor HTTP embarcado (stdlib) expondo a UI 3D Wireframe + API de controle."""

    def __init__(self, bench: "TmrHardwareBench", host: str = "0.0.0.0", port: int = 8765) -> None:
        self.bench = bench
        self.host = host
        self.port = port
        self.shutdown_requested = threading.Event()
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        bench = self.bench
        shutdown_ev = self.shutdown_requested

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return  # silencia logs de polling HTTP no terminal

            def _send_json(self, obj: Dict[str, Any], code: int = 200) -> None:
                body = json.dumps(obj).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:  # noqa: N802
                if self.path in ("/", "/index.html"):
                    body = UI_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path == "/api/state":
                    self._send_json(bench.get_ui_state())
                else:
                    self.send_error(404)

            def do_POST(self) -> None:  # noqa: N802
                if self.path != "/api/action":
                    self.send_error(404)
                    return
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    req = json.loads(raw.decode("utf-8"))
                except json.JSONDecodeError:
                    self._send_json({"ok": False, "error": "invalid json"}, 400)
                    return

                if req.get("action") == "shutdown":
                    shutdown_ev.set()
                    self._send_json({"ok": True, "output": "Encerrando bancada e salvando relatórios..."})
                    return

                resp = bench.handle_ui_action(req)
                self._send_json(resp)

        class ReusableHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._server = ReusableHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, name="tmr_web_ui", daemon=True)
        self._thread.start()
        print(f"[UI] Interface 3D Wireframe disponível em: http://localhost:{self.port}")

    def stop(self) -> None:
        if self._server:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
