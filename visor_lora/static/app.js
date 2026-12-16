// Visor de olas por LoRa - página web. Lee /api/estado cada 5 s.
"use strict";
const $ = (id) => document.getElementById(id);
let state = null, selected = null, map = null, showTable = false;
const markers = {}, tracks = {};
let fitted = false, hovering = false;

const fmt = (v, d = 2) => (v === null || v === undefined) ? "--" : v.toFixed(d);
const pad = (n) => String(n).padStart(2, "0");
function hhmm(t) { const d = new Date(t * 1000); return pad(d.getHours()) + ":" + pad(d.getMinutes()); }
function fecha(t) { const d = new Date(t * 1000); return pad(d.getDate()) + "/" + pad(d.getMonth() + 1) + " " + hhmm(t); }
function age(sec) {
  if (sec < 90) return "hace " + Math.max(0, Math.round(sec)) + " s";
  if (sec < 5400) return "hace " + Math.round(sec / 60) + " min";
  if (sec < 172800) return "hace " + (sec / 3600).toFixed(1) + " h";
  return "hace " + Math.round(sec / 86400) + " días";
}
const COMPASS = ["N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSO", "SO", "OSO", "O", "ONO", "NO", "NNO"];
const rumbo = (d) => d === null ? "" : COMPASS[Math.round(d / 22.5) % 16];

function initMap(c, z) {
  map = L.map("map", { zoomControl: true }).setView(c, z);
  L.tileLayer("/mosaicos/{z}/{x}/{y}.png", {
    maxZoom: 18, attribution: "&copy; colaboradores de OpenStreetMap",
  }).addTo(map);
  L.control.scale({ imperial: false }).addTo(map);
}

function isStale(b) { return !b.last || (state.now - b.last.t) > state.stale_min * 60; }

function markerHtml(b) {
  const l = b.last, st = isStale(b), sel = b.id === selected;
  // flecha: hacia dónde VAN las olas (Dir es de dónde vienen)
  const arrow = (l && l.dir !== null)
    ? `<svg width="22" height="22" viewBox="-11 -11 22 22" style="transform:rotate(${(l.dir + 180) % 360}deg)">
         <path d="M0,-9 L6,5 L0,1.5 L-6,5 Z" fill="#fff"/></svg>`
    : `<svg width="10" height="10"><circle cx="5" cy="5" r="4" fill="#fff"/></svg>`;
  const lbl = l ? `<b>${b.id}</b> ${fmt(l.h13)} m · ${fmt(l.t13, 1)} s` : `<b>${b.id}</b>`;
  return `<div class="bmk${st ? " stale" : ""}${sel ? " sel" : ""}"><div class="c">${arrow}</div><div class="lbl">${lbl}</div></div>`;
}

function popupHtml(b) {
  const l = b.last;
  if (!l) return `<b>${b.id}</b><br>sin datos`;
  return `<b>${b.id}</b> · mensaje #${l.seq}<br>${fecha(l.t)} (${age(state.now - l.t)})<br>
    H1/3 <b>${fmt(l.h13)} m</b> · Hmax <b>${fmt(l.hmax)} m</b><br>
    T1/3 <b>${fmt(l.t13, 1)} s</b> · Tp <b>${fmt(l.tp, 1)} s</b><br>
    Dir <b>${l.dir === null ? "--" : l.dir.toFixed(0) + "° " + rumbo(l.dir)}</b> (de dónde vienen)<br>
    <span style="color:#666">${b.pos ? b.pos.lat.toFixed(5) + ", " + b.pos.lon.toFixed(5) : "sin posición"}
    ${l.snr !== null && l.snr !== undefined ? " · SNR " + l.snr + " dB · RSSI " + l.rssi + " dBm" : ""}</span>`;
}

function updateMap() {
  const pts = [];
  for (const b of state.buoys) {
    if (!b.pos) continue;
    const ll = [b.pos.lat, b.pos.lon];
    pts.push(ll);
    const icon = L.divIcon({ html: markerHtml(b), className: "", iconSize: [34, 34], iconAnchor: [17, 17], popupAnchor: [0, -18] });
    if (!markers[b.id]) {
      markers[b.id] = L.marker(ll, { icon, title: b.id }).addTo(map).bindPopup("");
      markers[b.id].on("click", () => select(b.id, false));
    } else {
      markers[b.id].setLatLng(ll).setIcon(icon);
    }
    markers[b.id].getPopup().setContent(popupHtml(b));
    const tr = b.track.map((p) => [p[1], p[2]]);
    if (tr.length > 1) {
      if (!tracks[b.id]) tracks[b.id] = L.polyline(tr, { color: "#1d4f91", weight: 2, opacity: 0.5 }).addTo(map);
      else tracks[b.id].setLatLngs(tr);
    }
  }
  if (!fitted && pts.length) {
    fitted = true;
    if (pts.length > 1) map.fitBounds(pts, { paddingTopLeft: [40, 40], paddingBottomRight: [150, 40], maxZoom: 12 });
    else map.setView(pts[0], 11);
  }
}

function card(b) {
  const l = b.last, st = isStale(b);
  const a = l ? age(state.now - l.t) : "sin datos";
  const v = (x, d, u) => `<b>${fmt(x, d)}</b><span>${u}</span>`;
  return `<div class="card${b.id === selected ? " sel" : ""}" data-id="${b.id}">
    <div class="top"><span class="id">${b.id}</span>
      <span class="age${st ? " stale" : ""}">${st ? "⚠ sin datos recientes · " : ""}${a}</span></div>
    ${l ? `<div class="vals">
      <div>${v(l.h13, 2, "H1/3 m")}</div><div>${v(l.hmax, 2, "Hmax m")}</div>
      <div>${v(l.t13, 1, "T1/3 s")}</div><div>${v(l.tp, 1, "Tp s")}</div>
      <div><b>${l.dir === null ? "--" : l.dir.toFixed(0) + "°"}</b><span>Dir ${rumbo(l.dir)}</span></div></div>` : ""}
    <div class="sub">${b.pos ? "📍 " + b.pos.lat.toFixed(4) + ", " + b.pos.lon.toFixed(4) : "📍 sin posición todavía"}
      · nodo ${b.node || "?"}${l ? " · #" + l.seq : ""}</div>
  </div>`;
}

function updateList() {
  const list = $("list");
  if (!state.buoys.length) {
    list.innerHTML = `<div class="empty">Todavía no llegó ningún mensaje de las boyas.<br>
      Se muestran solo los mensajes que empiezan con EMAC.</div>`;
    return;
  }
  list.innerHTML = state.buoys.map(card).join("") +
    `<div class="hint">Tocá una boya para ver su historial. Dir = de dónde vienen las olas; la flecha del mapa apunta hacia dónde van.</div>`;
  list.querySelectorAll(".card").forEach((el) => el.onclick = () => select(el.dataset.id, true));
}

// --- gráficos (SVG simple, un eje por gráfico) -----------------------------
function lineChart(title, rows, series, unit, yFixed) {
  const W = 340, H = 130, ml = 30, mr = 8, mt = 6, mb = 18;
  const t0 = rows[0][0], t1 = rows[rows.length - 1][0];
  let ymin = 0, ymax = 0;
  for (const r of rows) for (const s of series) if (r[s.i] !== null) ymax = Math.max(ymax, r[s.i]);
  if (yFixed) { ymin = yFixed[0]; ymax = yFixed[1]; } else ymax = ymax <= 0 ? 1 : ymax * 1.1;
  const x = (t) => ml + (t1 > t0 ? (t - t0) / (t1 - t0) : 0.5) * (W - ml - mr);
  const y = (v) => mt + (1 - (v - ymin) / (ymax - ymin)) * (H - mt - mb);
  const ticks = yFixed ? [0, 90, 180, 270, 360] : niceTicks(ymax);
  let g = `<g class="ax">`;
  for (const tk of ticks) g += `<line x1="${ml}" x2="${W - mr}" y1="${y(tk)}" y2="${y(tk)}" stroke="var(--grid)"/>
    <text x="${ml - 4}" y="${y(tk) + 3}" text-anchor="end">${tk}</text>`;
  const nT = 4;
  for (let i = 0; i <= nT; i++) { const t = t0 + (t1 - t0) * i / nT;
    g += `<text x="${x(t)}" y="${H - 4}" text-anchor="middle">${(t1 - t0) > 86400 ? fecha(t).slice(0, 5) : hhmm(t)}</text>`; }
  g += `</g>`;
  let marks = "";
  for (const s of series) {
    if (s.dots) {
      for (const r of rows) if (r[s.i] !== null) marks += `<circle cx="${x(r[0])}" cy="${y(r[s.i])}" r="2.5" fill="${s.c}"/>`;
    } else {
      let d = "", pen = false;
      for (const r of rows) { if (r[s.i] === null) { pen = false; continue; }
        d += (pen ? "L" : "M") + x(r[0]).toFixed(1) + "," + y(r[s.i]).toFixed(1); pen = true; }
      marks += `<path d="${d}" fill="none" stroke="${s.c}" stroke-width="2" stroke-linejoin="round"/>`;
    }
  }
  const legend = series.length > 1 ? `<div class="legend">${series.map((s) => `<span><i style="background:${s.c}"></i>${s.n}</span>`).join("")}</div>` : "";
  const id = "ch" + Math.random().toString(36).slice(2, 8);
  setTimeout(() => hover(id, rows, series, unit, x, y, W, ml, mr), 0);
  return `<div class="chart" id="${id}"><h3>${title}</h3>${legend}
    <svg viewBox="0 0 ${W} ${H}">${g}${marks}<line class="xh" y1="${mt}" y2="${H - mb}" stroke="#999" stroke-dasharray="3 3" style="display:none"/>
    <rect x="${ml}" y="0" width="${W - ml - mr}" height="${H}" fill="transparent"/></svg><div class="tip"></div></div>`;
}

function niceTicks(max) {
  const step = [0.1, 0.2, 0.25, 0.5, 1, 2, 2.5, 5, 10].find((s) => max / s <= 5) || 20;
  const out = []; for (let v = 0; v <= max + 1e-9; v += step) out.push(+v.toFixed(2)); return out;
}

function hover(id, rows, series, unit, x, y, W, ml, mr) {
  const el = $(id); if (!el) return;
  const svg = el.querySelector("svg"), tip = el.querySelector(".tip"), xh = el.querySelector(".xh");
  svg.addEventListener("mousemove", (ev) => {
    const r = svg.getBoundingClientRect(), px = (ev.clientX - r.left) / r.width * W;
    let best = rows[0], bd = 1e9;
    for (const row of rows) { const d = Math.abs(x(row[0]) - px); if (d < bd) { bd = d; best = row; } }
    const cx = x(best[0]);
    xh.setAttribute("x1", cx); xh.setAttribute("x2", cx); xh.style.display = "";
    tip.innerHTML = `<b>${fecha(best[0])}</b><br>` + series.map((s) =>
      `<span style="color:${s.c}">●</span> ${s.n}: ${best[s.i] === null ? "--" : best[s.i].toFixed(s.d)} ${unit}`).join("<br>");
    tip.style.display = "block"; hovering = true;
    const left = cx / W * r.width;
    tip.style.left = Math.min(left + 10, r.width - tip.offsetWidth) + "px"; tip.style.top = "20px";
  });
  svg.addEventListener("mouseleave", () => { hovering = false; tip.style.display = "none"; xh.style.display = "none"; });
}

function updateDetail() {
  const det = $("detail");
  const b = state.buoys.find((x) => x.id === selected);
  if (!b || !b.hist.length) { det.innerHTML = ""; return; }
  const rows = b.hist; // [t, h13, hmax, t13, tp, dir]
  const S1 = getComputedStyle(document.documentElement).getPropertyValue("--series-1").trim();
  const S2 = getComputedStyle(document.documentElement).getPropertyValue("--series-2").trim();
  let html = `<h2>${b.id} · historial (${rows.length} mensajes)
      <button id="tbl">${showTable ? "Gráficos" : "Tabla"}</button>
      <a href="/api/csv?id=${encodeURIComponent(b.id)}">CSV</a></h2>`;
  if (showTable) {
    html += `<table><tr><th>Fecha</th><th>H1/3</th><th>Hmax</th><th>T1/3</th><th>Tp</th><th>Dir</th></tr>` +
      rows.slice().reverse().slice(0, 300).map((r) => `<tr><td>${fecha(r[0])}</td><td>${fmt(r[1])}</td><td>${fmt(r[2])}</td>
        <td>${fmt(r[3], 1)}</td><td>${fmt(r[4], 1)}</td><td>${r[5] === null ? "--" : r[5].toFixed(0)}</td></tr>`).join("") + `</table>`;
  } else {
    html += lineChart("Altura [m]", rows, [{ i: 1, n: "H1/3", c: S1, d: 2 }, { i: 2, n: "Hmax", c: S2, d: 2 }], "m");
    html += lineChart("Período [s]", rows, [{ i: 3, n: "T1/3", c: S1, d: 1 }, { i: 4, n: "Tp", c: S2, d: 1 }], "s");
    html += lineChart("Dirección, de dónde vienen [°]", rows, [{ i: 5, n: "Dir", c: S1, d: 0, dots: true }], "°", [0, 360]);
  }
  det.innerHTML = html;
  $("tbl").onclick = () => { showTable = !showTable; updateDetail(); };
}

function select(id, pan) {
  selected = id;
  const b = state.buoys.find((x) => x.id === id);
  if (pan && b && b.pos && map) { map.panTo([b.pos.lat, b.pos.lon]); markers[id] && markers[id].openPopup(); }
  render();
}

function updateHeader() {
  const k = state.link, dot = $("ldot");
  dot.className = "dot " + (k.state === "conectado" ? "ok" : k.state === "simulando" ? "sim" : "bad");
  $("ltxt").textContent = `${k.mode || ""}: ${k.state}${k.detail ? " (" + k.detail + ")" : ""}`;
  const s = state.stats;
  $("stats").textContent = `mensajes EMAC ${s.emac} · otros (ignorados) ${s.ignored} · posiciones ${s.pos}` +
    (s.bad ? ` · no reconocidos ${s.bad}` : "") + ` · visor ${state.version}`;
}

function render(fromPoll) { updateHeader(); updateList(); updateMap(); if (!(fromPoll && hovering)) updateDetail(); }

async function poll() {
  try {
    const r = await fetch("/api/estado", { cache: "no-store" });
    state = await r.json();
    if (!map) initMap(state.center, state.zoom);
    if (!selected && state.buoys.length) selected = state.buoys[0].id;
    render(true);
  } catch (e) {
    $("ldot").className = "dot bad"; $("ltxt").textContent = "sin conexión con el programa visor_lora.py";
  }
}
poll();
setInterval(poll, 5000);
