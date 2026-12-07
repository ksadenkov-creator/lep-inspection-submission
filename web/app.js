"use strict";

const colors = {
  black: {label: "Чёрный", paint: "#222b33"},
  brown: {label: "Коричневый", paint: "#84512e"},
  red: {label: "Красный", paint: "#b32231"},
};
const states = {ok: "Исправен", wear: "Износ", defect: "Дефект"};
const commands = ["start", "stop", "kill"];
const buttons = Object.fromEntries(commands.map(name => [name, document.getElementById(name)]));
const status = document.getElementById("status");
const commandResult = document.getElementById("command-result");
const tbody = document.getElementById("results");
const canvas = document.getElementById("map");
const ctx = canvas.getContext("2d");
const meter = new Intl.NumberFormat("ru", {minimumFractionDigits: 2, maximumFractionDigits: 2});
let scene;
let pylons = [];
let current;
let previousSnapshot;
const pendingCommands = new Set();

function node(tag, label, className) {
  const element = document.createElement(tag);
  if (label) element.textContent = label;
  if (className) element.className = className;
  return element;
}

function swatch(color) {
  const element = node("i", "", `swatch ${Object.hasOwn(colors, color) ? color : "unknown"}`);
  element.setAttribute("aria-hidden", "true");
  return element;
}

function setResults(snapshot) {
  const byPosition = new Map();
  for (const row of snapshot.insulators) {
    if (typeof row.pylon_id === "string" && Number.isFinite(row.x) && Number.isFinite(row.y) &&
        Number.isInteger(row.number) && row.number >= 1 && row.number <= 4) {
      byPosition.set(JSON.stringify([row.pylon_id, row.number]), row);
    }
  }
  const rows = [...byPosition.values()].sort((a, b) =>
    a.pylon_id.localeCompare(b.pylon_id, "ru", {numeric: true}) || a.number - b.number
  );
  const groups = new Map();
  for (const row of rows) {
    if (!groups.has(row.pylon_id)) groups.set(row.pylon_id, {id: row.pylon_id, x: row.x, y: row.y, rows: []});
    groups.get(row.pylon_id).rows.push(row);
  }
  pylons = [...groups.values()];

  tbody.replaceChildren(...rows.map(row => {
    const colorCell = node("td");
    const color = colors[row.color]?.label ?? "—";
    const colorText = node("span", color, "color-text");
    colorText.prepend(swatch(row.color));
    colorCell.append(colorText);
    const tr = node("tr");
    tr.append(
      node("td", row.pylon_id),
      node("td", meter.format(row.x)),
      node("td", meter.format(row.y)),
      node("td", String(row.number)),
      colorCell,
      node("td", states[row.state] ?? "—"),
    );
    return tr;
  }));
  document.getElementById("count").textContent = `Найдено ${rows.length} из 12`;
  document.getElementById("empty").hidden = rows.length > 0;
  document.getElementById("map-towers").replaceChildren(...pylons.map(pylon => {
    const card = node("li");
    card.append(node("span", pylon.id, "tower-name"));
    for (const row of pylon.rows) {
      const chip = node("span", `№ ${row.number} · ${states[row.state] ?? "—"}`, "chip");
      chip.prepend(swatch(row.color));
      card.append(chip);
    }
    return card;
  }));
  draw();
}

function line(x1, y1, x2, y2, color, width = 1) {
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}

function circle(x, y, radius, color) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();
}

function draw() {
  if (!ctx || !scene) return;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const dpi = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * dpi);
  canvas.height = Math.round(height * dpi);
  ctx.scale(dpi, dpi);

  const {min_x: minX, max_x: maxX, min_y: minY, max_y: maxY} = scene.map.bounds;
  const scale = Math.min((width - 54) / (maxX - minX), (height - 42) / (maxY - minY));
  const marginX = (width - (maxX - minX) * scale) / 2;
  const marginY = (height - (maxY - minY) * scale) / 2;
  const sx = x => marginX + (x - minX) * scale;
  const sy = y => marginY + (maxY - y) * scale;
  ctx.fillStyle = "#f3f7fa";
  ctx.fillRect(0, 0, width, height);
  ctx.strokeStyle = "#b9cad5";
  ctx.strokeRect(sx(minX), sy(maxY), sx(maxX) - sx(minX), sy(minY) - sy(maxY));

  ctx.font = "11px Segoe UI, sans-serif";
  ctx.textAlign = "center";
  for (let x = Math.ceil(minX / 5) * 5; x <= maxX; x += 5) {
    if (x === 0) continue;
    line(sx(x), sy(minY), sx(x), sy(maxY), "#dfe8ee");
    ctx.fillStyle = "#4a5e6f";
    ctx.fillText(x, sx(x), sy(minY) + 15);
  }
  ctx.textAlign = "right";
  for (let y = Math.ceil(minY / 5) * 5; y <= maxY; y += 5) {
    if (y === 0) continue;
    line(sx(minX), sy(y), sx(maxX), sy(y), "#dfe8ee");
    ctx.fillStyle = "#4a5e6f";
    ctx.fillText(y, sx(minX) - 5, sy(y) + 4);
  }
  line(sx(minX), sy(0), sx(maxX), sy(0), "#8ca0af");
  line(sx(0), sy(minY), sx(0), sy(maxY), "#8ca0af");
  ctx.textAlign = "left";
  ctx.fillStyle = "#344d5e";
  ctx.fillText("X", sx(maxX) + 5, sy(0) + 4);
  ctx.fillText("Y", sx(0) + 4, sy(maxY) - 5);

  ctx.fillStyle = "#a5b8c5";
  for (const marker of scene.map.markers) {
    const radius = Math.max(1.3, marker.size * scale / 2);
    ctx.fillRect(sx(marker.x) - radius, sy(marker.y) - radius, 2 * radius, 2 * radius);
  }
  for (const {start, end} of scene.wires) {
    line(sx(start[0]), sy(start[1]), sx(end[0]), sy(end[1]), "#5c7184", 1.65);
  }

  circle(sx(0), sy(0), 3.4, "#344d5e");
  ctx.fillStyle = "#344d5e";
  ctx.fillText("(0, 0)", sx(0) + 7, sy(0) + 14);
  for (const pylon of pylons) {
    const x = sx(pylon.x);
    const y = sy(pylon.y);
    circle(x, y, 7, "#fff");
    circle(x, y, 5, "#007268");
  }

  const placed = [];
  for (const pylon of pylons) {
    const x = sx(pylon.x);
    const y = sy(pylon.y);
    ctx.font = "600 12px Segoe UI, sans-serif";
    const labelWidth = Math.max(ctx.measureText(pylon.id).width + 16, 86);
    const labelHeight = 42;
    const candidates = [
      [x + 12, y - labelHeight - 8], [x - labelWidth - 12, y + 8],
      [x - labelWidth - 12, y - labelHeight - 8], [x + 12, y + 8],
    ].map(([left, top]) => [
      Math.max(2, Math.min(left, width - labelWidth - 2)),
      Math.max(2, Math.min(top, height - labelHeight - 2)),
    ]);
    const [left, top] = candidates.find(([left, top]) => placed.every(([a, b, w, h]) =>
      left + labelWidth + 3 <= a || a + w + 3 <= left || top + labelHeight + 3 <= b || b + h + 3 <= top
    )) ?? candidates[0];
    placed.push([left, top, labelWidth, labelHeight]);
    line(x, y, left + labelWidth / 2, top + labelHeight / 2, "#007268");
    ctx.fillStyle = "#fff";
    ctx.fillRect(left, top, labelWidth, labelHeight);
    ctx.strokeStyle = "#b7d3d0";
    ctx.lineWidth = 1;
    ctx.strokeRect(left, top, labelWidth, labelHeight);
    ctx.textAlign = "left";
    ctx.fillStyle = "#19394c";
    ctx.fillText(pylon.id, left + 8, top + 15);
    ctx.textAlign = "center";
    ctx.font = "600 10px Segoe UI, sans-serif";
    for (const row of pylon.rows) {
      const chipX = left + 14 + (row.number - 1) * 18;
      circle(chipX, top + 29, 7.5, colors[row.color]?.paint ?? "#526779");
      ctx.fillStyle = "#fff";
      ctx.fillText(row.number, chipX, top + 32.5);
    }
  }
}

function updateControls() {
  const active = current?.status.active ?? false;
  buttons.start.disabled = pendingCommands.size > 0 || !current?.ready.start || active;
  for (const action of ["stop", "kill"]) {
    buttons[action].disabled = pendingCommands.has(action) || !current?.ready[action] ||
      (!active && !pendingCommands.has("start"));
  }
}

async function request(path, options) {
  const response = await fetch(path, options);
  const body = await response.json();
  if (!response.ok) throw new Error(body.message || `HTTP ${response.status}`);
  return body;
}

async function command(action) {
  pendingCommands.add(action);
  commandResult.textContent = "Команда передаётся в ROS…";
  delete commandResult.dataset.error;
  updateControls();
  try {
    const response = await request(`/api/mission/${action}`, {
      method: "POST",
      headers: {"X-Inspection-Panel": "1"},
    });
    commandResult.textContent = response.message || "Команда принята.";
    await refresh();
  } catch (error) {
    commandResult.textContent = error.message;
    commandResult.dataset.error = "true";
  } finally {
    pendingCommands.delete(action);
    updateControls();
  }
}

async function refresh() {
  try {
    current = await request("/api/state", {signal: AbortSignal.timeout(3000)});
    const available = Boolean(current.ready.start);
    if (!available) {
      status.textContent = "Ожидание ROS-ноды миссии";
    } else {
      status.textContent = current.status.message ||
        (current.status.active ? "Миссия выполняется" : "Готов к запуску");
    }
    status.dataset.disconnected = String(!available);
    const snapshot = JSON.stringify(current.snapshot);
    if (snapshot !== previousSnapshot) {
      setResults(current.snapshot);
      previousSnapshot = snapshot;
    }
  } catch {
    current = undefined;
    status.textContent = "Связь с панелью потеряна";
    status.dataset.disconnected = "true";
  }
  updateControls();
}

async function poll() {
  await refresh();
  setTimeout(poll, 600);
}

for (const action of commands) buttons[action].addEventListener("click", () => command(action));
new ResizeObserver(draw).observe(canvas);
request("/api/scene").then(value => {
  scene = value;
  draw();
}).catch(error => {
  const message = document.getElementById("map-message");
  message.hidden = false;
  message.textContent = `Не удалось загрузить схему мира. ${error.message}`;
});
poll();
