'use strict';

const PLOT_SECONDS = 20;
const STALE_MS = 1000;  // no update for this long counts as disconnected
const GAP_SECONDS = 0.25;  // longer pauses between samples break the line
const LOG_LINES = 500;  // older log lines are dropped from the page

const $ = (id) => document.getElementById(id);
const series = { setpoint: [], position: [], probe: [] };
let state = 'unknown';
// The rig's texts, from api/config; index.html shows the wavemaker texts until they arrive.
let texts = {
  machine: 'wavemaker', motion: 'wave', a_motion: 'a wave',
  returning: 'Returning to upright…',
};
let serverTime = 0;
let waveHeight = null;  // the running wave's H from the bridge, for the water surface plot
let lastUpdate = 0;
let zeroing = false;  // a zero is running: its button stays disabled until the reply

function connected() {
  return Date.now() - lastUpdate < STALE_MS;
}

function render() {
  const online = connected();
  $('link').textContent = online ? 'connected' : 'disconnected';
  $('link').className = 'badge ' + (online ? 'ok' : 'bad');
  $('state').textContent = online ? state : 'unknown';
  $('state').className = 'badge ' + (
    !online ? '' : state === 'idle' ? 'ok' :
      ['starting', 'running', 'stopping'].includes(state) ? 'busy' : 'bad');
  $('start').disabled = !(online && state === 'idle');
  $('stop').disabled = !online;
  $('return').disabled = !(online && state === 'idle');
  // Not while the bridge runs a wave; a play_dat run the probe's own std check refuses.
  $('zero').disabled = !(online && state === 'idle') || zeroing;
  $('keepRunning').disabled = !online;
}

function formatDuration(seconds) {
  const total = Math.max(Math.round(seconds / 60), 0);
  const hours = Math.floor(total / 60), minutes = total % 60;
  if (hours && minutes) return `${hours} h ${minutes} min`;
  return hours ? `${hours} h` : `${minutes} min`;
}

function showIdleWarning(update) {
  const stopIn = update.idle_stop_in;
  $('idleWarning').hidden = stopIn === null;
  if (stopIn === null) return;
  const at = new Date(Date.now() + stopIn * 1000)
    .toLocaleTimeString('en-GB', { hour: '2-digit', minute: '2-digit' });
  const minutes = Math.floor(stopIn / 60);
  const seconds = String(Math.floor(stopIn % 60)).padStart(2, '0');
  $('idleText').textContent =
    `No ${texts.motion} for ${formatDuration(update.idle_timeout - stopIn)}: ` +
    `the ${texts.machine} stops at ` +
    `${at} (in ${minutes}:${seconds}).`;
}

function onUpdate(update) {
  lastUpdate = Date.now();
  const previousState = state;
  state = update.state;
  // A return's reply ("At upright") stops being true once the paddle moves again, whoever
  // started the motion (this page, the bridge or play_dat): clear it then.
  if (previousState === 'idle' && state !== 'idle') $('returnResult').textContent = '';
  serverTime = update.time;
  waveHeight = update.wave_height ?? null;
  $('namespace').textContent = update.namespace;
  $('message').textContent = update.message || '—';
  $('notice').hidden = !update.notice;
  $('notice').textContent = update.notice;
  if (update.idle_timeout > 0) $('idleTimeout').textContent = formatDuration(update.idle_timeout);
  showIdleWarning(update);
  for (const [t, kind, value] of update.samples) {
    series[kind].push([t, value]);
  }
  for (const points of Object.values(series)) {
    while (points.length && points[0][0] < serverTime - PLOT_SECONDS) points.shift();
  }
  appendLogs(update.logs);
  render();
  drawPlot();
}

function formatStamp(stamp) {
  const date = new Date(stamp * 1000);
  const ms = String(date.getMilliseconds()).padStart(3, '0');
  return `${date.toLocaleTimeString('en-GB')}.${ms}`;
}

function appendLogs(entries) {
  if (!entries.length) return;
  const box = $('log');
  // Keep following new lines unless the user has scrolled up to read older ones.
  const follow = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
  for (const entry of entries) {
    const line = document.createElement('div');
    line.className = `log-line ${entry.level}`;
    for (const [cls, text] of [
      ['log-time', formatStamp(entry.stamp)],
      ['log-level', entry.level.toUpperCase()],
      ['log-node', entry.node],
      ['log-text', entry.text],
    ]) {
      const span = document.createElement('span');
      span.className = cls;
      span.textContent = text;
      line.append(span);
    }
    box.append(line);
  }
  while (box.childElementCount > LOG_LINES) box.firstElementChild.remove();
  if (follow) box.scrollTop = box.scrollHeight;
}

async function post(path, body) {
  const response = await fetch(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body || {}),
  });
  return response.json();
}

function connect() {
  const events = new EventSource('api/events');
  // The server sends its whole log history on every new connection, so start over.
  events.onopen = () => $('log').replaceChildren();
  events.onmessage = (event) => {
    // Every acknowledged event keeps the bridge heartbeat going.
    // application/json, or the server refuses it (TODO 57).
    fetch('api/ack', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: '{}',
    }).catch(() => {});
    onUpdate(JSON.parse(event.data));
  };
  events.onerror = () => render();
}

// Draws lines of [time, value] points on a canvas, the last PLOT_SECONDS up to now, scaled
// to middle ± half. A null value, or a pause longer than GAP_SECONDS, breaks a line.
// references: dashed horizontal lines, [[value, colour name]]. emptyText: shown with no data.
function drawChart(canvas, lines, middle, half, references = [], emptyText = '') {
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (canvas.width !== Math.round(width * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);

  const css = getComputedStyle(document.documentElement);
  const color = (name) => css.getPropertyValue(name).trim();
  const left = 52, right = 8, top = 8, bottom = 22;
  const plotWidth = width - left - right;
  const plotHeight = height - top - bottom;
  const extent = half * 1.1;
  const x = (t) => left + (t - (serverTime - PLOT_SECONDS)) / PLOT_SECONDS * plotWidth;
  const y = (v) => top + (1 - (v - middle + extent) / (2 * extent)) * plotHeight;

  ctx.font = '11px system-ui, sans-serif';
  ctx.fillStyle = color('--muted');
  ctx.strokeStyle = color('--grid');
  ctx.lineWidth = 1;
  for (const fraction of [-1, -0.5, 0, 0.5, 1]) {
    const value = middle + fraction * half;
    ctx.beginPath();
    ctx.moveTo(left, y(value));
    ctx.lineTo(width - right, y(value));
    ctx.stroke();
    ctx.textAlign = 'right';
    // A middle a hair below 0 would print as -0.000.
    ctx.fillText((value + 0).toFixed(3).replace(/^-(0\.0+)$/, '$1'), left - 6, y(value) + 4);
  }
  for (let s = 0; s <= PLOT_SECONDS; s += 5) {
    ctx.textAlign = s === 0 ? 'left' : s === PLOT_SECONDS ? 'right' : 'center';
    ctx.fillText(s === PLOT_SECONDS ? 'now' : `-${PLOT_SECONDS - s} s`,
      left + s / PLOT_SECONDS * plotWidth, height - 6);
  }
  if (emptyText) {
    ctx.textAlign = 'center';
    ctx.fillText(emptyText, left + plotWidth / 2, top + plotHeight / 2 - 8);
  }

  ctx.lineWidth = 2;
  ctx.setLineDash([6, 4]);
  for (const [value, name] of references) {
    ctx.strokeStyle = color(name);
    ctx.beginPath();
    ctx.moveTo(left, y(value));
    ctx.lineTo(width - right, y(value));
    ctx.stroke();
  }
  ctx.setLineDash([]);

  for (const [points, name] of lines) {
    ctx.strokeStyle = color(name);
    ctx.beginPath();
    let previous = null;  // the time of the last drawn point, null after a break
    for (const [t, value] of points) {
      if (value === null) {
        previous = null;
        continue;
      }
      if (previous === null || t - previous > GAP_SECONDS) ctx.moveTo(x(t), y(value));
      else ctx.lineTo(x(t), y(value));
      previous = t;
    }
    ctx.stroke();
  }
}

// The lowest and highest value of some series, nulls left out; [Infinity, -Infinity] if none.
function valueRange(...pointLists) {
  let low = Infinity, high = -Infinity;
  for (const points of pointLists) {
    for (const [, value] of points) {
      if (value === null) continue;
      low = Math.min(low, value);
      high = Math.max(high, value);
    }
  }
  return [low, high];
}

function drawPlot() {
  // Scale around the middle of the data, not around 0: the oscillator moves around 0.1 m.
  // Nothing is published while the paddle holds still; the line breaks over those gaps.
  let [low, high] = valueRange(series.setpoint, series.position);
  if (low > high) low = high = 0;
  drawChart($('plot'), [[series.setpoint, '--setpoint'], [series.position, '--position']],
    (low + high) / 2, Math.max(0.01, (high - low) / 2));
  drawSurface();
}

function drawSurface() {
  if ($('surfaceCard').hidden) return;
  // Around 0, the still water at the probe's zero, so the wave's crests and troughs read
  // directly against ±H/2.
  const [low, high] = valueRange(series.probe);
  const halfHeight = waveHeight === null ? 0 : waveHeight / 2;
  const half = Math.max(0.01, halfHeight, low > high ? 0 : Math.max(-low, high));
  const references = waveHeight === null ? [] :
    [[halfHeight, '--setpoint'], [-halfHeight, '--setpoint']];
  const empty = low > high ? 'No probe data: is probe@ running, and the probe zeroed?' : '';
  drawChart($('surfacePlot'), [[series.probe, '--probe']], 0, half, references, empty);
}

$('waveForm').addEventListener('submit', async (event) => {
  event.preventDefault();
  const height = parseFloat($('height').value);
  const period = parseFloat($('period').value);
  $('commandResult').textContent = 'Starting…';
  try {
    const result = await post('api/start', { height, period });
    $('commandResult').textContent = result.message;
  } catch (error) {
    $('commandResult').textContent = 'No answer from the server.';
  }
});

$('stop').addEventListener('click', async () => {
  try {
    const result = await post('api/stop');
    $('commandResult').textContent = result.message;
  } catch (error) {
    $('commandResult').textContent = 'No answer from the server.';
  }
});

$('return').addEventListener('click', async () => {
  $('return').disabled = true;
  $('returnResult').textContent = texts.returning;
  try {
    const result = await post('api/return');
    $('returnResult').textContent = result.message;
  } catch (error) {
    $('returnResult').textContent = 'No answer from the server.';
  }
  render();
});

$('zero').addEventListener('click', async () => {
  const airTemp = $('airTemp').valueAsNumber;
  if (!Number.isFinite(airTemp)) {
    $('zeroResult').textContent = 'Enter the air temperature first.';
    return;
  }
  zeroing = true;
  render();
  $('zeroResult').textContent = 'Zeroing: keep the water still for 10 s…';
  try {
    const result = await post('api/zero', { air_temp_c: airTemp });
    $('zeroResult').textContent = result.message;
  } catch (error) {
    $('zeroResult').textContent = 'No answer from the server.';
  }
  zeroing = false;
  render();
});

$('keepRunning').addEventListener('click', async () => {
  try {
    const result = await post('api/keep_running');
    $('commandResult').textContent = result.message;
  } catch (error) {
    $('commandResult').textContent = 'No answer from the server.';
  }
});

$('logLevel').addEventListener('change', () => {
  $('log').dataset.min = $('logLevel').value;
  $('log').scrollTop = $('log').scrollHeight;
});

$('logClear').addEventListener('click', () => $('log').replaceChildren());

async function loadTexts() {
  try {
    const response = await fetch('api/config');
    texts = await response.json();
  } catch (error) {
    return;  // keep the defaults
  }
  document.title = texts.title;
  for (const [id, key] of [
    ['title', 'title'], ['waveCard', 'wave_card'], ['motionCard', 'motion_card'],
    ['plotNote', 'plot_note'], ['return', 'return_button'],
    ['heightLabel', 'height_label'],
  ]) {
    $(id).textContent = texts[key];
  }
  for (const [cls, key] of [['motion', 'motion'], ['a-motion', 'a_motion'], ['machine', 'machine']]) {
    for (const element of document.getElementsByClassName(cls)) element.textContent = texts[key];
  }
  $('surfaceCard').hidden = !texts.surface_card;
  drawPlot();
}

loadTexts();
render();
setInterval(render, 500);
window.addEventListener('resize', drawPlot);
connect();
