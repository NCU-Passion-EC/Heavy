'use strict';

const get = (id) => document.getElementById(id);
const colors = ['#ffc26c', '#70d8bd', '#85aaff', '#e69ae3', '#ed9791', '#c1d77d', '#79d9ec'];
const units = new Map([
  ['imu.pitch', 'rad'], ['imu.yaw', 'rad'], ['demo.roll', 'rad'],
  ['demo.temperature', '°C'], ['demo.voltage', 'V'],
]);
const scope = new WaveScope(get('wave'));
const preferences = new Map();
const rows = new Map();
let live = {series: Object.create(null), frames: [], now_ms: 0, window_ms: 60000};
let cursor;
let capture = null;
let captureName = '';
let endMs = 0;
let animation;
let requestError = '';
let frameRenderKey;

function element(tag, text, className) {
  const item = document.createElement(tag);
  if (text !== undefined) item.textContent = text;
  if (className) item.className = className;
  return item;
}

function notify(message) {
  get('notice').textContent = message;
  get('notice').hidden = !message;
}

function upperBound(points, value) {
  let low = 0;
  let high = points.length;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    if (points[middle][0] <= value) low = middle + 1;
    else high = middle;
  }
  return low;
}

function updateLive(data) {
  const series = Object.create(null);
  const previous = data.reset ? Object.create(null) : live.series;
  const cutoff = data.now_ms - data.window_ms;
  for (const name of new Set([...Object.keys(previous), ...Object.keys(data.series)])) {
    const current = previous[name] || [];
    const added = data.series[name] || [];
    // A source can publish an earlier timestamp after another source has written.
    const points = added.length ? current.concat(added) : current;
    if (current.length && added.length && current.at(-1)[0] > added[0][0]) {
      points.sort((a, b) => a[0] - b[0]);
    }
    const cut = upperBound(points, cutoff);
    let kept = cut ? points.slice(cut) : points;
    if (data.floor > (live.floor || 0)) {
      kept = kept.filter((point) => point[2] > data.floor);
    }
    if (kept.length) series[name] = kept;
  }
  live = {...data, series};
  cursor = data.cursor;
}

function startOf(data) {
  let first = data.now_ms;
  for (const points of Object.values(data.series)) {
    if (points.length) first = Math.min(first, points[0][0]);
  }
  if (data.frames.length) first = Math.min(first, data.frames[0].t_ms);
  return first;
}

function hasData(data) {
  return data.frames.length > 0 || Object.keys(data.series).length > 0;
}

function preference(name) {
  if (!preferences.has(name)) {
    const index = preferences.size;
    preferences.set(name, {color: colors[index % colors.length], checked: index < 3});
  }
  return preferences.get(name);
}

function formatValue(value) {
  if (value === null || value === undefined) return '—';
  if (typeof value !== 'number' || Number.isInteger(value)) return String(value);
  return String(Number(value.toPrecision(5)));
}

function renderSignals(data, time, width) {
  const names = Object.keys(data.series);
  const search = get('signal-search').value.trim().toLowerCase();
  const list = get('signal-list');
  get('signal-count').textContent = names.length;
  for (const name of rows.keys()) {
    if (!Object.hasOwn(data.series, name)) {
      rows.get(name).label.remove();
      rows.delete(name);
    }
  }
  let matching = 0;
  const channels = [];
  for (const name of names) {
    const pref = preference(name);
    if (!rows.has(name)) {
      const label = element('label', undefined, 'signal-row');
      const checkbox = element('input');
      checkbox.type = 'checkbox';
      checkbox.style.accentColor = pref.color;
      checkbox.addEventListener('change', () => {
        pref.checked = checkbox.checked;
        render();
      });
      const title = element('span', name, 'signal-name');
      title.style.color = pref.color;
      const value = element('span', undefined, 'signal-value');
      label.append(checkbox, title, value);
      list.append(label);
      rows.set(name, {label, checkbox, value});
    }
    const row = rows.get(name);
    row.label.hidden = !name.toLowerCase().includes(search);
    if (!row.label.hidden) matching++;
    const unit = units.get(name) || '';
    const points = data.series[name];
    const point = points[upperBound(points, time) - 1];
    const value = point?.[1];
    row.value.textContent = formatValue(value) +
      (typeof value === 'number' && unit ? ' ' + unit : '');
    const numerical = points.some((sample) => typeof sample[1] === 'number');
    row.checkbox.disabled = !numerical;
    row.checkbox.checked = numerical && pref.checked;
    if (row.checkbox.checked) {
      channels.push({name, label: name, color: pref.color, unit});
    }
  }
  let empty = list.querySelector('.empty');
  if (!matching) {
    if (!empty) {
      empty = element('p', undefined, 'empty');
      list.append(empty);
    }
    empty.textContent = names.length ? '没有匹配的信号' : '还没有信号';
  } else {
    empty?.remove();
  }
  get('select-all').disabled = !matching;
  get('select-none').disabled = !matching;
  scope.update({series: data.series, channels, endMs: time, windowMs: width});
}

function canId(frame) {
  return '0x' + frame.id.toString(16).toUpperCase().padStart(frame.extended ? 8 : 3, '0');
}

function renderFrames(data, time, width) {
  const search = get('frame-search').value.trim().toLowerCase();
  const key = [data.frames, time, width, search];
  if (frameRenderKey?.every((value, index) => value === key[index])) return;
  frameRenderKey = key;
  const matches = data.frames.filter((frame) => {
    if (frame.t_ms > time || frame.t_ms < time - width) return false;
    return canId(frame).toLowerCase().includes(search) ||
      frame.hex.toLowerCase().includes(search);
  });
  get('frame-count').textContent = matches.length;
  const table = get('frames');
  const body = document.createDocumentFragment();
  for (const frame of matches.slice().reverse()) {
    const row = element('tr');
    const fields = Object.entries(frame.parsed).map(([k, v]) => k + '=' + formatValue(v));
    row.append(element('td', ((frame.t_ms - time) / 1000).toFixed(3) + ' s'),
      element('td', canId(frame)), element('td', frame.hex || '—'),
      element('td', fields.join(' · ') || '—'));
    body.append(row);
  }
  if (!matches.length) {
    const row = element('tr');
    const cell = element('td', search ? '没有匹配的帧' : '当前时间窗内没有 CAN 帧', 'empty');
    cell.colSpan = 4;
    row.append(cell);
    body.append(row);
  }
  table.replaceChildren(body);
}

function renderStatus(data) {
  const source = data.source || {mode: 'idle', label: '', inputs: []};
  const errors = source.inputs.some((item) => item.error);
  let [state, label] = {
    demo: ['demo', '离线模拟'],
    live: ['live', '正在采集'],
    idle: ['idle', '等待采集'],
  }[source.mode];
  if (errors) [state, label] = ['error', '设备异常'];
  if (requestError) [state, label] = ['error', '服务器断开'];
  if (capture) [state, label] = captureName ? ['replay', '离线回放'] : ['paused', '已暂停采集视图'];
  get('source').dataset.state = state;
  if (get('source').textContent !== label) get('source').textContent = label;
  get('source').title = capture ? captureName : requestError;

  const inputs = source.inputs.map((item) => element(
    'div', item.name + ' · ' + item.device + (item.error ? ' · ' + item.error : ''),
    item.error ? 'input-error' : undefined,
  ));
  if (!inputs.length) inputs.push(element('div', source.label || '未配置设备'));
  const devices = get('devices');
  if (devices.textContent !== inputs.map((item) => item.textContent).join('') ||
      devices.children.length !== inputs.length) devices.replaceChildren(...inputs);
}

function render() {
  const data = capture ?? live;
  const time = capture ? endMs : (data.now_ms || Date.now());
  const width = Number(get('window').value);
  renderStatus(data);
  renderSignals(data, time, width);
  renderFrames(data, time, width);
  const available = hasData(data);
  get('save').disabled = !available;
  get('csv').disabled = !Object.keys(data.series).length;
  get('pause').disabled = !available;
  get('pause').textContent = capture ? (animation ? '暂停播放' : '播放') : '暂停';
  get('live').hidden = !capture;
  get('view-state').textContent = capture
    ? (animation ? '正在播放' : captureName ? '回放定位' : '历史回看')
    : '实时';
  const seek = get('seek');
  const distance = Math.round(data.now_ms - startOf(data));
  seek.disabled = !capture || distance <= 0;
  seek.max = Math.max(distance, 1);
  seek.value = capture ? Math.round(time - startOf(data)) : seek.max;
  get('offset').textContent = capture ? ((time - data.now_ms) / 1000).toFixed(2) + ' s' : '实时';
}

function stopPlayback() {
  if (animation) cancelAnimationFrame(animation);
  animation = undefined;
}

function startPlayback() {
  const data = capture;
  const start = startOf(data);
  if (endMs >= data.now_ms) endMs = start;
  if (start >= data.now_ms) return;
  const anchor = endMs;
  const began = performance.now();
  let lastRender = 0;
  function advance(now) {
    endMs = Math.min(data.now_ms, anchor + now - began);
    animation = endMs < data.now_ms ? requestAnimationFrame(advance) : undefined;
    if (now - lastRender >= 65 || !animation) {
      lastRender = now;
      render();
    }
  }
  animation = requestAnimationFrame(advance);
}

function pauseOrPlay() {
  if (!capture) {
    capture = live;
    endMs = capture.now_ms;
  } else if (animation) {
    stopPlayback();
  } else {
    startPlayback();
  }
  render();
}

function download(name, mime, contents) {
  const url = URL.createObjectURL(new Blob([contents], {type: mime}));
  const link = element('a');
  link.href = url;
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function fileStamp(data) {
  return new Date(data.now_ms).toISOString().replace(/[:.]/g, '-');
}

function saveRecording() {
  const {now_ms, window_ms, series, frames} = capture ?? live;
  const samples = Object.fromEntries(Object.entries(series).map(([name, points]) =>
    [name, points.map(([time, value]) => [time, value])],
  ));
  download('heavy-' + fileStamp({now_ms}) + '.json', 'application/json',
    JSON.stringify({format: 'heavy-capture', version: 1, now_ms, window_ms, series: samples, frames}));
}

function csvCell(value) {
  if (typeof value === 'number') return String(value);
  let text = String(value ?? '');
  if (/^[\s]*[=+@-]|^[\t\r\n]/.test(text)) text = "'" + text;
  return '"' + text.replaceAll('"', '""') + '"';
}

function exportCsv() {
  const data = capture ?? live;
  const right = capture ? endMs : data.now_ms;
  const left = right - Number(get('window').value);
  const lines = ['signal,t_ms,value'];
  for (const [name, points] of Object.entries(data.series)) {
    for (const [time, value] of points) {
      if (time >= left && time <= right) {
        lines.push([csvCell(name), (time - right).toFixed(3), csvCell(value)].join(','));
      }
    }
  }
  if (lines.length === 1) {
    notify('当前时间窗没有可导出的采样。');
    return;
  }
  download('heavy-' + fileStamp(data) + '.csv', 'text/csv;charset=utf-8', '\ufeff' + lines.join('\r\n') + '\r\n');
}

function validateRecording(data) {
  const isObject = (value) => value !== null && typeof value === 'object' && !Array.isArray(value);
  const scalar = (value) => value === null || (Number.isFinite(value) && Math.abs(value) <= 1e100) ||
    typeof value === 'boolean' || (typeof value === 'string' && value.length <= 256);
  const fieldValue = (value) => scalar(value) || (Array.isArray(value) &&
    value.length <= 16 && value.every(scalar));
  if (!isObject(data) || data.format !== 'heavy-capture' || data.version !== 1 ||
      !Number.isFinite(data.now_ms) || data.now_ms < 1 || data.now_ms > 8640000000000000 ||
      !Number.isFinite(data.window_ms) || data.window_ms <= 0 || data.window_ms > 60000 ||
      !isObject(data.series) || !Array.isArray(data.frames) || data.frames.length > 500) return false;

  const inWindow = (time) => Number.isFinite(time) &&
    time >= data.now_ms - data.window_ms - 1 && time <= data.now_ms + 1;
  let total = 0;
  for (const [name, points] of Object.entries(data.series)) {
    if (!name || name.length > 256 || !Array.isArray(points)) return false;
    total += points.length;
    if (total > 65536) return false;
    let last = -Infinity;
    for (const point of points) {
      if (!Array.isArray(point) || point.length !== 2 || !inWindow(point[0]) ||
          point[0] < last || !fieldValue(point[1])) return false;
      last = point[0];
    }
  }
  let last = -Infinity;
  for (const frame of data.frames) {
    if (!isObject(frame) || !inWindow(frame.t_ms) || frame.t_ms < last ||
        !Number.isInteger(frame.id) || frame.id < 0 || frame.id > 0x1fffffff ||
        typeof frame.hex !== 'string' || frame.hex.length > 191 ||
        !/^(?:[\da-f]{2}(?: [\da-f]{2})*)?$/i.test(frame.hex) ||
        !isObject(frame.parsed) || !Object.values(frame.parsed).every(fieldValue)) return false;
    last = frame.t_ms;
  }
  return total > 0 || data.frames.length > 0;
}

async function openRecording(event) {
  const file = event.target.files[0];
  event.target.value = '';
  if (!file) return;
  try {
    if (file.size > 16 * 1024 * 1024) throw new Error('记录文件超过 16 MiB。');
    const data = JSON.parse(await file.text());
    if (!validateRecording(data)) throw new Error('记录格式无效，或数据超出支持范围。');
    stopPlayback();
    data.source = {mode: 'demo', label: file.name, inputs: []};
    capture = data;
    captureName = file.name;
    endMs = data.now_ms;
    notify('');
    render();
  } catch (error) {
    notify('打开失败。' + error.message);
  }
}

async function poll() {
  try {
    const query = cursor === undefined ? '' : '?after=' + cursor;
    const response = await fetch('/api/capture' + query, {signal: AbortSignal.timeout(5000)});
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const data = await response.json();
    if (live.session && data.session !== live.session && !data.reset) {
      cursor = undefined;
    } else {
      updateLive(data);
    }
    requestError = '';
  } catch (error) {
    cursor = undefined;
    requestError = error.message;
  }
  if (!capture) render();
  setTimeout(poll, 300);
}

get('window').addEventListener('change', render);
get('pause').addEventListener('click', pauseOrPlay);
get('live').addEventListener('click', () => {
  stopPlayback();
  capture = null;
  captureName = '';
  render();
});
get('seek').addEventListener('input', (event) => {
  if (capture) {
    stopPlayback();
    endMs = Math.min(capture.now_ms, startOf(capture) + Number(event.target.value));
    render();
  }
});
get('signal-search').addEventListener('input', render);
get('frame-search').addEventListener('input', render);
for (const [id, checked] of [['select-all', true], ['select-none', false]]) {
  get(id).addEventListener('click', () => {
    for (const [name, row] of rows) {
      if (!row.label.hidden && !row.checkbox.disabled) preference(name).checked = checked;
    }
    render();
  });
}
get('save').addEventListener('click', saveRecording);
get('csv').addEventListener('click', exportCsv);
get('open').addEventListener('click', () => get('file').click());
get('file').addEventListener('change', openRecording);
render();
poll();
