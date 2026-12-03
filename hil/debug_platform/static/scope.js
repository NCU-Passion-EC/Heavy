// Time is in milliseconds. Every channel uses the same horizontal clock.
(() => {
  'use strict';

  const mono = '11px "IBM Plex Mono", ui-monospace, monospace';
  const axisFont = '11px system-ui, sans-serif';

  function lowerBound(points, t) {
    let left = 0, right = points.length;
    while (left < right) {
      const middle = Math.floor((left + right) / 2);
      if (points[middle][0] < t) left = middle + 1;
      else right = middle;
    }
    return left;
  }

  function formatValue(value) {
    const magnitude = Math.abs(value);
    if (magnitude >= 1e6 || (magnitude > 0 && magnitude < 0.001)) {
      return value.toExponential(1);
    }
    return String(Number(value.toPrecision(5)));
  }

  function timeLabel(ms) {
    return Math.abs(ms) > 0 && Math.abs(ms) < 1000
      ? formatValue(ms) + ' ms' : formatValue(ms / 1000) + ' s';
  }

  function niceStep(raw) {
    const power = 10 ** Math.floor(Math.log10(raw));
    const factor = raw / power;
    return power * ([1, 2, 2.5, 5, 10].find(n => n >= factor) || 10);
  }

  function scaleFor(min, max) {
    if (min === Infinity) return {low: -1, high: 1, step: 0.5};
    const padding = min === max ? (Math.abs(min) * 0.05 || 1) : (max - min) * 0.04;
    const step = niceStep((max - min + 2 * padding) / 5);
    return {
      low: Math.floor((min - padding) / step) * step,
      high: Math.ceil((max + padding) / step) * step,
      step,
    };
  }

  // A median tolerates missing packets. Sample at most 64 intervals per channel.
  function gapLimit(points, start, stop) {
    const intervals = [];
    const stride = Math.max(1, Math.ceil((stop - start) / 64));
    for (let i = start + 1; i < stop; i += stride) {
      const delta = points[i][0] - points[i - 1][0];
      if (delta > 0) intervals.push(delta);
    }
    if (intervals.length < 3) return Infinity;
    intervals.sort((a, b) => a - b);
    return intervals[Math.floor((intervals.length - 1) / 2)] * 4;
  }

  function readTheme(canvas) {
    const css = getComputedStyle(canvas);
    const color = (key, fallback) => css.getPropertyValue('--scope-' + key).trim() || fallback;
    return {
      bg: color('bg', '#10171d'), grid: color('grid', '#2b363f'),
      minor: color('minor-grid', '#1c272f'), text: color('text', '#95a4ae'),
      cursor: color('cursor', '#c2ced4'), tooltip: color('tooltip', '#18232b'),
    };
  }

  function prepare(series, channels, startMs, endMs) {
    const scales = new Map();
    const traces = channels.map(channel => {
      const points = series[channel.name] || [];
      const start = lowerBound(points, startMs);
      let stop = lowerBound(points, endMs);
      while (stop < points.length && points[stop][0] === endMs) stop++;
      // Without a declared unit the signal is scaled independently.
      const group = channel.unit || channel;
      const range = scales.get(group) || {min: Infinity, max: -Infinity};
      let count = 0;
      for (let i = start; i < stop; i++) {
        const v = points[i][1];
        if (!Number.isFinite(v)) continue;
        range.min = Math.min(range.min, v);
        range.max = Math.max(range.max, v);
        count++;
      }
      scales.set(group, range);
      return {channel, points, start, stop, count, group, gap: gapLimit(points, start, stop)};
    });
    for (const [group, range] of scales) scales.set(group, scaleFor(range.min, range.max));
    for (const trace of traces) trace.scale = scales.get(trace.group);
    return {traces, mixed: scales.size > 1};
  }

  function yAt(value, scale, plot) {
    return plot.bottom - (value - scale.low) / (scale.high - scale.low) * plot.height;
  }

  function drawTrace(ctx, trace, plot, xAt) {
    if (!trace.count) return;
    const {channel, points, start, stop, gap, scale} = trace;
    ctx.strokeStyle = ctx.fillStyle = channel.color || '#58d9bd';
    ctx.lineWidth = 1.7;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();

    // Keep both extrema of a screen column, in time order, so narrow spikes survive.
    let column = -Infinity, first = -1, last = -1, min = -1, max = -1;
    let segmentLength = 0;
    function vertex(i, move) {
      const p = points[i], x = xAt(p[0]), y = yAt(p[1], scale, plot);
      if (move) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    function flushColumn() {
      if (first < 0) return;
      vertex(first, segmentLength === 0);
      const early = Math.min(min, max), late = Math.max(min, max);
      if (early > first && early < last) vertex(early, false);
      if (late > early && late < last) vertex(late, false);
      if (last > first) vertex(last, false);
      segmentLength += last - first + 1;
      first = -1;
    }
    function endSegment() {
      flushColumn();
      if (segmentLength === 1) {
        const [t, v] = points[last];
        ctx.fillRect(xAt(t) - 1, yAt(v, scale, plot) - 1, 2, 2);
      }
      segmentLength = 0;
      column = -Infinity;
    }

    for (let i = start; i < stop; i++) {
      const [t, v] = points[i];
      if (!Number.isFinite(v)) {
        endSegment();
        continue;
      }
      if (i > start && t - points[i - 1][0] > gap) endSegment();
      const nextColumn = Math.floor(xAt(t));
      if (nextColumn !== column) {
        flushColumn();
        column = nextColumn;
        first = min = max = i;
      } else {
        if (v < points[min][1]) min = i;
        if (v > points[max][1]) max = i;
      }
      last = i;
    }
    endSegment();
    ctx.stroke();
  }

  class WaveScope {
    constructor(canvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext('2d');
      this.surface = document.createElement('canvas');
      this.base = this.surface.getContext('2d');
      this.model = {series: {}, channels: [], endMs: 0, windowMs: 10000};
      this.cursor = null;
      this.frame = 0;
      this.dirty = true;
      this.events = new AbortController();
      const options = {signal: this.events.signal};
      if (!canvas.hasAttribute('tabindex')) canvas.tabIndex = 0;
      if (!canvas.hasAttribute('aria-label')) canvas.setAttribute('aria-label', '信号波形，左右方向键移动测量游标');
      this.accessibleName = canvas.getAttribute('aria-label');

      const inspect = e => {
        const bounds = canvas.getBoundingClientRect();
        const x = e.clientX - bounds.left - canvas.clientLeft;
        const y = e.clientY - bounds.top - canvas.clientTop;
        const plot = this.plot;
        this.cursor = plot && x >= plot.left && x <= plot.right && y >= plot.top && y <= plot.bottom
          ? x : null;
        this.invalidate(false);
      };
      canvas.addEventListener('pointermove', inspect, options);
      canvas.addEventListener('pointerdown', inspect, options);
      canvas.addEventListener('pointerleave', () => this.clearCursor(), options);
      canvas.addEventListener('blur', () => this.clearCursor(), options);
      canvas.addEventListener('keydown', e => this.key(e), options);
      window.addEventListener('resize', () => this.invalidate(true), options);
      if (typeof ResizeObserver !== 'undefined') {
        this.observer = new ResizeObserver(() => this.invalidate(true));
        this.observer.observe(canvas);
      }
      this.invalidate(true);
    }

    update({series, channels, endMs, windowMs}) {
      if (!Number.isFinite(endMs) || !Number.isFinite(windowMs) || windowMs <= 0) return;
      this.model = {series: series || {}, channels: channels || [], endMs, windowMs};
      this.invalidate(true);
    }

    clearCursor() {
      this.cursor = null;
      this.canvas.setAttribute('aria-label', this.accessibleName);
      this.invalidate(false);
    }

    key(e) {
      if (!this.plot) return;
      if (e.key === 'Escape') return this.clearCursor();
      if (!['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(e.key)) return;
      e.preventDefault();
      const {left, width, right} = this.plot;
      const current = this.cursor ?? (left + width / 2);
      const step = width * (e.shiftKey ? 0.1 : 0.01);
      if (e.key === 'Home') this.cursor = left;
      else if (e.key === 'End') this.cursor = right;
      else this.cursor = Math.min(right, Math.max(left, current + (e.key === 'ArrowLeft' ? -step : step)));
      this.invalidate(false);
    }

    invalidate(baseChanged) {
      this.dirty ||= baseChanged;
      if (this.frame) return;
      this.frame = requestAnimationFrame(() => {
        this.frame = 0;
        if (this.dirty) {
          this.dirty = false;
          this.paintBase();
        }
        if (!this.plot) return;
        this.ctx.setTransform(1, 0, 0, 1, 0, 0);
        this.ctx.drawImage(this.surface, 0, 0);
        if (this.cursor !== null && this.traces.some(t => t.count)) this.paintCursor();
      });
    }

    paintBase() {
      const {canvas, surface, base: ctx, model} = this;
      const w = canvas.clientWidth, h = canvas.clientHeight;
      this.plot = null;
      if (w < 80 || h < 60) return;
      const ratio = window.devicePixelRatio || 1;
      const bw = Math.round(w * ratio), bh = Math.round(h * ratio);
      if (canvas.width !== bw || canvas.height !== bh) {
        canvas.width = bw;
        canvas.height = bh;
      }
      if (surface.width !== bw || surface.height !== bh) {
        surface.width = bw;
        surface.height = bh;
      }
      this.rx = bw / w;
      this.ry = bh / h;
      ctx.setTransform(this.rx, 0, 0, this.ry, 0, 0);
      const theme = this.theme = readTheme(canvas);
      ctx.fillStyle = theme.bg;
      ctx.fillRect(0, 0, w, h);
      const {series, channels, endMs, windowMs} = model;
      const startMs = endMs - windowMs;
      const {traces, mixed} = prepare(series, channels, startMs, endMs);
      this.traces = traces;
      const axis = mixed ? {low: 0, high: 100, step: 25} : (traces[0]?.scale || scaleFor(Infinity, -Infinity));
      const steps = Math.min(10, Math.round((axis.high - axis.low) / axis.step));
      const labels = Array.from({length: steps + 1}, (_, i) => formatValue(axis.low + i * axis.step));
      ctx.font = mono;
      const left = Math.min(w * 0.3, Math.max(...labels.map(s => ctx.measureText(s).width)) + 17);
      const plot = this.plot = {left, top: 21, right: w - 17, bottom: h - 25};
      plot.width = plot.right - left;
      plot.height = plot.bottom - plot.top;
      const xAt = t => left + (t - startMs) / windowMs * plot.width;
      ctx.lineWidth = 1;
      ctx.font = axisFont;
      ctx.fillStyle = theme.text;
      ctx.textAlign = 'left';
      ctx.fillText(mixed ? '相对量程 (%)' : (channels[0]?.unit || '数值'), 8, 12);

      function grid(x1, y1, x2, y2, color) {
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();
      }
      ctx.font = mono;
      ctx.textAlign = 'right';
      for (let i = 0; i <= steps; i++) {
        const y = yAt(axis.low + axis.step * i, axis, plot);
        grid(left, y, plot.right, y, theme.grid);
        ctx.fillText(labels[i], left - 7, y + 3);
        if (i < steps) {
          const mid = y - plot.height / steps / 2;
          grid(left, mid, plot.right, mid, theme.minor);
        }
      }
      const timeStep = niceStep(windowMs / Math.max(2, Math.floor(plot.width / 80)));
      for (let i = 0; i * timeStep <= windowMs; i++) {
        const x = xAt(endMs - i * timeStep);
        grid(x, plot.top, x, plot.bottom, theme.grid);
        ctx.textAlign = i === 0 ? 'right' : 'center';
        ctx.fillText(timeLabel(-i * timeStep), x, h - 7);
        const mid = x - plot.width * timeStep / windowMs / 2;
        if (mid > left) grid(mid, plot.top, mid, plot.bottom, theme.minor);
      }
      ctx.save();
      ctx.beginPath();
      ctx.rect(left - 1, plot.top, plot.width + 2, plot.height);
      ctx.clip();
      for (const trace of traces) drawTrace(ctx, trace, plot, xAt);
      ctx.restore();

      if (!traces.some(t => t.count)) {
        ctx.fillStyle = theme.text;
        ctx.font = '13px system-ui, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(traces.length ? '当前时间窗暂无采样' : '选择信号以显示波形', left + plot.width / 2, plot.top + plot.height / 2);
      }
    }

    paintCursor() {
      const {ctx, theme, plot, model, traces} = this;
      const x = this.cursor;
      if (x < plot.left || x > plot.right) return;
      const offset = (x - plot.right) / plot.width * model.windowMs;
      const t = model.endMs + offset;
      ctx.setTransform(this.rx, 0, 0, this.ry, 0, 0);
      ctx.strokeStyle = theme.cursor;
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 4]);
      ctx.beginPath();
      ctx.moveTo(x, plot.top);
      ctx.lineTo(x, plot.bottom);
      ctx.stroke();
      ctx.setLineDash([]);
      const rows = traces.map(trace => {
        const {points, start, stop, channel, scale, gap} = trace;
        const next = lowerBound(points, t);
        const index = next > start && (next >= stop || t - points[next - 1][0] <= points[next][0] - t) ? next - 1 : next;
        const p = points[index];
        const valid = index >= start && index < stop && Number.isFinite(p[1]) &&
          Math.abs(p[0] - t) <= Math.min(gap / 2, model.windowMs * 0.075);
        const color = channel.color || '#58d9bd';
        if (valid) {
          ctx.fillStyle = color;
          ctx.beginPath();
          ctx.arc(plot.right + (p[0] - model.endMs) / model.windowMs * plot.width, yAt(p[1], scale, plot), 3, 0, Math.PI * 2);
          ctx.fill();
        }
        return {label: channel.label || channel.name, color,
          value: valid ? formatValue(p[1]) + (channel.unit ? ' ' + channel.unit : '') : '—'};
      });

      const title = timeLabel(offset);
      if (document.activeElement === this.canvas) {
        this.canvas.setAttribute('aria-label', [title, ...rows.map(r => r.label + ' ' + r.value)].join('，'));
      }
      ctx.font = mono;
      const line = 19;
      const maxRows = Math.max(1, Math.floor((plot.height - 26) / line));
      const visible = rows.slice(0, maxRows);
      if (visible.length < rows.length) visible[maxRows - 1] = {label: '其余通道', value: '+' + (rows.length - maxRows + 1), color: theme.text};
      const width = Math.min(plot.width, Math.max(120, ...visible.map(r => ctx.measureText(r.label + r.value).width + 40)));
      const height = visible.length * line + 26;
      const bx = Math.min(plot.right - width, Math.max(plot.left, x + width + 12 <= plot.right ? x + 10 : x - width - 10));
      const by = plot.top + 3;
      ctx.fillStyle = theme.tooltip;
      ctx.fillRect(bx, by, width, height);
      ctx.strokeStyle = theme.grid;
      ctx.strokeRect(bx, by, width, height);
      ctx.textAlign = 'left';
      ctx.fillStyle = theme.cursor;
      ctx.fillText(title, bx + 9, by + 16);
      visible.forEach((row, i) => {
        const y = by + 16 + (i + 1) * line;
        ctx.fillStyle = row.color;
        ctx.fillRect(bx + 9, y - 6, 5, 5);
        ctx.fillStyle = theme.text;
        ctx.textAlign = 'left';
        ctx.fillText(row.label, bx + 20, y, Math.max(5, width - 38 - ctx.measureText(row.value).width));
        ctx.textAlign = 'right';
        ctx.fillStyle = theme.cursor;
        ctx.fillText(row.value, bx + width - 9, y);
      });
    }

    destroy() {
      this.events.abort();
      this.observer?.disconnect();
      cancelAnimationFrame(this.frame);
      this.canvas.setAttribute('aria-label', this.accessibleName);
    }
  }

  window.WaveScope = WaveScope;
})();
