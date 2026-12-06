// Lightweight canvas time-series charts (rolling window) with crosshair + tooltip.
// One y-axis per chart; two-series charts get a legend, single-series are titled.

const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

export class TimeChart {
  constructor(parent, { title, unit, series, window = 180, min = null, max = null, fmt = (v) => v.toFixed(1) }) {
    this.title = title; this.unit = unit; this.series = series; this.window = window;
    this.min = min; this.max = max; this.fmt = fmt;
    this.data = series.map(() => []);
    this.t = [];
    this.el = document.createElement('div');
    this.el.className = 'chart';
    const legend = series.length > 1
      ? `<div class="legend">${series.map((s) => `<span><i style="background:${s.color}"></i>${s.name}</span>`).join('')}</div>` : '';
    this.el.innerHTML = `<div class="ch-head"><span class="ch-title">${title}</span><span class="ch-val"></span></div>${legend}<canvas></canvas><div class="tip"></div>`;
    parent.appendChild(this.el);
    this.canvas = this.el.querySelector('canvas');
    this.valEl = this.el.querySelector('.ch-val');
    this.tip = this.el.querySelector('.tip');
    this.hover = null;
    this.canvas.addEventListener('mousemove', (e) => { const r = this.canvas.getBoundingClientRect(); this.hover = { x: e.clientX - r.left, y: e.clientY - r.top }; this.draw(); });
    this.canvas.addEventListener('mouseleave', () => { this.hover = null; this.tip.style.display = 'none'; this.draw(); });
  }

  push(t, values) {
    this.t.push(t);
    values.forEach((v, i) => this.data[i].push(v));
    while (this.t.length && this.t[0] < t - this.window) { this.t.shift(); this.data.forEach((d) => d.shift()); }
    const last = values[0];
    this.valEl.textContent = last == null || Number.isNaN(last) ? '–' : `${this.fmt(last)} ${this.unit}`;
  }

  clear() { this.t = []; this.data = this.series.map(() => []); this.valEl.textContent = ''; this.draw(); }

  draw() {
    const c = this.canvas, dpr = window.devicePixelRatio || 1;
    const W = c.clientWidth, H = c.clientHeight;
    if (!W || !H) return;
    if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
    const g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    const padL = 34, padR = 6, padT = 4, padB = 14;
    const pw = W - padL - padR, ph = H - padT - padB;
    const t1 = this.t.length ? this.t[this.t.length - 1] : 0, t0 = t1 - this.window;
    let lo = Infinity, hi = -Infinity;
    for (const d of this.data) for (const v of d) if (v != null && !Number.isNaN(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    if (!isFinite(lo)) { lo = 0; hi = 1; }
    if (this.min !== null) lo = Math.min(lo, this.min);
    if (this.max !== null) hi = Math.max(hi, this.max);
    if (hi - lo < 1e-6) { hi += 1; lo -= 1; }
    const span = hi - lo; if (this.max === null) hi += span * 0.08; if (this.min === null) lo -= span * 0.08;
    const X = (t) => padL + ((t - t0) / this.window) * pw;
    const Y = (v) => padT + (1 - (v - lo) / (hi - lo)) * ph;

    // recessive grid + axis labels
    g.strokeStyle = '#262c35'; g.lineWidth = 1; g.fillStyle = css('--text-muted') || '#6b7480';
    g.font = '10px ui-monospace, Consolas, monospace'; g.textAlign = 'right'; g.textBaseline = 'middle';
    for (let i = 0; i <= 3; i++) {
      const v = lo + ((hi - lo) * i) / 3, y = Y(v);
      g.beginPath(); g.moveTo(padL, y + 0.5); g.lineTo(W - padR, y + 0.5); g.stroke();
      g.fillText(niceNum(v), padL - 4, y);
    }
    g.textAlign = 'center'; g.textBaseline = 'top';
    for (let k = 0; k <= 3; k++) {
      const t = t0 + (this.window * k) / 3;
      g.fillText(`${Math.max(0, Math.round(t))}s`, X(t), H - padB + 2);
    }

    // series (2px lines)
    this.series.forEach((s, si) => {
      const d = this.data[si];
      g.strokeStyle = s.color; g.lineWidth = 2; g.lineJoin = 'round'; g.setLineDash(s.dash || []);
      g.beginPath();
      let pen = false;
      for (let i = 0; i < d.length; i++) {
        const v = d[i];
        if (v == null || Number.isNaN(v)) { pen = false; continue; }
        const x = X(this.t[i]), y = Y(v);
        if (!pen) { g.moveTo(x, y); pen = true; } else g.lineTo(x, y);
      }
      g.stroke();
      g.setLineDash([]);
    });

    // crosshair + tooltip
    if (this.hover && this.t.length) {
      const th = t0 + ((this.hover.x - padL) / pw) * this.window;
      let idx = 0, best = Infinity;
      for (let i = 0; i < this.t.length; i++) { const d = Math.abs(this.t[i] - th); if (d < best) { best = d; idx = i; } }
      const x = X(this.t[idx]);
      g.strokeStyle = '#7d8794'; g.lineWidth = 1;
      g.beginPath(); g.moveTo(x + 0.5, padT); g.lineTo(x + 0.5, padT + ph); g.stroke();
      this.series.forEach((s, si) => {
        const v = this.data[si][idx];
        if (v == null || Number.isNaN(v)) return;
        g.fillStyle = s.color; g.strokeStyle = '#1c2129'; g.lineWidth = 2;
        g.beginPath(); g.arc(x, Y(v), 4, 0, Math.PI * 2); g.fill(); g.stroke();
      });
      const rows = this.series.map((s, si) => {
        const v = this.data[si][idx];
        return `${this.series.length > 1 ? s.name + ': ' : ''}${v == null || Number.isNaN(v) ? '–' : this.fmt(v)} ${this.unit}`;
      });
      this.tip.innerHTML = `t = ${this.t[idx].toFixed(1)} s<br>${rows.join('<br>')}`;
      this.tip.style.display = 'block';
      const tx = Math.min(Math.max(8, x + 12), W - 130);
      this.tip.style.left = `${tx}px`; this.tip.style.top = '24px';
    }
  }
}

function niceNum(v) {
  const a = Math.abs(v);
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(0);
  return v.toFixed(1);
}
