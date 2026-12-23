/* TuneLoop UI. All numerics live in sim.js (window.TuneLoop); this file is
 * state, controls, canvas rendering and file export only. */
(function () {
  'use strict';
  const TL = window.TuneLoop;
  const $ = (id) => document.getElementById(id);
  const clone = (o) => JSON.parse(JSON.stringify(o));
  const fmt = (v, d) => (v === null || v === undefined || !Number.isFinite(v)
    ? '—' : Number(v).toFixed(d === undefined ? 2 : d));
  const PALETTE = ['#f472b6', '#fbbf24', '#a78bfa', '#34d399', '#f87171', '#38bdf8', '#e879f9', '#facc15'];

  /* ---------------- state ---------------- */
  let cfg = loadInitialConfig();
  let result = null;
  let savedRuns = [];
  let runCounter = 0;
  let hoverIndex = null;
  let pendingGains = null;
  let rafPending = false;

  function loadInitialConfig() {
    if (location.hash.length > 8) {
      try {
        const json = decodeURIComponent(escape(atob(
          location.hash.slice(1).replace(/-/g, '+').replace(/_/g, '/'))));
        return TL.normalizeConfig(JSON.parse(json));
      } catch (e) { /* fall through */ }
    }
    try {
      const saved = localStorage.getItem('tuneloop-config');
      if (saved) return TL.normalizeConfig(JSON.parse(saved));
    } catch (e) { /* file:// or private mode */ }
    return TL.normalizeConfig(clone(TL.PRESETS[0].config));
  }

  function persist() {
    try { localStorage.setItem('tuneloop-config', JSON.stringify(cfg)); } catch (e) { /* ignore */ }
  }

  let toastTimer = null;
  function toast(msg) {
    const el = $('toast');
    el.textContent = msg;
    el.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.hidden = true; }, 3200);
  }

  /* ---------------- parameter controls ---------------- */
  // Each definition: [path, label, unit, min, max, step, decimals]
  const PLANT_PARAMS = {
    first: [
      ['plant.K', 'Gain K', '', 0.1, 4, 0.01, 2],
      ['plant.tau', 'Time constant τ', 's', 0.05, 6, 0.01, 2]
    ],
    second: [
      ['plant.K', 'Gain K', '', 0.1, 4, 0.01, 2],
      ['plant.wn', 'Natural freq. ωn', 'rad/s', 0.3, 8, 0.05, 2],
      ['plant.zeta', 'Damping ζ', '', 0.02, 1.6, 0.01, 2]
    ],
    integrator: [
      ['plant.K', 'Gain K', '', 0.1, 4, 0.01, 2],
      ['plant.tau', 'Lag τ', 's', 0.02, 2, 0.01, 2]
    ],
    deadtime: [
      ['plant.K', 'Gain K', '', 0.1, 4, 0.01, 2],
      ['plant.tau', 'Time constant τ', 's', 0.1, 8, 0.05, 2],
      ['plant.delay', 'Dead time L', 's', 0, 4, 0.05, 2]
    ]
  };
  const PID_PARAMS = [
    ['controller.Kp', 'Kp — proportional', '', 0, 12, 0.01, 2],
    ['controller.Ki', 'Ki — integral', '1/s', 0, 8, 0.01, 2],
    ['controller.Kd', 'Kd — derivative', 's', 0, 4, 0.01, 2],
    ['controller.N', 'Derivative filter N', '', 1, 60, 1, 0],
    ['controller.umin', 'Actuator min umin', '', -15, 0, 0.1, 1],
    ['controller.umax', 'Actuator max umax', '', 0, 15, 0.1, 1]
  ];
  const MPC_PARAMS = [
    ['controller.mpc.horizon', 'Prediction horizon', 'steps ×0.1s', 5, 60, 1, 0],
    ['controller.mpc.controlHorizon', 'Control horizon', 'moves', 1, 15, 1, 0],
    ['controller.mpc.Q', 'Tracking weight Q', '', 0.05, 5, 0.05, 2],
    ['controller.mpc.dR', 'Move penalty Δu', '', 0, 1, 0.005, 3],
    ['controller.mpc.R', 'Effort penalty u', '', 0, 0.1, 0.001, 3],
    ['controller.umin', 'Actuator min umin', '', -15, 0, 0.1, 1],
    ['controller.umax', 'Actuator max umax', '', 0, 15, 0.1, 1]
  ];
  const EXPERIMENT_PARAMS = [
    ['setpoint', 'Setpoint', '', -2, 3, 0.05, 2],
    ['duration', 'Simulation length', 's', 3, 40, 0.5, 1]
  ];
  const DIST_PARAMS = [
    ['disturbance.time', 'Disturbance at t', 's', 0, 40, 0.1, 1],
    ['disturbance.magnitude', 'Disturbance size', '', -2, 2, 0.05, 2]
  ];

  function getPath(obj, path) {
    return path.split('.').reduce((o, k) => o[k], obj);
  }
  function setPath(obj, path, value) {
    const parts = path.split('.');
    let o = obj;
    for (let i = 0; i < parts.length - 1; i++) o = o[parts[i]];
    o[parts[parts.length - 1]] = value;
  }

  function buildParams(container, defs) {
    container.innerHTML = '';
    defs.forEach(([path, label, unit, min, max, step, decimals]) => {
      const wrap = document.createElement('div');
      wrap.className = 'param';
      const id = 'p-' + path.replace(/\./g, '-');
      wrap.innerHTML =
        '<div class="param-head"><label for="' + id + '">' + label +
        (unit ? ' <span class="unit">(' + unit + ')</span>' : '') + '</label>' +
        '<input type="number" id="' + id + '-num" step="' + step + '" aria-label="' + label + ' value"></div>' +
        '<input type="range" id="' + id + '" min="' + min + '" max="' + max + '" step="' + step +
        '" aria-label="' + label + '">';
      container.appendChild(wrap);
      const slider = wrap.querySelector('input[type=range]');
      const number = wrap.querySelector('input[type=number]');
      const sync = () => {
        const v = getPath(cfg, path);
        slider.value = Math.min(max, Math.max(min, v));
        number.value = Number(v).toFixed(decimals);
      };
      sync();
      wrap._sync = sync;
      slider.addEventListener('input', () => {
        setPath(cfg, path, parseFloat(slider.value));
        number.value = parseFloat(slider.value).toFixed(decimals);
        onConfigChanged();
      });
      number.addEventListener('change', () => {
        const v = parseFloat(number.value);
        if (Number.isFinite(v)) { setPath(cfg, path, v); sync(); onConfigChanged(); }
        else sync();
      });
    });
  }

  function syncAllParams() {
    document.querySelectorAll('.param').forEach((el) => { if (el._sync) el._sync(); });
  }

  /* ---------------- presets / mode ---------------- */
  function renderPresets(activeId) {
    const list = $('preset-list');
    list.innerHTML = '';
    TL.PRESETS.forEach((preset) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'preset' + (preset.id === activeId ? ' active' : '');
      btn.setAttribute('role', 'option');
      btn.setAttribute('aria-selected', preset.id === activeId ? 'true' : 'false');
      btn.innerHTML = '<strong></strong><span></span>';
      btn.querySelector('strong').textContent = preset.name;
      btn.querySelector('span').textContent = preset.blurb;
      btn.addEventListener('click', () => {
        cfg = TL.normalizeConfig(clone(preset.config));
        renderPresets(preset.id);
        refreshControls();
        run();
        toast('Preset loaded: ' + preset.name);
      });
      list.appendChild(btn);
    });
  }

  function refreshControls() {
    $('plant-type').value = cfg.plant.type;
    buildParams($('plant-params'), PLANT_PARAMS[cfg.plant.type]);
    buildParams($('pid-params'), PID_PARAMS);
    buildParams($('mpc-params'), MPC_PARAMS);
    buildParams($('experiment-params'), EXPERIMENT_PARAMS);
    buildParams($('dist-params'), DIST_PARAMS);
    $('dist-enabled').checked = cfg.disturbance.enabled;
    $('dist-kind').value = cfg.disturbance.kind;
    updateModeUI();
    updatePlantText();
  }

  function updateModeUI() {
    const isPid = cfg.controller.mode === 'pid';
    $('mode-pid').classList.toggle('active', isPid);
    $('mode-mpc').classList.toggle('active', !isPid);
    $('mode-pid').setAttribute('aria-selected', isPid ? 'true' : 'false');
    $('mode-mpc').setAttribute('aria-selected', !isPid ? 'true' : 'false');
    $('pid-params').hidden = !isPid;
    $('mpc-params').hidden = isPid;
    $('controller-hint').textContent = isPid
      ? 'Derivative on measurement + filtered, conditional-integration anti-windup, hard output saturation.'
      : 'Receding-horizon QP every 0.1 s on an exactly discretised plant model (dead time included), offset-free input-disturbance observer, hard input constraints.';
  }

  function updatePlantText() {
    const p = cfg.plant;
    const text = {
      first: 'G(s) = ' + fmt(p.K) + ' / (' + fmt(p.tau) + 's + 1) — e.g. motor speed, heater, RC filter.',
      second: 'G(s) = ' + fmt(p.K) + '·' + fmt(p.wn) + '² / (s² + 2·' + fmt(p.zeta) + '·' + fmt(p.wn) +
        's + ' + fmt(p.wn) + '²) — e.g. robot joint, suspension, RLC. ζ < 1 rings.',
      integrator: 'G(s) = ' + fmt(p.K) + ' / (s(' + fmt(p.tau) + 's + 1)) — e.g. altitude, position, tank level. No steady-state gain: P-only control cannot hold it.',
      deadtime: 'G(s) = ' + fmt(p.K) + '·e^(−' + fmt(p.delay) + 's) / (' + fmt(p.tau) +
        's + 1) — e.g. thermal/process loops, long pipes, networked IoT actuators.'
    }[p.type];
    $('plant-equation').textContent = text;
  }

  function onConfigChanged() {
    cfg = TL.normalizeConfig(cfg);
    updatePlantText();
    persist();
    if (!rafPending) {
      rafPending = true;
      requestAnimationFrame(() => { rafPending = false; run(); });
    }
  }

  /* ---------------- simulation + rendering ---------------- */
  function run() {
    result = TL.simulate(cfg);
    renderChart();
    renderMetrics();
    renderLegend();
    renderStatus();
  }

  function controllerSummary(c) {
    if (c.controller.mode === 'mpc') {
      const m = c.controller.mpc;
      return 'MPC · N=' + m.horizon + ' M=' + m.controlHorizon + ' Q=' + fmt(m.Q) + ' ΔR=' + fmt(m.dR, 3);
    }
    const k = c.controller;
    return 'PID · Kp=' + fmt(k.Kp) + ' Ki=' + fmt(k.Ki) + ' Kd=' + fmt(k.Kd);
  }

  function renderStatus() {
    const m = result.metrics;
    const el = $('status-line');
    $('chart-subtitle').textContent =
      controllerSummary(cfg) + '  ·  ' + cfg.plant.type + ' plant  ·  dt = 10 ms, RK4';
    let html;
    if (result.diverged) {
      html = '<span class="bad">⚠ Loop diverged</span> — gains are far too hot for this plant. Back Kp/Ki off or switch to MPC.';
    } else if (result.saturatedFraction > 0.25) {
      html = '<span class="warn">Actuator saturated ' + fmt(result.saturatedFraction * 100, 0) +
        '% of the run.</span> Anti-windup is containing the integrator, but a bigger actuator (or gentler gains) would track better.';
    } else if ((m.overshoot || 0) > 25) {
      html = '<span class="warn">Overshoot ' + fmt(m.overshoot, 0) + '%</span> — lively, but on real hardware that is a crashed drone / spilled tank. More Kd or less Kp.';
    } else if (Math.abs(m.steadyStateError) > 0.05 * Math.max(0.2, Math.abs(cfg.setpoint))) {
      html = '<span class="warn">Steady-state error ' + fmt(m.steadyStateError, 3) +
        ' remains.</span> ' + (cfg.controller.mode === 'pid' && cfg.controller.Ki === 0
          ? 'Ki = 0: proportional control alone cannot remove offset on this plant.'
          : 'Still recovering from the disturbance, or integral action is too weak.');
    } else {
      html = '<span class="good">✓ Tracking well.</span> Cost (normalised IAE + penalties) = ' +
        fmt(result.cost, 3) + '. Save this run, then try to beat it.';
    }
    el.innerHTML = html;
  }

  function renderMetrics() {
    const m = result.metrics;
    const cards = [
      ['Rise time 10–90%', fmt(m.riseTime), 's', 'how fast it gets there'],
      ['Overshoot', fmt(m.overshoot, 1), '%', 'peak ' + fmt(m.peak, 3) + ' @ ' + fmt(m.peakTime, 2) + ' s'],
      ['Settling ±2%', fmt(m.settlingTime), 's', m.settlingTime === null ? 'not settled in window' : 'last exit from the band'],
      ['Steady-state err', fmt(m.steadyStateError, 3), '', 'final value ' + fmt(m.finalValue, 3)],
      ['IAE', fmt(m.iae, 3), '', '∫|error| dt — lower is better'],
      ['ITAE', fmt(m.itae, 3), '', 'time-weighted |error|'],
      ['Control effort', fmt(m.effort, 2), '', '∫|u| dt · RMS u = ' + fmt(m.rmsU, 2)],
      ['Saturation', fmt(result.saturatedFraction * 100, 0), '%', 'of run at an actuator limit']
    ];
    $('metrics').innerHTML = cards.map(([k, v, unit, sub]) =>
      '<div class="metric"><div class="k">' + k + '</div><div class="v">' + v +
      (unit ? ' <small>' + unit + '</small>' : '') + '</div><div class="sub">' + sub + '</div></div>'
    ).join('');
  }

  function renderLegend() {
    const items = [
      ['#2dd4bf', 'output y(t) — current'],
      ['#e8ecf8', 'setpoint']
    ];
    if ($('show-u').checked) items.push(['#818cf8', 'control u(t) (right axis)']);
    if ($('show-saved').checked) {
      savedRuns.filter((r) => r.visible).forEach((r) => items.push([r.color, r.name]));
    }
    if (cfg.disturbance.enabled) items.push(['#fbbf24', 'disturbance step']);
    $('legend').innerHTML = items.map(([color, label]) =>
      '<span><i style="background:' + color + '"></i>' + label + '</span>').join('');
  }

  /* ---------------- canvas chart ---------------- */
  function niceTicks(min, max, count) {
    const span = max - min || 1;
    const step0 = span / count;
    const mag = Math.pow(10, Math.floor(Math.log10(step0)));
    const step = [1, 2, 2.5, 5, 10].map((s) => s * mag).find((s) => s >= step0) || 10 * mag;
    const ticks = [];
    for (let v = Math.ceil(min / step) * step; v <= max + 1e-9; v += step) ticks.push(v);
    return ticks;
  }

  function renderChart() {
    const canvas = $('chart');
    const dpr = window.devicePixelRatio || 1;
    const W = canvas.clientWidth, H = canvas.clientHeight;
    if (!W || !H) return;
    if (canvas.width !== W * dpr || canvas.height !== H * dpr) {
      canvas.width = W * dpr; canvas.height = H * dpr;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);

    const showU = $('show-u').checked;
    const pad = { l: 54, r: showU ? 54 : 18, t: 16, b: 36 };
    const plotW = W - pad.l - pad.r, plotH = H - pad.t - pad.b;
    const tMax = cfg.duration;

    let yMin = Math.min(0, cfg.setpoint), yMax = Math.max(0, cfg.setpoint);
    const scan = (arr) => arr.forEach((v) => {
      if (Number.isFinite(v)) { yMin = Math.min(yMin, v); yMax = Math.max(yMax, v); }
    });
    scan(result.y);
    if ($('show-saved').checked) savedRuns.filter((r) => r.visible).forEach((r) => scan(r.result.y));
    const yPad = (yMax - yMin || 1) * 0.12;
    yMin -= yPad; yMax += yPad;
    const uMin = Math.min(cfg.controller.umin, 0), uMax = Math.max(cfg.controller.umax, 0);

    const X = (t) => pad.l + (t / tMax) * plotW;
    const Y = (v) => pad.t + (1 - (v - yMin) / (yMax - yMin)) * plotH;
    const Yu = (v) => pad.t + (1 - (v - uMin) / ((uMax - uMin) || 1)) * plotH;
    canvas._geom = { X, Y, Yu, pad, plotW, tMax };

    ctx.font = '11px system-ui, sans-serif';
    // grid + y axis
    niceTicks(yMin, yMax, 6).forEach((v) => {
      const yy = Y(v);
      ctx.strokeStyle = Math.abs(v) < 1e-9 ? 'rgba(232,236,248,.28)' : 'rgba(120,135,190,.16)';
      ctx.beginPath(); ctx.moveTo(pad.l, yy); ctx.lineTo(pad.l + plotW, yy); ctx.stroke();
      ctx.fillStyle = '#97a3c4'; ctx.textAlign = 'right';
      ctx.fillText(fmt(v, Math.abs(v) < 1 ? 2 : 1), pad.l - 8, yy + 4);
    });
    // x axis
    niceTicks(0, tMax, 8).forEach((v) => {
      const xx = X(v);
      ctx.strokeStyle = 'rgba(120,135,190,.10)';
      ctx.beginPath(); ctx.moveTo(xx, pad.t); ctx.lineTo(xx, pad.t + plotH); ctx.stroke();
      ctx.fillStyle = '#97a3c4'; ctx.textAlign = 'center';
      ctx.fillText(fmt(v, v % 1 ? 1 : 0), xx, pad.t + plotH + 20);
    });
    ctx.fillStyle = '#6b779e'; ctx.textAlign = 'center';
    ctx.fillText('time (s)', pad.l + plotW / 2, H - 4);
    ctx.save();
    ctx.translate(14, pad.t + plotH / 2); ctx.rotate(-Math.PI / 2);
    ctx.fillText('output y', 0, 0); ctx.restore();
    if (showU) {
      ctx.fillStyle = '#818cf8'; ctx.textAlign = 'left';
      niceTicks(uMin, uMax, 4).forEach((v) => ctx.fillText(fmt(v, 0), pad.l + plotW + 8, Yu(v) + 4));
      ctx.save();
      ctx.translate(W - 6, pad.t + plotH / 2); ctx.rotate(Math.PI / 2);
      ctx.textAlign = 'center'; ctx.fillText('control u', 0, 0); ctx.restore();
    }

    const line = (t, values, yFn, color, width, dash) => {
      ctx.strokeStyle = color; ctx.lineWidth = width;
      ctx.setLineDash(dash || []);
      ctx.beginPath();
      let started = false;
      for (let i = 0; i < t.length; i++) {
        if (t[i] > tMax) break;
        const xx = X(t[i]), yy = yFn(values[i]);
        if (!started) { ctx.moveTo(xx, yy); started = true; } else ctx.lineTo(xx, yy);
      }
      ctx.stroke(); ctx.setLineDash([]);
    };

    // settling band ±2% of setpoint
    if (Math.abs(cfg.setpoint) > 1e-9) {
      const band = 0.02 * Math.abs(cfg.setpoint);
      ctx.fillStyle = 'rgba(45,212,191,.07)';
      ctx.fillRect(pad.l, Y(cfg.setpoint + band), plotW, Y(cfg.setpoint - band) - Y(cfg.setpoint + band));
    }
    // setpoint
    line([0, tMax], [cfg.setpoint, cfg.setpoint], Y, 'rgba(232,236,248,.75)', 1.4, [6, 5]);
    // disturbance marker
    if (cfg.disturbance.enabled && cfg.disturbance.time <= tMax) {
      const xx = X(cfg.disturbance.time);
      ctx.strokeStyle = 'rgba(251,191,36,.65)'; ctx.lineWidth = 1.2; ctx.setLineDash([3, 4]);
      ctx.beginPath(); ctx.moveTo(xx, pad.t); ctx.lineTo(xx, pad.t + plotH); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = '#fbbf24'; ctx.textAlign = 'left';
      ctx.fillText('disturbance ' + fmt(cfg.disturbance.magnitude, 2), xx + 5, pad.t + 12);
    }
    // saved runs
    if ($('show-saved').checked) {
      savedRuns.filter((r) => r.visible).forEach((r) =>
        line(r.result.t, r.result.y, Y, r.color, 1.7));
    }
    // control signal
    if (showU) line(result.t, result.u, Yu, 'rgba(129,140,248,.85)', 1.5);
    // current output (glow + core)
    ctx.shadowColor = 'rgba(45,212,191,.55)'; ctx.shadowBlur = 9;
    line(result.t, result.y, Y, '#2dd4bf', 2.6);
    ctx.shadowBlur = 0;

    // hover crosshair
    if (hoverIndex !== null && result.t[hoverIndex] !== undefined) {
      const i = hoverIndex;
      const xx = X(result.t[i]);
      ctx.strokeStyle = 'rgba(232,236,248,.35)'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(xx, pad.t); ctx.lineTo(xx, pad.t + plotH); ctx.stroke();
      const dot = (yy, color) => {
        ctx.fillStyle = color; ctx.beginPath();
        ctx.arc(xx, yy, 4, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = '#0a1128'; ctx.stroke();
      };
      dot(Y(result.y[i]), '#2dd4bf');
      if (showU) dot(Yu(result.u[i]), '#818cf8');
    }
  }

  function chartHover(event) {
    const canvas = $('chart');
    const rect = canvas.getBoundingClientRect();
    const geom = canvas._geom;
    if (!geom) return;
    const mx = event.clientX - rect.left;
    const frac = (mx - geom.pad.l) / geom.plotW;
    if (frac < 0 || frac > 1) { clearHover(); return; }
    const time = frac * geom.tMax;
    hoverIndex = Math.max(0, Math.min(result.t.length - 1, Math.round(time / cfg.dt)));
    const i = hoverIndex;
    const tip = $('chart-tooltip');
    tip.innerHTML = 't = ' + fmt(result.t[i], 2) + ' s<br>y = ' + fmt(result.y[i], 3) +
      '<br>u = ' + fmt(result.u[i], 3) + '<br>error = ' + fmt(cfg.setpoint - result.y[i], 3);
    tip.hidden = false;
    const wrap = canvas.parentElement.getBoundingClientRect();
    let left = event.clientX - wrap.left + 14;
    if (left > wrap.width - 130) left -= 150;
    tip.style.left = left + 'px';
    tip.style.top = (event.clientY - wrap.top + 12) + 'px';
    renderChart();
  }
  function clearHover() {
    hoverIndex = null;
    $('chart-tooltip').hidden = true;
    renderChart();
  }

  /* ---------------- saved runs ---------------- */
  function saveRun(customName) {
    runCounter++;
    const runObj = {
      id: runCounter,
      name: customName || ('Run ' + runCounter + ' · ' + (cfg.controller.mode === 'mpc' ? 'MPC' : 'PID')),
      color: PALETTE[(runCounter - 1) % PALETTE.length],
      config: clone(cfg),
      result: clone({ t: result.t, y: result.y, u: result.u, metrics: result.metrics, cost: result.cost }),
      visible: true
    };
    savedRuns.push(runObj);
    renderRuns();
    renderChart(); renderLegend();
    if (!customName) {
      toast('Saved ' + runObj.name + ' (' + controllerSummary(cfg) + '). Change something and compare.');
    }
    return runObj;
  }

  function renderRuns() {
    const body = $('runs-body');
    $('runs-empty').style.display = savedRuns.length ? 'none' : '';
    const best = (key) => savedRuns.length > 1
      ? Math.min(...savedRuns.map((r) => (r.result.metrics[key] === null ? Infinity : r.result.metrics[key])))
      : null;
    const bestIae = best('iae'), bestOv = best('overshoot');
    const bestCost = savedRuns.length > 1 ? Math.min(...savedRuns.map((r) => r.result.cost)) : null;
    body.innerHTML = savedRuns.map((r) => {
      const m = r.result.metrics;
      const cell = (v, isBest) => '<td' + (isBest ? ' class="best"' : '') + '>' + v + '</td>';
      return '<tr><td><span class="swatch" style="background:' + r.color + '"></span>' + r.name + '</td>' +
        '<td style="text-align:left;color:var(--muted)">' + controllerSummary(r.config) + '</td>' +
        cell(fmt(m.riseTime), false) +
        cell(fmt(m.overshoot, 1) + '%', m.overshoot === bestOv) +
        cell(fmt(m.settlingTime), false) +
        cell(fmt(m.iae, 3), m.iae === bestIae) +
        cell(fmt(m.steadyStateError, 3), false) +
        cell(fmt(r.result.cost, 3), r.result.cost === bestCost) +
        '<td class="row-actions">' +
        '<button data-act="load" data-id="' + r.id + '" title="Load this configuration">load</button>' +
        '<button data-act="toggle" data-id="' + r.id + '">' + (r.visible ? 'hide' : 'show') + '</button>' +
        '<button data-act="delete" data-id="' + r.id + '">✕</button></td></tr>';
    }).join('');
  }

  /* ---------------- auto-tuning ---------------- */
  function showAutotune(title, bodyHtml, gains) {
    pendingGains = gains;
    const box = $('autotune-result');
    box.hidden = false;
    box.innerHTML = '<strong>' + title + '</strong><br>' + bodyHtml +
      (gains ? '<button class="btn primary" id="btn-apply-gains" type="button">Apply these gains</button>' : '');
    const apply = $('btn-apply-gains');
    if (apply) apply.addEventListener('click', () => {
      cfg.controller.mode = 'pid';
      Object.assign(cfg.controller, pendingGains);
      cfg = TL.normalizeConfig(cfg);
      refreshControls(); persist(); run();
      toast('Applied Kp=' + fmt(pendingGains.Kp) + ' Ki=' + fmt(pendingGains.Ki) + ' Kd=' + fmt(pendingGains.Kd));
    });
  }

  function previewGains(gains) {
    const trial = clone(cfg);
    trial.controller.mode = 'pid';
    Object.assign(trial.controller, gains);
    return TL.simulate(trial);
  }

  function reactionCurveTuning(kind) {
    const fopdt = TL.estimateFOPDT(cfg);
    if (!fopdt) {
      showAutotune('Not applicable to this plant',
        'Reaction-curve rules need a self-regulating plant with a steady-state gain. ' +
        'An integrator never settles in open loop, so there is no curve to fit — use ' +
        '<strong>Optimise IAE</strong> or MPC instead.', null);
      return;
    }
    const tuned = kind === 'zn' ? TL.zieglerNichols(fopdt) : TL.imcTuning(fopdt);
    const gains = { Kp: tuned.Kp, Ki: tuned.Ki, Kd: tuned.Kd };
    const preview = previewGains(gains);
    showAutotune(tuned.method,
      'Fitted FOPDT model: K=' + fmt(fopdt.K) + ', T=' + fmt(fopdt.T) + ' s, L=' + fmt(fopdt.L) + ' s' +
      (tuned.lambda ? ', λ=' + fmt(tuned.lambda) + ' s' : '') + '.<br>' +
      '<span class="gains">Kp=' + fmt(gains.Kp, 3) + '  Ki=' + fmt(gains.Ki, 3) + '  Kd=' + fmt(gains.Kd, 3) + '</span><br>' +
      'Predicted: IAE ' + fmt(preview.metrics.iae, 3) + ' (now ' + fmt(result.metrics.iae, 3) + '), overshoot ' +
      fmt(preview.metrics.overshoot, 1) + '%, cost ' + fmt(preview.cost, 3) + ' (now ' + fmt(result.cost, 3) + ').' +
      (kind === 'zn' ? '<br>Z–N is famously aggressive — expect ringing; that is the lesson.' : ''),
      gains);
  }

  function optimise() {
    const btn = $('btn-opt');
    btn.disabled = true;
    btn.firstChild.textContent = 'Optimising… ';
    // Let the button repaint before the (fast but synchronous) search.
    setTimeout(() => {
      const opt = TL.optimizePID(cfg);
      btn.disabled = false;
      btn.firstChild.textContent = 'Optimise IAE ';
      const gains = opt.gains;
      const improvement = opt.startCost > 0
        ? Math.max(0, (1 - opt.cost / opt.startCost) * 100) : 0;
      showAutotune('IAE coordinate search',
        opt.evaluations + ' closed-loop simulations searched (Kp, Ki, Kd) in log space.<br>' +
        '<span class="gains">Kp=' + fmt(gains.Kp, 3) + '  Ki=' + fmt(gains.Ki, 3) + '  Kd=' + fmt(gains.Kd, 3) + '</span><br>' +
        'Cost ' + fmt(opt.startCost, 3) + ' → <strong>' + fmt(opt.cost, 3) + '</strong> (' +
        fmt(improvement, 0) + '% better), IAE ' + fmt(opt.metrics.iae, 3) + ', overshoot ' +
        fmt(opt.metrics.overshoot, 1) + '%. Objective includes overshoot, steady-state and saturation penalties, disturbance included.',
        gains);
    }, 30);
  }

  /* ---------------- export / import / share ---------------- */
  function download(filename, text, type) {
    const blob = new Blob([text], { type: type || 'text/plain' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 400);
  }

  function copyText(text, message) {
    const done = () => toast(message);
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(text).then(done, () => fallbackCopy(text, done));
    } else fallbackCopy(text, done);
  }
  function fallbackCopy(text, done) {
    const ta = document.createElement('textarea');
    ta.value = text; document.body.appendChild(ta);
    ta.select();
    try { document.execCommand('copy'); done(); }
    catch (e) { toast('Copy failed — your browser blocked it.'); }
    ta.remove();
  }

  /* ---------------- measured benchmark ---------------- */
  function renderBenchmark() {
    const body = $('benchmark-body');
    const rows = TL.benchmarkPresets();
    const cell = (row, key) => {
      const c = row.controllers[key];
      const win = row.winner === key;
      return '<td' + (win ? ' class="winner"' : '') + '>' + fmt(c.iae, 3) +
        '<br><span class="hint">overshoot ' + fmt(c.overshoot, 1) + '%</span></td>';
    };
    body.innerHTML = rows.map((row) =>
      '<tr><td>' + row.name + '</td>' +
      cell(row, 'pid') + cell(row, 'optimized') + cell(row, 'mpc') +
      '<td><span class="win-tag">' + row.controllers[row.winner].label + '</span></td>' +
      '<td class="winner">−' + fmt(row.improvementVsPidPercent, 0) + '% IAE</td></tr>'
    ).join('');
    return rows;
  }

  /* ---------------- one-click guided demo ---------------- */
  // Thermal chamber story arc: hand PID -> optimised PID -> MPC -> export.
  // Steps (configs, captions, metrics) come from sim.js buildDemoSteps(),
  // so what the banner claims is exactly what the simulator computes.
  let demo = null; // { steps, index, timer, paused }
  const DEMO_STEP_MS = 9000;

  function demoApply(index) {
    const step = demo.steps[index];
    demo.index = index;
    cfg = TL.normalizeConfig(clone(step.config));
    renderPresets('thermal');
    refreshControls(); persist(); run();
    // Overlay the previous controllers so each step is a visual comparison.
    if (index === 1) { /* hand PID already saved at step 0 */ }
    if (index === 2 && !savedRuns.some((r) => r.name.indexOf('Optimised') === 0)) {
      // Save optimised PID before MPC becomes the current (teal) curve.
      const keep = clone(cfg);
      cfg = TL.normalizeConfig(clone(demo.steps[1].config)); run();
      saveRun('Optimised PID (demo)');
      cfg = keep; refreshControls(); run();
    }
    if (index === 0 && !savedRuns.some((r) => r.name.indexOf('Hand-tuned') === 0)) {
      saveRun('Hand-tuned PID (demo)');
    }
    renderRuns(); renderChart(); renderLegend();

    $('demo-title').textContent = step.title;
    $('demo-caption').textContent = step.caption;
    const base = demo.steps[0].metrics.iae;
    const vs = index === 0 ? 'baseline to beat'
      : fmt(TL.improvementPercent(base, step.metrics.iae), 0) + '% lower IAE than hand-tuned PID';
    $('demo-metrics').textContent = 'IAE ' + fmt(step.metrics.iae, 3) +
      ' · overshoot ' + fmt(step.metrics.overshoot, 1) + '% · ' + vs +
      '  ·  ' + controllerSummary(cfg);
    const snippet = $('demo-snippet');
    snippet.hidden = !step.snippet;
    snippet.textContent = step.snippet || '';
    $('demo-progress').innerHTML = demo.steps.map((_, i) =>
      '<i class="' + (i <= index ? 'on' : '') + '"></i>').join('');
    $('demo-back').disabled = index === 0;
    $('demo-next').textContent = index === demo.steps.length - 1 ? 'Finish ✓' : 'Next →';
    $('demo-pause').textContent = demo.paused ? 'Resume auto-play' : 'Pause';
    demoSchedule();
  }

  function demoSchedule() {
    clearTimeout(demo.timer);
    if (demo.paused || demo.index >= demo.steps.length - 1) return;
    demo.timer = setTimeout(() => { if (demo) demoApply(demo.index + 1); }, DEMO_STEP_MS);
  }

  function startDemo() {
    const btn = $('btn-demo');
    btn.disabled = true;
    btn.textContent = 'Preparing demo…';
    // Let the button repaint before the optimiser search (~0.1 s).
    setTimeout(() => {
      savedRuns = []; runCounter = 0; renderRuns();
      demo = { steps: TL.buildDemoSteps(), index: 0, timer: null, paused: false };
      $('demo-banner').hidden = false;
      demoApply(0);
      $('demo-banner').scrollIntoView({ behavior: 'smooth', block: 'start' });
      btn.disabled = false;
      btn.textContent = '▶ Run the 60-second guided demo';
    }, 30);
  }

  function exitDemo(finished) {
    if (demo) clearTimeout(demo.timer);
    demo = null;
    $('demo-banner').hidden = true;
    toast(finished
      ? 'Demo complete — the curves stay overlaid below. Now break something: drag Kp, shrink umax, inject a bigger disturbance.'
      : 'Demo exited. Your current tuning is untouched in the panels.');
  }

  /* ---------------- wiring ---------------- */
  function init() {
    renderPresets(null);
    refreshControls();
    run();
    renderRuns();
    // Benchmark after first paint (12 sims + 4 optimiser searches, ~0.4 s).
    setTimeout(renderBenchmark, 60);
    $('btn-benchmark').addEventListener('click', () => {
      $('benchmark-body').innerHTML =
        '<tr><td colspan="6" class="hint">Re-running…</td></tr>';
      setTimeout(() => { renderBenchmark(); toast('Benchmark re-measured live from the simulator.'); }, 30);
    });
    $('btn-demo').addEventListener('click', startDemo);
    $('demo-next').addEventListener('click', () => {
      if (!demo) return;
      if (demo.index >= demo.steps.length - 1) exitDemo(true);
      else demoApply(demo.index + 1);
    });
    $('demo-back').addEventListener('click', () => {
      if (demo && demo.index > 0) demoApply(demo.index - 1);
    });
    $('demo-pause').addEventListener('click', () => {
      if (!demo) return;
      demo.paused = !demo.paused;
      $('demo-pause').textContent = demo.paused ? 'Resume auto-play' : 'Pause';
      demoSchedule();
    });
    $('demo-exit').addEventListener('click', () => exitDemo(false));

    $('plant-type').addEventListener('change', (e) => {
      cfg.plant.type = e.target.value;
      buildParams($('plant-params'), PLANT_PARAMS[cfg.plant.type]);
      onConfigChanged();
    });
    $('mode-pid').addEventListener('click', () => {
      cfg.controller.mode = 'pid'; updateModeUI(); onConfigChanged();
    });
    $('mode-mpc').addEventListener('click', () => {
      cfg.controller.mode = 'mpc'; updateModeUI(); onConfigChanged();
      toast('MPC on: planning ' + cfg.controller.mpc.horizon + ' steps ahead, dead time and constraints included.');
    });
    $('dist-enabled').addEventListener('change', (e) => {
      cfg.disturbance.enabled = e.target.checked; onConfigChanged();
    });
    $('dist-kind').addEventListener('change', (e) => {
      cfg.disturbance.kind = e.target.value; onConfigChanged();
    });
    $('show-u').addEventListener('change', () => { renderChart(); renderLegend(); });
    $('show-saved').addEventListener('change', () => { renderChart(); renderLegend(); });
    $('btn-save-run').addEventListener('click', saveRun);
    $('btn-clear-runs').addEventListener('click', () => {
      savedRuns = []; renderRuns(); renderChart(); renderLegend();
    });
    $('runs-body').addEventListener('click', (e) => {
      const btn = e.target.closest('button[data-act]');
      if (!btn) return;
      const id = Number(btn.dataset.id);
      const runObj = savedRuns.find((r) => r.id === id);
      if (!runObj) return;
      if (btn.dataset.act === 'delete') savedRuns = savedRuns.filter((r) => r.id !== id);
      if (btn.dataset.act === 'toggle') runObj.visible = !runObj.visible;
      if (btn.dataset.act === 'load') {
        cfg = TL.normalizeConfig(clone(runObj.config));
        refreshControls(); persist(); run();
        toast('Loaded ' + runObj.name);
      }
      renderRuns(); renderChart(); renderLegend();
    });

    $('btn-zn').addEventListener('click', () => reactionCurveTuning('zn'));
    $('btn-imc').addEventListener('click', () => reactionCurveTuning('imc'));
    $('btn-opt').addEventListener('click', optimise);

    $('btn-export-json').addEventListener('click', () =>
      download('tuneloop-parameters.json', TL.configToJSON(cfg), 'application/json'));
    $('btn-export-csv').addEventListener('click', () =>
      download('tuneloop-curves.csv', TL.toCSV(result), 'text/csv'));
    $('import-file').addEventListener('change', (e) => {
      const file = e.target.files[0];
      if (!file) return;
      file.text().then((text) => {
        cfg = TL.configFromJSON(text);
        refreshControls(); persist(); run();
        toast('Imported configuration from ' + file.name);
      }).catch((err) => toast('Import failed: ' + err.message));
      e.target.value = '';
    });
    $('btn-copy-gains').addEventListener('click', () => {
      copyText(TL.arduinoSnippet(cfg), 'Gains copied as a C / Arduino snippet.');
    });
    $('btn-share').addEventListener('click', () => {
      const encoded = btoa(unescape(encodeURIComponent(JSON.stringify(cfg))))
        .replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
      const url = location.href.split('#')[0] + '#' + encoded;
      history.replaceState(null, '', '#' + encoded);
      copyText(url, 'Share link copied — the whole experiment is encoded in the URL.');
    });
    $('btn-reset').addEventListener('click', () => {
      cfg = TL.normalizeConfig(clone(TL.PRESETS[0].config));
      savedRuns = []; runCounter = 0;
      history.replaceState(null, '', location.pathname);
      renderPresets(TL.PRESETS[0].id);
      refreshControls(); persist(); run(); renderRuns();
      toast('Reset to the robotic-arm preset.');
    });

    const canvas = $('chart');
    canvas.addEventListener('mousemove', chartHover);
    canvas.addEventListener('mouseleave', clearHover);
    canvas.addEventListener('touchmove', (e) => {
      if (e.touches[0]) chartHover(e.touches[0]);
    }, { passive: true });
    window.addEventListener('resize', renderChart);
    document.addEventListener('keydown', (e) => {
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 's') {
        e.preventDefault(); saveRun();
      }
    });
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else init();
})();
