'use strict';
/* TuneLoop core tests. Run:  node --test tests/
 * No dependencies: node:test + node:assert only. */
const test = require('node:test');
const assert = require('node:assert/strict');
const TL = require('./sim.js');

const clone = (o) => JSON.parse(JSON.stringify(o));
const approx = (actual, expected, tol, msg) =>
  assert.ok(Math.abs(actual - expected) <= tol,
    `${msg || 'approx'}: expected ${expected} ± ${tol}, got ${actual}`);

function cfg(overrides) {
  const base = TL.defaultConfig();
  base.disturbance.enabled = false;
  return TL.normalizeConfig(Object.assign(base, overrides || {}));
}

/* ---------------- plant models (open loop, analytic checks) ---------------- */

test('first-order plant: open-loop step matches K(1-exp(-t/tau))', () => {
  const c = cfg({ plant: { type: 'first', K: 2, tau: 0.5 }, duration: 5 });
  const r = TL.simulate(c, { openLoopU: 1 });
  const at = (time) => r.y[Math.round(time / c.dt)];
  approx(at(0.5), 2 * (1 - Math.exp(-1)), 0.01, 'y(tau)');
  approx(at(2.5), 2 * (1 - Math.exp(-5)), 0.01, 'y(5 tau)');
  approx(r.metrics.finalValue, 2, 0.01, 'steady-state gain');
});

test('second-order plant: under-damped step overshoots by the textbook amount', () => {
  const zeta = 0.3;
  const c = cfg({ plant: { type: 'second', K: 1, wn: 2, zeta }, duration: 12 });
  const r = TL.simulate(c, { openLoopU: 1 });
  const expectedOvershoot = Math.exp(-Math.PI * zeta / Math.sqrt(1 - zeta * zeta)) * 100;
  approx(r.metrics.overshoot, expectedOvershoot, 1.5, 'overshoot %');
  approx(r.metrics.finalValue, 1, 0.02, 'final value');
  const expectedPeakTime = Math.PI / (2 * Math.sqrt(1 - zeta * zeta));
  approx(r.metrics.peakTime, expectedPeakTime, 0.05, 'peak time');
});

test('integrator plant: output keeps ramping (no steady-state gain)', () => {
  const c = cfg({ plant: { type: 'integrator', K: 1, tau: 0.2 }, duration: 4 });
  const r = TL.simulate(c, { openLoopU: 1 });
  // After the lag settles, slope -> K*u = 1/s, so y(4)-y(3) ~= 1.
  approx(r.y[400] - r.y[300], 1, 0.05, 'ramp slope');
  assert.equal(TL.estimateFOPDT(c), null, 'FOPDT fit must refuse integrators');
});

test('dead-time plant: output is exactly zero until the delay elapses', () => {
  const c = cfg({ plant: { type: 'deadtime', K: 1.5, tau: 1, delay: 1.2 }, duration: 8 });
  const r = TL.simulate(c, { openLoopU: 1 });
  assert.equal(r.y[Math.round(1.1 / c.dt)], 0);
  assert.ok(r.y[Math.round(1.6 / c.dt)] > 0.05, 'responds after L');
  approx(r.metrics.finalValue, 1.5, 0.03, 'steady-state gain');
});

/* ---------------- PID closed loop ---------------- */

test('PID tracks a step on every preset plant', () => {
  for (const preset of TL.PRESETS) {
    const c = clone(preset.config);
    c.disturbance.enabled = false;
    const r = TL.simulate(c);
    assert.equal(r.diverged, false, preset.id + ' diverged');
    approx(r.metrics.finalValue, 1, 0.05, preset.id + ' final value');
    assert.ok(r.metrics.riseTime !== null && r.metrics.riseTime > 0, preset.id + ' rise time');
  }
});

test('integral action removes steady-state error; P-only does not', () => {
  const base = cfg({ plant: { type: 'first', K: 1, tau: 1 }, duration: 15 });
  const pOnly = clone(base); pOnly.controller = { ...pOnly.controller, Kp: 2, Ki: 0, Kd: 0 };
  const pi = clone(base); pi.controller = { ...pi.controller, Kp: 2, Ki: 1.5, Kd: 0 };
  // P-only: y_ss = Kp*K/(1+Kp*K) = 2/3.
  approx(TL.simulate(pOnly).metrics.finalValue, 2 / 3, 0.02, 'P-only offset');
  approx(TL.simulate(pi).metrics.steadyStateError, 0, 0.01, 'PI removes offset');
});

test('output saturation is respected and anti-windup prevents blow-up', () => {
  const c = cfg({
    plant: { type: 'first', K: 1, tau: 1.5 }, duration: 20, setpoint: 1,
    controller: { mode: 'pid', Kp: 8, Ki: 4, Kd: 0, N: 10, umin: -1.2, umax: 1.2 }
  });
  const r = TL.simulate(c);
  assert.ok(Math.max(...r.u) <= 1.2 + 1e-9, 'u never exceeds umax');
  assert.ok(Math.min(...r.u) >= -1.2 - 1e-9, 'u never below umin');
  assert.ok(r.saturatedFraction > 0, 'actuator does saturate in this scenario');
  // With naive integration this loop overshoots massively; conditional
  // integration keeps it tame and it still settles on target.
  assert.ok(r.metrics.overshoot < 25, 'overshoot contained, got ' + r.metrics.overshoot);
  approx(r.metrics.finalValue, 1, 0.03, 'settles after saturation');
});

test('derivative on measurement: no setpoint kick in u(0)', () => {
  const c = cfg({
    plant: { type: 'second', K: 1, wn: 2, zeta: 0.4 }, duration: 6,
    controller: { mode: 'pid', Kp: 1, Ki: 0, Kd: 5, N: 20, umin: -50, umax: 50 }
  });
  const r = TL.simulate(c);
  // u(0) should be ~Kp*e = 1, not Kp*e + Kd*(step/dt).
  approx(r.u[0], 1, 0.2, 'no derivative kick');
});

test('input disturbance is rejected and the loop recovers', () => {
  const c = clone(TL.PRESETS[0].config); // arm, disturbance -0.35 at t=6
  const r = TL.simulate(c);
  const dip = Math.min(...r.y.slice(Math.round(6 / c.dt || 0.01)));
  assert.ok(dip < 0.95, 'disturbance visibly dips the output, dip=' + dip);
  approx(r.metrics.finalValue, 1, 0.06, 'recovers toward setpoint');
});

test('simulation is deterministic', () => {
  const a = TL.simulate(TL.PRESETS[3].config);
  const b = TL.simulate(TL.PRESETS[3].config);
  assert.deepEqual(a.y, b.y);
  assert.deepEqual(a.u, b.u);
});

/* ---------------- metrics ---------------- */

test('metrics on a synthetic trace are exact', () => {
  // y ramps 0->1 in 1 s, overshoots to 1.2 at t=1.5, then sits at 1.
  const t = [], y = [], u = [];
  for (let i = 0; i <= 400; i++) {
    const time = i * 0.01; t.push(time); u.push(0.5);
    if (time < 1) y.push(time);
    else if (time < 1.5) y.push(1 + 0.4 * (time - 1));
    else if (time < 2) y.push(1.2 - 0.4 * (time - 1.5));
    else y.push(1);
  }
  const m = TL.computeMetrics(t, y, u, 1);
  approx(m.riseTime, 0.8, 0.02, 'rise 10-90%');
  approx(m.overshoot, 20, 0.5, 'overshoot');
  approx(m.peakTime, 1.5, 0.02, 'peak time');
  approx(m.steadyStateError, 0, 1e-9, 'SSE');
  assert.ok(m.settlingTime > 1.9 && m.settlingTime <= 2.0, 'settling ~2 s, got ' + m.settlingTime);
  // IAE: triangle 0.5 (ramp) + two small triangles above 1: 0.5*0.5*0.2*2 = 0.1
  approx(m.iae, 0.6, 0.01, 'IAE');
  approx(m.rmsU, 0.5, 1e-9, 'RMS u');
});

/* ---------------- auto-tuning ---------------- */

test('FOPDT fit recovers K, T, L of a dead-time plant', () => {
  const c = cfg({ plant: { type: 'deadtime', K: 1.8, tau: 3.2, delay: 1.2 } });
  const fit = TL.estimateFOPDT(c);
  approx(fit.K, 1.8, 0.02, 'K');
  approx(fit.T, 3.2, 0.1, 'T');
  approx(fit.L, 1.2, 0.1, 'L');
});

test('Ziegler-Nichols and IMC return finite, stabilising gains', () => {
  const c = clone(TL.PRESETS[3].config); // thermal / dead time
  const fit = TL.estimateFOPDT(c);
  for (const tuned of [TL.zieglerNichols(fit), TL.imcTuning(fit)]) {
    assert.ok(tuned.Kp > 0 && tuned.Ki > 0 && tuned.Kd >= 0, tuned.method + ' gains positive');
    const trial = clone(c);
    Object.assign(trial.controller, { Kp: tuned.Kp, Ki: tuned.Ki, Kd: tuned.Kd });
    const r = TL.simulate(trial);
    assert.equal(r.diverged, false, tuned.method + ' stable');
    approx(r.metrics.finalValue, 1, 0.08, tuned.method + ' tracks');
  }
});

test('IAE optimiser strictly improves the tuning cost', () => {
  for (const preset of TL.PRESETS) {
    const opt = TL.optimizePID(preset.config);
    assert.ok(opt.cost < opt.startCost,
      `${preset.id}: cost ${opt.startCost.toFixed(3)} -> ${opt.cost.toFixed(3)}`);
    assert.ok(opt.evaluations > 20, 'search actually searched');
    assert.ok(opt.gains.Kp > 0 && opt.gains.Ki > 0 && opt.gains.Kd > 0);
  }
});

/* ---------------- MPC ---------------- */

test('MPC tracks on all preset plants and respects input limits', () => {
  for (const preset of TL.PRESETS) {
    const c = clone(preset.config);
    c.controller.mode = 'mpc';
    const r = TL.simulate(c);
    assert.equal(r.diverged, false, preset.id + ' MPC diverged');
    approx(r.metrics.finalValue, 1, 0.06, preset.id + ' MPC final value');
    assert.ok(Math.max(...r.u) <= c.controller.umax + 1e-9, preset.id + ' MPC umax');
    assert.ok(Math.min(...r.u) >= c.controller.umin - 1e-9, preset.id + ' MPC umin');
  }
});

test('MPC beats the default PID on the dead-time (thermal) plant', () => {
  const pidCfg = clone(TL.PRESETS[3].config);
  const mpcCfg = clone(pidCfg); mpcCfg.controller.mode = 'mpc';
  const pid = TL.simulate(pidCfg), mpc = TL.simulate(mpcCfg);
  assert.ok(mpc.metrics.iae < pid.metrics.iae,
    `MPC IAE ${mpc.metrics.iae.toFixed(3)} should beat PID IAE ${pid.metrics.iae.toFixed(3)}`);
});

test('MPC is offset-free under an output disturbance', () => {
  const c = clone(TL.PRESETS[1].config); // motor
  c.controller.mode = 'mpc';
  c.disturbance = { enabled: true, time: 3, magnitude: 0.25, kind: 'output' };
  c.duration = 8;
  const r = TL.simulate(c);
  approx(r.metrics.finalValue, 1, 0.04, 'disturbance estimate removes offset');
});

test('discretised MPC model matches the RK4 plant over one period', () => {
  const plant = { type: 'deadtime', K: 1.8, tau: 3.2, wn: 2, zeta: 0.4, delay: 1.2 };
  const model = TL.discretizeAugmented(plant, 0.1);
  assert.equal(model.dim, 1 + 12, 'state + 12 delay-register entries');
  // Feed u=1 for 5 s through the augmented discrete model; compare with the
  // continuous simulation sampled at the same instants.
  let x = new Array(model.dim).fill(0);
  const discrete = [0];
  for (let k = 0; k < 50; k++) {
    const next = TL._internals.matVec(model.Ad, x).map((v, i) => v + model.Bd[i] * 1);
    x = next; discrete.push(x[0]);
  }
  const c = cfg({ plant, duration: 5 });
  const r = TL.simulate(c, { openLoopU: 1 });
  for (let k = 0; k <= 50; k += 5) {
    approx(discrete[k], r.y[Math.round(k * 0.1 / c.dt)], 0.01, 'discrete vs continuous @' + k);
  }
});

/* ---------------- export / import ---------------- */

test('CSV export has a header and one row per sample', () => {
  const r = TL.simulate(TL.PRESETS[0].config);
  const csv = TL.toCSV(r);
  const lines = csv.trim().split('\n');
  assert.equal(lines[0], 'time_s,setpoint,output,control');
  assert.equal(lines.length, r.t.length + 1);
  assert.equal(lines[1].split(',').length, 4);
});

test('parameter JSON round-trips exactly', () => {
  const original = TL.normalizeConfig(TL.PRESETS[2].config);
  const restored = TL.configFromJSON(TL.configToJSON(original));
  assert.deepEqual(restored, original);
  assert.throws(() => TL.configFromJSON('{"hello":1}'), /Not a TuneLoop/);
  assert.throws(() => TL.configFromJSON('not json'));
});

test('normalizeConfig clamps nonsense instead of crashing', () => {
  const c = TL.normalizeConfig({
    plant: { type: 'bogus', K: NaN, tau: -5 },
    controller: { mode: 'weird', Kp: 1e9, umin: 5, umax: -5 },
    duration: 1e9, dt: 0
  });
  assert.equal(c.plant.type, 'second');
  assert.ok(c.plant.tau >= 0.05);
  assert.equal(c.controller.mode, 'pid');
  assert.ok(c.controller.umin <= c.controller.umax);
  const r = TL.simulate(c);
  assert.ok(r.y.every(Number.isFinite));
});

/* ---------------- benchmark / guided demo / snippets ---------------- */

test('benchmark: every preset, three controllers, honest winner', () => {
  const rows = TL.benchmarkPresets();
  assert.equal(rows.length, TL.PRESETS.length);
  for (const row of rows) {
    for (const key of ['pid', 'optimized', 'mpc']) {
      assert.ok(Number.isFinite(row.controllers[key].iae), row.id + ' ' + key + ' IAE finite');
      assert.ok(row.controllers[key].iae > 0);
    }
    const iaes = ['pid', 'optimized', 'mpc'].map((k) => row.controllers[k].iae);
    assert.equal(row.controllers[row.winner].iae, Math.min(...iaes), row.id + ' winner is min IAE');
    assert.ok(row.improvementVsPidPercent >= 0, row.id + ' winner no worse than hand PID');
    assert.ok(row.controllers.optimized.evaluations > 20, row.id + ' optimiser searched');
  }
  const thermal = rows.find((r) => r.id === 'thermal');
  assert.equal(thermal.winner, 'mpc', 'dead time is where MPC wins');
  const altitude = rows.find((r) => r.id === 'altitude');
  assert.equal(altitude.winner, 'optimized', 'easy plant: optimised PID wins');
});

test('benchmark summary: headline percentages match the raw numbers', () => {
  const rows = TL.benchmarkPresets();
  const s = TL.benchmarkSummary(rows);
  // Quoted in the hero, README and demo video — guard them.
  assert.ok(s.thermalMpcVsPidPercent > 30 && s.thermalMpcVsPidPercent < 45,
    'thermal MPC vs PID ~37%, got ' + s.thermalMpcVsPidPercent);
  assert.ok(s.bestOptimised.percent > 70, 'best auto-tune gain >70%, got ' + s.bestOptimised.percent);
  assert.deepEqual(s.mpcWins, ['thermal']);
  assert.equal(s.optimizedWins.length, 3);
  approx(s.thermalPidIae, 3.391, 0.01, 'thermal PID IAE');
  approx(s.thermalMpcIae, 2.123, 0.01, 'thermal MPC IAE');
});

test('guided demo steps: IAE strictly improves hand PID -> optimised -> MPC', () => {
  const steps = TL.buildDemoSteps();
  assert.equal(steps.length, 4);
  for (const s of steps) {
    assert.ok(s.title.length > 5 && s.caption.length > 40, s.id + ' has title + caption');
    assert.equal(s.config.plant.type, 'deadtime', s.id + ' stays on the thermal plant');
    assert.ok(Number.isFinite(s.metrics.iae));
  }
  assert.equal(steps[0].config.controller.mode, 'pid');
  assert.equal(steps[1].config.controller.mode, 'pid');
  assert.equal(steps[2].config.controller.mode, 'mpc');
  assert.ok(steps[1].metrics.iae < steps[0].metrics.iae, 'auto-tune beats hand tuning');
  assert.ok(steps[2].metrics.iae < steps[1].metrics.iae, 'MPC beats optimised PID on dead time');
  assert.match(steps[3].snippet, /const float KP = /);
  // Step configs are directly simulatable and reproduce the advertised IAE.
  approx(TL.simulate(steps[2].config).metrics.iae, steps[2].metrics.iae, 1e-9, 'demo MPC IAE honest');
});

test('improvementPercent handles edges', () => {
  approx(TL.improvementPercent(2, 1), 50, 1e-9);
  approx(TL.improvementPercent(1, 1.5), -50, 1e-9, 'worse is negative');
  assert.equal(TL.improvementPercent(0, 1), 0);
  assert.equal(TL.improvementPercent(NaN, 1), 0);
  assert.equal(TL.improvementPercent(1, Infinity), 0);
});

test('arduino snippet: PID gains and MPC spec', () => {
  const pid = TL.arduinoSnippet(TL.PRESETS[3].config);
  assert.match(pid, /KP = 0\.9000f/);
  assert.match(pid, /KI = 0\.2800f/);
  assert.match(pid, /U_MIN = -4\.00f, U_MAX = 4\.00f/);
  const mpcCfg = clone(TL.PRESETS[3].config);
  mpcCfg.controller.mode = 'mpc';
  const mpc = TL.arduinoSnippet(mpcCfg);
  assert.match(mpc, /TuneLoop MPC: horizon=28/);
  assert.match(mpc, /u in \[-4, 4\]/);
});
