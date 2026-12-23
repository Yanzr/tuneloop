/*
 * TuneLoop simulation core.
 * Pure, dependency-free JavaScript: the exact same file runs in the browser
 * (as window.TuneLoop) and under Node for the automated test suite.
 *
 * Plant models (continuous time, integrated with RK4 under a zero-order hold):
 *   first      G(s) = K / (tau*s + 1)
 *   second     G(s) = K*wn^2 / (s^2 + 2*zeta*wn*s + wn^2)
 *   integrator G(s) = K / (s*(tau*s + 1))        (e.g. altitude / position)
 *   deadtime   G(s) = K*exp(-L*s) / (tau*s + 1)  (e.g. thermal / process)
 *
 * Controllers:
 *   PID  - derivative on measurement, first-order derivative filter,
 *          conditional-integration anti-windup, output saturation.
 *   MPC  - offset-free receding-horizon control. The prediction model is the
 *          plant itself, discretised exactly (RK4 on basis vectors) and
 *          augmented with a shift register for dead time. The QP
 *          min ||y-sp||^2_Q + ||du||^2_dR + ||u||^2_R  s.t. umin<=u<=umax
 *          is solved analytically when unconstrained and by projected
 *          gradient otherwise. An input-disturbance observer (estimated
 *          load included in both the model and the prediction) gives
 *          offset-free tracking, including integrating plants.
 */
(function (root, factory) {
  const api = factory();
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  root.TuneLoop = api;
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  const isNum = (v) => typeof v === 'number' && Number.isFinite(v);
  const num = (v, fallback) => (isNum(v) ? v : fallback);

  const PLANT_TYPES = ['first', 'second', 'integrator', 'deadtime'];

  function defaultConfig() {
    return {
      plant: { type: 'second', K: 1.0, tau: 1.2, wn: 2.2, zeta: 0.35, delay: 0.6 },
      controller: {
        mode: 'pid', Kp: 2.4, Ki: 1.1, Kd: 0.45, N: 12,
        umin: -6, umax: 6,
        mpc: { horizon: 28, controlHorizon: 7, Q: 1.0, R: 0.002, dR: 0.08, dt: 0.1 }
      },
      setpoint: 1.0,
      duration: 10,
      dt: 0.01,
      disturbance: { enabled: true, time: 6, magnitude: -0.35, kind: 'input' }
    };
  }

  /** Merge user input over defaults and clamp everything to sane ranges. */
  function normalizeConfig(input) {
    const d = defaultConfig();
    const c = input || {};
    const p = c.plant || {};
    const ctl = c.controller || {};
    const m = ctl.mpc || {};
    const dist = c.disturbance || {};
    const cfg = {
      plant: {
        type: PLANT_TYPES.includes(p.type) ? p.type : d.plant.type,
        K: clamp(num(p.K, d.plant.K), -10, 10) || 0.01,
        tau: clamp(num(p.tau, d.plant.tau), 0.05, 20),
        wn: clamp(num(p.wn, d.plant.wn), 0.1, 30),
        zeta: clamp(num(p.zeta, d.plant.zeta), 0.01, 3),
        delay: clamp(num(p.delay, d.plant.delay), 0, 5)
      },
      controller: {
        mode: ctl.mode === 'mpc' ? 'mpc' : 'pid',
        Kp: clamp(num(ctl.Kp, d.controller.Kp), 0, 100),
        Ki: clamp(num(ctl.Ki, d.controller.Ki), 0, 100),
        Kd: clamp(num(ctl.Kd, d.controller.Kd), 0, 50),
        N: clamp(num(ctl.N, d.controller.N), 0.5, 200),
        umin: num(ctl.umin, d.controller.umin),
        umax: num(ctl.umax, d.controller.umax),
        mpc: {
          horizon: Math.round(clamp(num(m.horizon, d.controller.mpc.horizon), 5, 80)),
          controlHorizon: Math.round(clamp(num(m.controlHorizon, d.controller.mpc.controlHorizon), 1, 20)),
          Q: clamp(num(m.Q, d.controller.mpc.Q), 0.001, 100),
          R: clamp(num(m.R, d.controller.mpc.R), 0, 10),
          dR: clamp(num(m.dR, d.controller.mpc.dR), 0, 100),
          dt: clamp(num(m.dt, d.controller.mpc.dt), 0.02, 1)
        }
      },
      setpoint: clamp(num(c.setpoint, d.setpoint), -20, 20),
      duration: clamp(num(c.duration, d.duration), 1, 120),
      dt: clamp(num(c.dt, d.dt), 0.001, 0.1),
      disturbance: {
        enabled: Boolean(dist.enabled),
        time: clamp(num(dist.time, d.disturbance.time), 0, 120),
        magnitude: clamp(num(dist.magnitude, d.disturbance.magnitude), -20, 20),
        kind: dist.kind === 'output' ? 'output' : 'input'
      }
    };
    if (cfg.controller.umin > cfg.controller.umax) {
      const t = cfg.controller.umin;
      cfg.controller.umin = cfg.controller.umax;
      cfg.controller.umax = t;
    }
    cfg.controller.mpc.controlHorizon = Math.min(
      cfg.controller.mpc.controlHorizon, cfg.controller.mpc.horizon);
    if (cfg.plant.type !== 'deadtime') cfg.plant.delay = cfg.plant.delay; // kept for switching back
    return cfg;
  }

  function effectiveDelay(plant) {
    return plant.type === 'deadtime' ? plant.delay : 0;
  }

  function stateDim(plant) {
    return plant.type === 'first' || plant.type === 'deadtime' ? 1 : 2;
  }

  /** Continuous-time derivative. state -> {dx, y}. Input u is held constant. */
  function plantDerivative(plant, x, u) {
    switch (plant.type) {
      case 'first':
      case 'deadtime':
        return { dx: [(-x[0] + plant.K * u) / plant.tau], y: x[0] };
      case 'second': {
        const wn2 = plant.wn * plant.wn;
        return {
          dx: [x[1], -wn2 * x[0] - 2 * plant.zeta * plant.wn * x[1] + plant.K * wn2 * u],
          y: x[0]
        };
      }
      case 'integrator':
        // y' = v ; v' = (-v + K u)/tau   =>   K / (s (tau s + 1))
        return { dx: [x[1], (-x[1] + plant.K * u) / plant.tau], y: x[0] };
      default:
        throw new Error('unknown plant type: ' + plant.type);
    }
  }

  function rk4Step(plant, x, u, dt) {
    const add = (a, b, s) => a.map((v, i) => v + s * b[i]);
    const k1 = plantDerivative(plant, x, u).dx;
    const k2 = plantDerivative(plant, add(x, k1, dt / 2), u).dx;
    const k3 = plantDerivative(plant, add(x, k2, dt / 2), u).dx;
    const k4 = plantDerivative(plant, add(x, k3, dt), u).dx;
    return x.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  }

  /* ---------------- small dense linear algebra (MPC) ---------------- */

  function matVec(A, x) {
    return A.map((row) => row.reduce((s, a, j) => s + a * x[j], 0));
  }
  function transpose(A) {
    return A[0].map((_, j) => A.map((row) => row[j]));
  }
  function matMul(A, B) {
    const Bt = transpose(B);
    return A.map((row) => Bt.map((col) => row.reduce((s, a, k) => s + a * col[k], 0)));
  }
  function solveLinear(Ain, bin) {
    const n = bin.length;
    const A = Ain.map((row, i) => row.concat(bin[i]));
    for (let col = 0; col < n; col++) {
      let pivot = col;
      for (let r = col + 1; r < n; r++) {
        if (Math.abs(A[r][col]) > Math.abs(A[pivot][col])) pivot = r;
      }
      if (Math.abs(A[pivot][col]) < 1e-12) continue;
      [A[col], A[pivot]] = [A[pivot], A[col]];
      for (let r = 0; r < n; r++) {
        if (r === col) continue;
        const f = A[r][col] / A[col][col];
        for (let k = col; k <= n; k++) A[r][k] -= f * A[col][k];
      }
    }
    return A.map((row, i) => (Math.abs(row[i]) < 1e-12 ? 0 : row[n] / row[i]));
  }

  /**
   * Discretise the plant over dtMpc and augment with a dead-time shift
   * register. Returns {Ad, Bd, Cd, dim} for the augmented state
   * [x_base, u(k-1), u(k-2), ..., u(k-d)].
   */
  function discretizeAugmented(plant, dtMpc) {
    const n = stateDim(plant);
    const dSteps = Math.min(40, Math.round(effectiveDelay(plant) / dtMpc));
    // Base Ad / Bd by integrating basis vectors (exact for LTI + ZOH up to RK4 error).
    const AdBase = [];
    for (let j = 0; j < n; j++) {
      const e = new Array(n).fill(0); e[j] = 1;
      const col = rk4Step(plant, e, 0, dtMpc);
      for (let i = 0; i < n; i++) {
        AdBase[i] = AdBase[i] || new Array(n).fill(0);
        AdBase[i][j] = col[i];
      }
    }
    const BdBase = rk4Step(plant, new Array(n).fill(0), 1, dtMpc);
    const dim = n + dSteps;
    const Ad = Array.from({ length: dim }, () => new Array(dim).fill(0));
    const Bd = new Array(dim).fill(0);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) Ad[i][j] = AdBase[i][j];
      if (dSteps === 0) Bd[i] = BdBase[i];
      else Ad[i][n + dSteps - 1] = BdBase[i]; // oldest buffered input drives plant
    }
    if (dSteps > 0) {
      Bd[n] = 1; // current u enters the register
      for (let i = 1; i < dSteps; i++) Ad[n + i][n + i - 1] = 1;
    }
    const Cd = new Array(dim).fill(0); Cd[0] = 1;
    return { Ad, Bd, Cd, dim, dSteps, n };
  }

  function buildMpc(cfg) {
    const m = cfg.controller.mpc;
    const model = discretizeAugmented(cfg.plant, m.dt);
    const N = m.horizon, M = m.controlHorizon;
    // Powers of Ad and the prediction matrices:
    //   Y = F * x_aug + Phi * U ,  U = [u(k) ... u(k+M-1)], u held after M.
    const powers = [null]; // powers[i] = Ad^i, i>=1
    let cur = model.Ad;
    powers[1] = cur;
    for (let i = 2; i <= N; i++) { cur = matMul(model.Ad, cur); powers[i] = cur; }
    const F = [];
    const Phi = [];
    for (let i = 1; i <= N; i++) {
      F.push(matVec([model.Cd], powers[i])[0] !== undefined
        ? powers[i][0].slice() : []); // Cd picks first state row
      const row = new Array(M).fill(0);
      for (let j = 0; j < M; j++) {
        // contribution of u(k+j) to y(k+i): Cd * Ad^(i-1-j) * Bd  (j < i)
        // plus, for the held tail (j = M-1), every later move equals u(k+M-1).
        const terms = j === M - 1 ? range(j, i - 1) : (j < i ? [j] : []);
        let s = 0;
        for (const jj of terms) {
          const p = i - 1 - jj;
          const vec = p === 0 ? model.Bd : matVec(powers[p], model.Bd);
          s += vec[0];
        }
        row[j] = s;
      }
      Phi.push(row);
    }
    // Hessian H = Phi' Q Phi + dR * D'D + R I, D = first-difference matrix.
    const PhiT = transpose(Phi);
    let H = matMul(PhiT, Phi).map((row) => row.map((v) => v * m.Q));
    for (let i = 0; i < M; i++) {
      H[i][i] += m.R + m.dR * (i === M - 1 ? 1 : 2);
      if (i > 0) { H[i][i - 1] -= m.dR; H[i - 1][i] -= m.dR; }
    }
    // Lipschitz constant bound for projected gradient.
    let fro = 0;
    H.forEach((row) => row.forEach((v) => { fro += v * v; }));
    const lipschitz = Math.sqrt(fro) || 1;
    // Response to a constant input disturbance d held over the horizon:
    // distResponse[i] = Cd * sum_{j=0}^{i} Ad^j * Bd  (dead time included,
    // so the first entries are zero for dead-time plants).
    const distResponse = [];
    let acc = new Array(model.dim).fill(0);
    for (let i = 1; i <= N; i++) {
      const term = i === 1 ? model.Bd : matVec(powers[i - 1], model.Bd);
      acc = acc.map((v, j) => v + term[j]);
      distResponse.push(acc[0]);
    }
    return { model, F, Phi, PhiT, H, lipschitz, N, M, distResponse, dHat: 0 };
  }

  function range(a, b) {
    const out = [];
    for (let i = a; i <= b; i++) out.push(i);
    return out;
  }

  function mpcMove(mpc, cfg, xAug, yMeasured, uPrev) {
    const m = cfg.controller.mpc;
    const { umin, umax } = cfg.controller;
    // Offset-free disturbance observer: estimate a constant *input*
    // disturbance dHat from the innovation, evolve the internal model with
    // (u + dHat), and include dHat's future effect in the prediction.
    // A pure output-offset estimate settles below setpoint on integrating
    // plants under load disturbances; the input-disturbance model does not.
    const innovation = yMeasured - xAug[0];
    mpc.dHat = clamp(mpc.dHat + 0.4 * innovation, -5, 5);
    xAug[0] += 0.25 * innovation;
    if (mpc.model.n > 1) xAug[1] += 0.5 * innovation;
    const offset = yMeasured - xAug[0];
    const free = mpc.F.map((row, i) =>
      row.reduce((s, a, j) => s + a * xAug[j], 0) + mpc.distResponse[i] * mpc.dHat + offset);
    const resid = free.map((v) => v - cfg.setpoint);
    // gradient constant term g0 = Phi' Q resid - dR * e1 * uPrev
    const g0 = matVec(mpc.PhiT, resid).map((v) => v * m.Q);
    g0[0] -= m.dR * uPrev;
    const negG0 = g0.map((v) => -v);
    let U = solveLinear(mpc.H, negG0);
    const feasible = U.every((u) => u >= umin - 1e-9 && u <= umax + 1e-9);
    if (!feasible) {
      U = U.map((u) => clamp(u, umin, umax));
      const step = 1 / mpc.lipschitz;
      for (let iter = 0; iter < 300; iter++) {
        const grad = matVec(mpc.H, U).map((v, i) => v + g0[i]);
        let maxDelta = 0;
        U = U.map((u, i) => {
          const next = clamp(u - step * grad[i], umin, umax);
          maxDelta = Math.max(maxDelta, Math.abs(next - u));
          return next;
        });
        if (maxDelta < 1e-10) break;
      }
    }
    return clamp(U[0], umin, umax);
  }

  /* ------------------------------ metrics ------------------------------ */

  function computeMetrics(t, y, u, setpoint) {
    const n = t.length;
    const dt = n > 1 ? t[1] - t[0] : 0;
    let iae = 0, itae = 0, ise = 0, effort = 0, uSq = 0, maxAbsU = 0;
    for (let i = 0; i < n; i++) {
      const e = setpoint - y[i];
      const w = i === 0 || i === n - 1 ? 0.5 : 1; // trapezoid weights
      iae += w * Math.abs(e) * dt;
      itae += w * t[i] * Math.abs(e) * dt;
      ise += w * e * e * dt;
      effort += w * Math.abs(u[i]) * dt;
      uSq += u[i] * u[i];
      maxAbsU = Math.max(maxAbsU, Math.abs(u[i]));
    }
    const tail = Math.max(1, Math.floor(n * 0.1));
    let tailSum = 0;
    for (let i = n - tail; i < n; i++) tailSum += y[i];
    const finalValue = tailSum / tail;
    const metrics = {
      iae, itae, ise, effort,
      rmsU: Math.sqrt(uSq / Math.max(1, n)),
      maxAbsU,
      finalValue,
      steadyStateError: setpoint - finalValue,
      riseTime: null, overshoot: null, peak: null, peakTime: null, settlingTime: null
    };
    if (Math.abs(setpoint) < 1e-12) return metrics;
    const s = Math.sign(setpoint);
    const yn = y.map((v) => (s * v) / Math.abs(setpoint)); // normalised, target = 1
    let peak = -Infinity, peakIdx = 0;
    yn.forEach((v, i) => { if (v > peak) { peak = v; peakIdx = i; } });
    metrics.peak = s * peak * Math.abs(setpoint);
    metrics.peakTime = t[peakIdx];
    metrics.overshoot = Math.max(0, (peak - 1) * 100);
    const cross = (level) => {
      for (let i = 1; i < n; i++) {
        if (yn[i - 1] < level && yn[i] >= level) {
          const f = (level - yn[i - 1]) / Math.max(1e-12, yn[i] - yn[i - 1]);
          return t[i - 1] + f * dt;
        }
      }
      return null;
    };
    const t10 = cross(0.1), t90 = cross(0.9);
    metrics.riseTime = t10 !== null && t90 !== null ? t90 - t10 : null;
    let settling = null;
    for (let i = n - 1; i >= 0; i--) {
      if (Math.abs(yn[i] - 1) > 0.02) { settling = i === n - 1 ? null : t[i + 1]; break; }
      if (i === 0) settling = t[0];
    }
    metrics.settlingTime = settling;
    return metrics;
  }

  /** Scalar tuning cost: normalised IAE + overshoot / saturation penalties. */
  function tuningCost(metrics, cfg, saturatedFraction) {
    const scale = Math.max(0.1, Math.abs(cfg.setpoint));
    let cost = metrics.iae / scale;
    cost += 0.015 * Math.max(0, (metrics.overshoot || 0) - 5);
    cost += 2.0 * Math.abs(metrics.steadyStateError) / scale;
    cost += 0.5 * (saturatedFraction || 0);
    if (!Number.isFinite(cost)) return 1e9;
    return cost;
  }

  /* ----------------------------- simulation ----------------------------- */

  /**
   * Closed-loop simulation. options.openLoopU (number) bypasses the
   * controller and applies a constant input (used for reaction-curve tuning).
   */
  function simulate(input, options) {
    const cfg = normalizeConfig(input);
    const opts = options || {};
    const dt = cfg.dt;
    const steps = Math.max(2, Math.round(cfg.duration / dt));
    const plant = cfg.plant;
    const delaySteps = Math.round(effectiveDelay(plant) / dt);
    const delayBuffer = new Array(delaySteps).fill(0);

    let x = new Array(stateDim(plant)).fill(0);
    // MPC internal model state (base state + its own delay register).
    const mpc = cfg.controller.mode === 'mpc' && opts.openLoopU === undefined
      ? buildMpc(cfg) : null;
    let xAug = mpc ? new Array(mpc.model.dim).fill(0) : null;
    const mpcEvery = mpc ? Math.max(1, Math.round(cfg.controller.mpc.dt / dt)) : 1;
    let uHold = 0, uPrevMpc = 0;

    // PID state
    let integral = 0, derivFilt = 0, prevY = 0;
    const Tf = 1 / cfg.controller.N;

    const t = [], y = [], uArr = [], spArr = [];
    let saturated = 0, diverged = false;

    for (let k = 0; k <= steps; k++) {
      const time = k * dt;
      const distActive = cfg.disturbance.enabled && time >= cfg.disturbance.time;
      const yPlant = x[0];
      const yMeas = yPlant + (distActive && cfg.disturbance.kind === 'output'
        ? cfg.disturbance.magnitude : 0);
      t.push(time); y.push(yMeas); spArr.push(cfg.setpoint);
      if (k === steps) { uArr.push(uArr.length ? uArr[uArr.length - 1] : 0); break; }

      let u;
      if (opts.openLoopU !== undefined) {
        u = opts.openLoopU;
      } else if (mpc) {
        if (k % mpcEvery === 0) {
          uHold = mpcMove(mpc, cfg, xAug, yMeas, uPrevMpc);
          uPrevMpc = uHold;
        }
        u = uHold;
      } else {
        const { Kp, Ki, Kd, umin, umax } = cfg.controller;
        const e = cfg.setpoint - yMeas;
        // Derivative on measurement (no setpoint kick), first-order filtered.
        const rawDeriv = k === 0 ? 0 : -(yMeas - prevY) / dt;
        derivFilt += (dt / (Tf + dt)) * (rawDeriv - derivFilt);
        const tentativeIntegral = integral + e * dt;
        let uUnsat = Kp * e + Ki * tentativeIntegral + Kd * derivFilt;
        // Conditional integration: do not wind up further into saturation.
        const pushingHigh = uUnsat > umax && e > 0;
        const pushingLow = uUnsat < umin && e < 0;
        if (!pushingHigh && !pushingLow) integral = tentativeIntegral;
        else uUnsat = Kp * e + Ki * integral + Kd * derivFilt;
        u = clamp(uUnsat, umin, umax);
      }
      prevY = yMeas;
      if (Math.abs(u - cfg.controller.umax) < 1e-12 ||
          Math.abs(u - cfg.controller.umin) < 1e-12) saturated++;
      uArr.push(u);

      const uPlantIn = u + (distActive && cfg.disturbance.kind === 'input'
        ? cfg.disturbance.magnitude : 0);
      let uDelayed = uPlantIn;
      if (delaySteps > 0) {
        delayBuffer.push(uPlantIn);
        uDelayed = delayBuffer.shift();
      }
      x = rk4Step(plant, x, uDelayed, dt);

      if (mpc && (k + 1) % mpcEvery === 0) {
        // Advance the internal model by one MPC period with the held input.
        const next = matVec(mpc.model.Ad, xAug);
        for (let i = 0; i < next.length; i++) next[i] += mpc.model.Bd[i] * (uHold + mpc.dHat);
        xAug = next;
      }
      if (!x.every(Number.isFinite) || Math.abs(x[0]) > 1e6) {
        diverged = true;
        // Fill the remainder so arrays stay aligned and metrics stay finite-ish.
        for (let j = k + 1; j <= steps; j++) {
          t.push(j * dt);
          y.push(clamp(x[0], -1e6, 1e6));
          spArr.push(cfg.setpoint);
          uArr.push(u);
        }
        break;
      }
    }

    const metrics = computeMetrics(t, y, uArr, cfg.setpoint);
    const saturatedFraction = saturated / steps;
    return {
      config: cfg, t, y, u: uArr, sp: spArr, metrics,
      saturatedFraction, diverged,
      cost: tuningCost(metrics, cfg, saturatedFraction)
    };
  }

  /* ------------------------------ auto-tuning ------------------------------ */

  /**
   * Fit a first-order-plus-dead-time model K*exp(-L s)/(T s + 1) to the
   * open-loop step response (28% / 63% two-point method).
   * Returns null for integrating plants, which have no steady-state gain.
   */
  function estimateFOPDT(input) {
    const cfg = normalizeConfig(input);
    if (cfg.plant.type === 'integrator') return null;
    const probe = JSON.parse(JSON.stringify(cfg));
    probe.duration = clamp(12 * Math.max(cfg.plant.tau, 2 / cfg.plant.wn) +
      effectiveDelay(cfg.plant) + 4, 8, 90);
    probe.disturbance.enabled = false;
    const res = simulate(probe, { openLoopU: 1 });
    const yFinal = res.metrics.finalValue;
    if (!Number.isFinite(yFinal) || Math.abs(yFinal) < 1e-6) return null;
    const crossTime = (frac) => {
      const level = frac * yFinal;
      for (let i = 1; i < res.y.length; i++) {
        const a = res.y[i - 1], b = res.y[i];
        if ((a - level) * (b - level) <= 0 && a !== b) {
          return res.t[i - 1] + ((level - a) / (b - a)) * cfg.dt;
        }
      }
      return null;
    };
    const t28 = crossTime(0.283), t63 = crossTime(0.632);
    if (t28 === null || t63 === null || t63 <= t28) return null;
    const T = 1.5 * (t63 - t28);
    const L = Math.max(0.02, t63 - T);
    return { K: yFinal, T, L };
  }

  /** Classic Ziegler-Nichols reaction-curve PID (aggressive; a starting point). */
  function zieglerNichols(fopdt) {
    if (!fopdt) return null;
    const { K, T, L } = fopdt;
    const Kp = 1.2 * T / (K * L);
    const Ti = 2 * L, Td = 0.5 * L;
    return { Kp, Ki: Kp / Ti, Kd: Kp * Td, Ti, Td, method: 'Ziegler–Nichols' };
  }

  /** IMC / Skogestad SIMC-style PID for FOPDT plants (gentler, robust). */
  function imcTuning(fopdt, lambdaFactor) {
    if (!fopdt) return null;
    const { K, T, L } = fopdt;
    const lambda = Math.max(L, (lambdaFactor || 0.35) * T);
    const Kp = (T + L / 2) / (K * (lambda + L / 2));
    const Ti = T + L / 2;
    const Td = (T * L) / (2 * T + L);
    return { Kp, Ki: Kp / Ti, Kd: Kp * Td, Ti, Td, lambda, method: 'IMC (SIMC)' };
  }

  /**
   * Deterministic coordinate-descent search over (Kp, Ki, Kd) in log space,
   * minimising tuningCost (normalised IAE + overshoot/SSE/saturation
   * penalties) on the exact simulated loop, disturbance included.
   */
  function optimizePID(input, options) {
    const cfg = normalizeConfig(input);
    const opts = options || {};
    const bounds = { Kp: [0.01, 60], Ki: [0.001, 40], Kd: [0.001, 15] };
    const start = {
      Kp: clamp(cfg.controller.Kp || 1, ...bounds.Kp),
      Ki: clamp(cfg.controller.Ki || 0.1, ...bounds.Ki),
      Kd: clamp(cfg.controller.Kd || 0.05, ...bounds.Kd)
    };
    let evaluations = 0;
    const evaluate = (gains) => {
      evaluations++;
      const trial = JSON.parse(JSON.stringify(cfg));
      trial.controller.mode = 'pid';
      Object.assign(trial.controller, gains);
      const res = simulate(trial);
      return { gains: { ...gains }, cost: res.cost, metrics: res.metrics };
    };
    let best = evaluate(start);
    const factors = opts.factors || [1.6, 1.3, 1.15, 1.06, 1.025];
    for (const factor of factors) {
      let improved = true;
      let guard = 0;
      while (improved && guard++ < 12) {
        improved = false;
        for (const key of ['Kp', 'Ki', 'Kd']) {
          for (const dir of [factor, 1 / factor]) {
            const trialGains = { ...best.gains };
            trialGains[key] = clamp(trialGains[key] * dir, ...bounds[key]);
            if (trialGains[key] === best.gains[key]) continue;
            const trial = evaluate(trialGains);
            if (trial.cost < best.cost - 1e-9) { best = trial; improved = true; }
          }
        }
      }
    }
    return {
      gains: best.gains, cost: best.cost, metrics: best.metrics,
      startCost: evaluate(start).cost, evaluations, method: 'IAE coordinate search'
    };
  }

  /* ------------------------------ export ------------------------------ */

  function toCSV(result) {
    const lines = ['time_s,setpoint,output,control'];
    for (let i = 0; i < result.t.length; i++) {
      lines.push([result.t[i], result.sp[i], result.y[i], result.u[i]]
        .map((v) => Number(v).toFixed(6)).join(','));
    }
    return lines.join('\n') + '\n';
  }

  function configToJSON(cfg) {
    return JSON.stringify({ app: 'TuneLoop', version: 1, config: normalizeConfig(cfg) }, null, 2);
  }

  function configFromJSON(text) {
    const parsed = JSON.parse(text);
    const cfg = parsed && parsed.config ? parsed.config : parsed;
    if (!cfg || typeof cfg !== 'object' || !cfg.plant || !cfg.controller) {
      throw new Error('Not a TuneLoop configuration file.');
    }
    return normalizeConfig(cfg);
  }

  /* ------------------------------ presets ------------------------------ */

  const PRESETS = [
    {
      id: 'arm', name: 'Robotic arm joint (2nd order)',
      blurb: 'Under-damped servo joint, zeta = 0.35.',
      config: {
        plant: { type: 'second', K: 1, tau: 1.2, wn: 2.2, zeta: 0.35, delay: 0.6 },
        controller: { mode: 'pid', Kp: 3.2, Ki: 2.0, Kd: 0.55, N: 12, umin: -6, umax: 6 },
        setpoint: 1, duration: 10,
        disturbance: { enabled: true, time: 6, magnitude: -0.35, kind: 'input' }
      }
    },
    {
      id: 'motor', name: 'DC motor speed (1st order)',
      blurb: 'Fast electrical lag, generous actuator.',
      config: {
        plant: { type: 'first', K: 1.4, tau: 0.45, wn: 2.2, zeta: 0.35, delay: 0.6 },
        controller: { mode: 'pid', Kp: 2.2, Ki: 3.2, Kd: 0.08, N: 20, umin: -8, umax: 8 },
        setpoint: 1, duration: 6,
        disturbance: { enabled: true, time: 3.5, magnitude: -0.5, kind: 'input' }
      }
    },
    {
      id: 'altitude', name: 'Quadcopter altitude (integrator)',
      blurb: 'Position integrates thrust; needs derivative damping.',
      config: {
        plant: { type: 'integrator', K: 1.1, tau: 0.35, wn: 2.2, zeta: 0.35, delay: 0.6 },
        controller: { mode: 'pid', Kp: 2.2, Ki: 0.55, Kd: 1.15, N: 15, umin: -5, umax: 5 },
        setpoint: 1, duration: 10,
        disturbance: { enabled: true, time: 6, magnitude: -0.3, kind: 'input' }
      }
    },
    {
      id: 'thermal', name: 'Thermal chamber (dead time)',
      blurb: 'Slow heater with 1.2 s transport delay. Try MPC here.',
      config: {
        plant: { type: 'deadtime', K: 1.8, tau: 3.2, wn: 2.2, zeta: 0.35, delay: 1.2 },
        controller: { mode: 'pid', Kp: 0.9, Ki: 0.28, Kd: 0.35, N: 8, umin: -4, umax: 4 },
        setpoint: 1, duration: 25,
        disturbance: { enabled: true, time: 16, magnitude: -0.25, kind: 'input' }
      }
    }
  ];

  /* ----------------- benchmark, guided demo, snippets ----------------- */

  /** Percentage by which `value` improves on `baseline` (lower is better). */
  function improvementPercent(baseline, value) {
    if (!Number.isFinite(baseline) || !Number.isFinite(value) || baseline <= 0) return 0;
    return (1 - value / baseline) * 100;
  }

  function metricSummary(result) {
    const m = result.metrics;
    return {
      iae: m.iae, overshoot: m.overshoot, settlingTime: m.settlingTime,
      riseTime: m.riseTime, steadyStateError: m.steadyStateError, cost: result.cost
    };
  }

  /**
   * Head-to-head benchmark on every preset: default (hand-tuned) PID vs
   * IAE-optimised PID vs constrained MPC, identical disturbance for all
   * three. This is the table the UI renders and the README quotes; it is
   * computed live from the simulator, never hard-coded.
   */
  function benchmarkPresets() {
    return PRESETS.map((preset) => {
      const pidCfg = normalizeConfig(JSON.parse(JSON.stringify(preset.config)));
      pidCfg.controller.mode = 'pid';
      const opt = optimizePID(pidCfg);
      const optCfg = JSON.parse(JSON.stringify(pidCfg));
      Object.assign(optCfg.controller, opt.gains);
      const mpcCfg = JSON.parse(JSON.stringify(pidCfg));
      mpcCfg.controller.mode = 'mpc';
      const controllers = {
        pid: { label: 'Hand-tuned PID', ...metricSummary(simulate(pidCfg)) },
        optimized: {
          label: 'Optimised PID', gains: opt.gains, evaluations: opt.evaluations,
          ...metricSummary(simulate(optCfg))
        },
        mpc: { label: 'Constrained MPC', ...metricSummary(simulate(mpcCfg)) }
      };
      const winner = Object.keys(controllers)
        .reduce((best, key) => (controllers[key].iae < controllers[best].iae ? key : best), 'pid');
      return {
        id: preset.id, name: preset.name, plantType: pidCfg.plant.type,
        controllers, winner,
        improvementVsPidPercent: improvementPercent(
          controllers.pid.iae, controllers[winner].iae)
      };
    });
  }

  /** Aggregate the headline numbers quoted in the hero / README / video. */
  function benchmarkSummary(rows) {
    const byId = {};
    rows.forEach((r) => { byId[r.id] = r; });
    const thermal = byId.thermal;
    const bestOptimised = rows.reduce((best, r) => {
      const pct = improvementPercent(r.controllers.pid.iae, r.controllers.optimized.iae);
      return pct > best.percent ? { id: r.id, name: r.name, percent: pct } : best;
    }, { id: null, name: null, percent: -Infinity });
    return {
      thermalMpcVsPidPercent: thermal
        ? improvementPercent(thermal.controllers.pid.iae, thermal.controllers.mpc.iae) : 0,
      thermalMpcIae: thermal ? thermal.controllers.mpc.iae : null,
      thermalPidIae: thermal ? thermal.controllers.pid.iae : null,
      bestOptimised,
      mpcWins: rows.filter((r) => r.winner === 'mpc').map((r) => r.id),
      optimizedWins: rows.filter((r) => r.winner === 'optimized').map((r) => r.id)
    };
  }

  /**
   * The one-click guided demo: the dead-time thermal chamber, taken from
   * hand-tuned PID to IAE-optimised PID to MPC, then exported to hardware.
   * Each step carries the exact config to apply and the metrics the UI
   * will show, so the demo can never drift from the simulator.
   */
  function buildDemoSteps() {
    const thermal = PRESETS.find((p) => p.id === 'thermal');
    const base = normalizeConfig(JSON.parse(JSON.stringify(thermal.config)));
    const opt = optimizePID(base);
    const optCfg = JSON.parse(JSON.stringify(base));
    optCfg.controller.mode = 'pid';
    Object.assign(optCfg.controller, opt.gains);
    const mpcCfg = JSON.parse(JSON.stringify(base));
    mpcCfg.controller.mode = 'mpc';
    const step = (id, title, caption, config) => ({
      id, title, caption,
      config: normalizeConfig(config),
      metrics: metricSummary(simulate(config))
    });
    const steps = [
      step('hand-pid', 'Step 1 · Hand-tuned PID meets dead time',
        'A thermal chamber with 1.2 s of transport delay. The hand-tuned PID ' +
        'reacts to old news: slow rise, a long tail, and a visible sag when the ' +
        'load disturbance hits at t = 16 s. Note the IAE — this is the number to beat.',
        base),
      step('optimised-pid', 'Step 2 · Auto-tune: IAE coordinate search',
        'One click searches (Kp, Ki, Kd) over ' + opt.evaluations + ' closed-loop ' +
        'simulations, disturbance included. Same PID structure, better gains — ' +
        'but dead time still caps what feedback alone can do.',
        optCfg),
      step('mpc', 'Step 3 · MPC plans around the delay',
        'MPC carries the 1.2 s delay inside its prediction model and re-solves a ' +
        'constrained QP every 0.1 s. It acts before the error shows up — the ' +
        'lowest IAE of the three, with hard actuator limits respected.',
        mpcCfg),
      step('export', 'Step 4 · Take it to hardware',
        'The winning gains export as a C / Arduino snippet (below), parameters ' +
        'as JSON, curves as CSV — or share the whole experiment as a link. ' +
        'From browser lab bench to firmware in one copy-paste.',
        optCfg)
    ];
    steps[3].snippet = arduinoSnippet(optCfg);
    return steps;
  }

  /** C / Arduino snippet for the current controller (PID gains or MPC spec). */
  function arduinoSnippet(input) {
    const cfg = normalizeConfig(input);
    const k = cfg.controller;
    const f = (v, d) => Number(v).toFixed(d);
    if (k.mode === 'mpc') {
      return '// TuneLoop MPC: horizon=' + k.mpc.horizon +
        ' controlHorizon=' + k.mpc.controlHorizon +
        ' Q=' + f(k.mpc.Q, 3) + ' dR=' + f(k.mpc.dR, 4) + ' R=' + f(k.mpc.R, 4) +
        ' dt=' + k.mpc.dt + 's, u in [' + k.umin + ', ' + k.umax + ']';
    }
    return '// TuneLoop PID (parallel form, derivative on measurement, N=' + k.N + ')\n' +
      'const float KP = ' + f(k.Kp, 4) + 'f;\n' +
      'const float KI = ' + f(k.Ki, 4) + 'f;  // per second\n' +
      'const float KD = ' + f(k.Kd, 4) + 'f;  // seconds\n' +
      'const float U_MIN = ' + f(k.umin, 2) + 'f, U_MAX = ' + f(k.umax, 2) + 'f;';
  }

  return {
    PLANT_TYPES, PRESETS,
    defaultConfig, normalizeConfig, effectiveDelay,
    plantDerivative, rk4Step, discretizeAugmented,
    simulate, computeMetrics, tuningCost,
    estimateFOPDT, zieglerNichols, imcTuning, optimizePID,
    toCSV, configToJSON, configFromJSON,
    improvementPercent, benchmarkPresets, benchmarkSummary,
    buildDemoSteps, arduinoSnippet,
    _internals: { solveLinear, matMul, matVec, buildMpc, mpcMove }
  };
});
