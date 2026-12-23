# TuneLoop — PID / MPC Tuning Lab

**Tune control loops like you mean it: real discrete-time simulation, honest
metrics, three auto-tuners, and an MPC that plans around dead time — in one
offline web page with zero dependencies.**

Built for **GenHacks** (Robotics & IoT track). No build step, no backend, no
network calls: open `index.html` from `file://` or any static host and it runs.

**Tests:** 21 passing · **Dependencies:** 0 · **Offline:** yes

## Quick start

```bash
# just open it
open index.html            # macOS   (or double-click the file)
xdg-open index.html        # Linux

# or serve it
python3 -m http.server 8000   # then visit http://localhost:8000

# run the test suite (Node ≥ 18, no install needed)
node --test sim.test.js
```

## What you can do

- **Four plant families**, all simulated as continuous systems (RK4, 100 Hz,
  zero-order hold): first-order `K/(τs+1)`, second-order
  `Kωn²/(s²+2ζωn s+ωn²)`, integrator+lag `K/(s(τs+1))`, and
  dead-time `K·e^(−Ls)/(τs+1)` — with sliders + numeric entry for every parameter.
- **Scenario presets** that map to real hardware: robotic-arm joint, DC-motor
  speed, quadcopter altitude, thermal chamber.
- **PID done properly**: derivative on measurement (no setpoint kick),
  first-order derivative filter, conditional-integration anti-windup, hard
  actuator saturation.
- **Real MPC**: the plant is discretised exactly, dead time becomes a shift
  register in the prediction model, and a constrained QP
  (tracking + move + effort penalties, `umin ≤ u ≤ umax`) is re-solved every
  0.1 s. An input-disturbance observer makes it offset-free — including on
  integrating plants, where a naive output-offset estimate settles off-target
  (we hit that bug, and the test suite now guards it).
- **Metrics that matter**: rise time (10–90%), overshoot, ±2% settling time,
  steady-state error, IAE, ITAE, control effort, saturation fraction — plus a
  composite tuning cost. Hover the chart for exact `t / y / u / error` values.
- **Disturbance injection**: step load at the plant input or output, at any
  time, to test disturbance rejection — not just setpoint tracking.
- **Compare runs head-to-head**: save any tuning, overlay its curve, and see a
  table with best-in-column highlighting. Load / hide / delete saved runs.
- **Three auto-tuners**, all scored on the exact simulated loop (disturbance
  included), with a predicted-vs-current preview before you apply:
  1. **Ziegler–Nichols** reaction curve (FOPDT fit via the 28%/63% method),
  2. **IMC / SIMC** robust FOPDT tuning,
  3. **IAE coordinate search** over `(Kp, Ki, Kd)` in log space, minimising
     normalised IAE + overshoot / steady-state / saturation penalties.
- **Export & share**: parameters as JSON (round-trippable import), curves as
  CSV, gains as a C/Arduino snippet, or the whole experiment encoded in a
  shareable URL hash. Your last configuration is restored from `localStorage`.

## Does it actually work? (measured, not claimed)

Default preset PID vs. the built-in optimiser vs. MPC, same disturbance:

| Preset | PID IAE | Optimised PID IAE | MPC IAE |
|---|---:|---:|---:|
| Robotic arm joint | 0.667 | **0.373** | 0.516 |
| DC motor speed | 0.367 | **0.043** | 0.196 |
| Quadcopter altitude | 1.398 | **0.331** | 0.574 |
| Thermal chamber (dead time) | 3.391 | 2.754 | **2.123** |

The pattern is the lesson: a well-optimised PID is hard to beat on easy
plants, but dead time is where MPC's prediction earns its keep.

## How it works

```
index.html        page structure
styles.css    dark lab theme, responsive 3-column layout
sim.js         pure simulation core — plants, PID, MPC, metrics,
                  auto-tuning, export. No DOM. Runs identically in the
                  browser (window.TuneLoop) and in Node (module.exports).
app.js         UI state, canvas chart, controls, saved runs, downloads
sim.test.js 21 tests (node:test, zero dependencies)
```

Key numerics in `sim.js`:

- Plants are integrated with **RK4** under a zero-order hold at `dt = 10 ms`;
  dead time is an input delay buffer.
- MPC discretisation is **exact for LTI + ZOH** (RK4 on basis vectors) and
  augmented with a dead-time shift register; prediction matrices
  `Y = F·x + Φ·U + g·d̂` are built once per configuration. The QP is solved
  analytically when unconstrained and by projected gradient when the input
  limits bite.
- The **input-disturbance observer** estimates a constant load `d̂` from the
  innovation, evolves the internal model with `u + d̂`, and includes `d̂`'s
  future effect in the prediction — that is what makes MPC offset-free on
  integrating plants.
- Metrics use trapezoidal integration and interpolated threshold crossings.

## Tests

```bash
node --test sim.test.js
# ℹ tests 21 · pass 21 · fail 0
```

Coverage includes analytic checks (first-order step vs `K(1−e^(−t/τ))`,
second-order overshoot/peak-time vs textbook formulas, dead-time silence
before `L`), PID behaviour (P-only offset `KpK/(1+KpK)`, anti-windup under
saturation, no derivative kick), FOPDT identification accuracy, optimiser
improvement on every preset, MPC tracking/limits/offset-free behaviour on
every preset, discrete-vs-continuous model agreement, and JSON/CSV export
round-trips.

## Limitations & honest notes

- Plants are linear and noise-free; sensor noise, quantisation and
  nonlinearity (stiction, backlash) are future work.
- The MPC internal model is the true plant (perfect-model assumption);
  plant–model mismatch robustness is exactly what the disturbance observer
  partially covers, and a mismatch slider is on the roadmap.
- Ziegler–Nichols is included because it is historically important and
  instructively aggressive — the UI says so.

## AI-use disclosure

This project was built with AI assistance (code generation, test writing and
documentation drafting), directed and reviewed by the author. See
`DEVPOST.md` for the full disclosure submitted with the hackathon entry.
