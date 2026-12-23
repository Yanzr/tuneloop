# TuneLoop — PID / MPC Tuning Lab

**Tune control loops like you mean it: real discrete-time simulation, honest
metrics, three auto-tuners, and an MPC that plans around dead time — in one
offline web page with zero dependencies.**

Built for **GenHacks** (Robotics & IoT track). No build step, no backend, no
network calls: open `index.html` from `file://` or any static host and it runs.

**Code:** https://github.com/Yanzr/tuneloop · **Demo video:** YOUTUBE_LINK_TBD
(local copy: `demo.mp4`, cover: `thumbnail.png`)

> **Headline result (measured by the simulator, guarded by tests):** on the
> dead-time thermal plant, constrained MPC cuts IAE by **37%** versus
> hand-tuned PID (3.39 → 2.12) and still beats the IAE-optimised PID (2.75).
> On the quadcopter-altitude plant, one-click auto-tune cuts IAE by **76%**
> (1.40 → 0.33). Press **▶ Run the 60-second guided demo** on the page to see
> the whole story — hand PID → optimised PID → MPC → Arduino export — with
> the curves overlaid.

**Tests:** 26 passing · **Dependencies:** 0 · **Offline:** yes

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

- **One-click guided demo**: a 4-step, auto-advancing tour of the dead-time
  thermal chamber (hand-tuned PID → IAE-optimised PID → constrained MPC →
  Arduino export), each step applied live with the previous curves overlaid
  and the measured IAE in the banner. Steps are built by `buildDemoSteps()`
  in `sim.js`, so the narration can never drift from the simulator.
- **Live measured benchmark**: the page re-runs all four presets × three
  controllers on load and renders the head-to-head IAE table below — nothing
  is hard-coded; `benchmarkPresets()` in `sim.js` computes it and the test
  suite guards the headline percentages.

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
plants, but dead time is where MPC's prediction earns its keep. This exact
table is rendered live on the page (and reproduced by
`node -e "console.log(require('./sim.js').benchmarkPresets())"`).

## How it works

```
index.html        page structure
styles.css    dark lab theme, responsive 3-column layout
sim.js         pure simulation core — plants, PID, MPC, metrics,
                  auto-tuning, export. No DOM. Runs identically in the
                  browser (window.TuneLoop) and in Node (module.exports).
app.js         UI state, canvas chart, controls, saved runs, guided demo,
                  live benchmark table, downloads
demo.mp4       ≤3-minute demo video (real simulation curves, captioned)
thumbnail.png  video / project cover
sim.test.js 26 tests (node:test, zero dependencies)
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
# ℹ tests 26 · pass 26 · fail 0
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

This project was built with AI assistance (code generation, test writing,
documentation drafting, and generating the demo-video frames from real
simulation data), directed and reviewed by the author. See `DEVPOST.md` for
the full disclosure submitted with the hackathon entry. The application
itself contains no AI/ML features and makes no network calls.
