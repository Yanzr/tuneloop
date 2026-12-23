# Devpost submission — TuneLoop

> Copy-paste source for the Devpost project page. Deadline: 2026-12-27 06:00
> (Beijing time). Track: Robotics & IoT.
>
> **Code repository:** https://github.com/Yanzr/tuneloop
> **Demo video (≤3 min):** YOUTUBE_LINK_TBD  (local file: `demo.mp4`, cover: `thumbnail.png`)
> **Try it:** open `index.html` from the repository — 100% offline, zero
> dependencies — and press **▶ Run the 60-second guided demo**.

## Project name

**TuneLoop — PID / MPC Tuning Lab**

## Tagline

Tune robot and IoT control loops in your browser: real PID + MPC simulation,
honest metrics, three auto-tuners, zero installs.

## Inspiration

I'm a control-engineering master's student, and I've watched the same scene
repeat in every robotics lab: someone flashes new PID gains to a motor, a
drone, or a heater, holds their breath, and learns from the crash. Tuning by
trial-and-error on real hardware is slow, occasionally expensive, and teaches
intuition poorly — you never see the counterfactual ("what would *those*
gains have done?").

The tools that do this properly (MATLAB/Simulink) are heavyweight and
licensed; the free web toys are usually a single first-order plant, three
sliders, and no metrics — nothing you could trust with a real loop. I wanted
the thing in between: a lab bench that opens from a link, models the four
plant families that actually show up in robotics and IoT (first-order,
second-order, integrating, dead-time), implements PID the way firmware does
(anti-windup, derivative filtering, saturation), and lets you feel *why*
dead time defeats PID and rewards MPC — with numbers, not vibes.

## What it does

- **Simulates four plant families** as continuous systems (RK4 at 100 Hz,
  zero-order hold): first-order, second-order (ωn, ζ), integrator+lag, and
  first-order-plus-dead-time. Every parameter has a slider and a numeric field.
- **Scenario presets** mapped to real hardware: robotic-arm joint, DC-motor
  speed, quadcopter altitude, thermal chamber.
- **PID done properly**: derivative on measurement (no setpoint kick),
  first-order derivative filter, conditional-integration anti-windup, hard
  actuator limits.
- **Real model-predictive control**: exact discretisation of the plant,
  dead time as a shift register in the prediction model, a constrained QP
  (tracking + move + effort penalties, hard input limits) re-solved every
  0.1 s, and an input-disturbance observer for offset-free tracking.
- **Performance metrics**: rise time, overshoot, ±2% settling time,
  steady-state error, IAE, ITAE, control effort, saturation fraction, and a
  composite tuning cost — with a hover crosshair for exact values.
- **Disturbance injection** (input load or output offset) to test rejection,
  not just tracking.
- **Head-to-head comparison**: save tunings, overlay curves, best-in-column
  table, load/hide/delete.
- **Three auto-tuners** with predicted-vs-current previews:
  Ziegler–Nichols (reaction curve), IMC/SIMC, and an IAE coordinate search
  over (Kp, Ki, Kd) scored on the exact simulated loop.
- **Export & share**: parameter JSON (re-importable), curve CSV, gains as a
  C/Arduino snippet, whole-experiment share links (config in the URL hash).
- **One-click guided demo**: a 4-step auto-advancing tour (hand PID →
  optimised PID → MPC → Arduino export) on the dead-time plant, curves
  overlaid, measured IAE in the banner — built for judges with 60 seconds.
- **Live measured benchmark table** on the page: all four presets × three
  controllers re-simulated in the browser on load; nothing hard-coded.
- **100% offline, zero dependencies, no build step** — open `index.html`.

Measured on the presets (same disturbance for all): the IAE optimiser cuts
quadcopter-altitude IAE from 1.398 → 0.331; on the dead-time thermal plant,
MPC (IAE 2.123) beats both the default PID (3.391) and the optimised PID
(2.754) — prediction earns its keep exactly where theory says it should.

## How we built it

Vanilla HTML/CSS/JavaScript, deliberately. The numerics live in one pure,
DOM-free module (`sim.js`, ~700 lines) that runs identically in the
browser and under Node, which is what makes the core unit-testable without a
framework: **26 tests** (`node --test sim.test.js`) check the plant
models against analytic solutions, PID against textbook behaviour (P-only
offset, anti-windup under saturation, no derivative kick), FOPDT
identification accuracy, optimiser improvement on every preset, and MPC
tracking/limits/offset-free behaviour. The UI (`app.js`) is state,
controls and a hand-rolled canvas chart (devicePixelRatio-aware, hover
crosshair, dual axis for the control signal). No CDNs, no fonts, no network
calls — it works from `file://` on a lab bench with no Wi-Fi.

## Challenges we ran into

- **Offset-free MPC on integrating plants.** My first MPC used the standard
  constant output-disturbance estimate. It tracked beautifully — until the
  quadcopter-altitude preset (an integrator) met an input load disturbance
  and settled stubbornly at 0.85 instead of 1.0. The model kept "predicting"
  a recovery that the disturbance kept cancelling. The fix was a proper
  input-disturbance observer: estimate a constant load `d̂` from the
  innovation, evolve the internal model with `u + d̂`, and include `d̂`'s
  future effect in the prediction. A regression test now guards it. This was
  the single most educational bug of the project — it's exactly the kind of
  failure that only shows up when you test disturbance rejection, not just
  setpoint steps.
- **Dead time inside the prediction model.** Handling transport delay in MPC
  meant augmenting the discretised state with a shift register of past
  inputs and building prediction matrices over the augmented system, then
  verifying the discrete model against the continuous RK4 plant sample by
  sample (also a test).
- **Keeping it honest.** It's easy to build a tuning toy that always looks
  good. I forced the opposite: metrics include saturation and effort, the
  optimiser's objective penalises overshoot and steady-state error (not just
  IAE, which happily trades ringing for speed), Ziegler–Nichols is labelled
  "famously aggressive — expect ringing", and the status line tells you when
  your loop is saturated, offset, or diverging instead of just drawing a
  pretty curve.

## Accomplishments that we're proud of

- A **real constrained MPC** (not a PID in a trench coat) running at
  interactive rates in a static page, dead time and input limits included.
- **Analytically verified numerics**: plant responses match closed-form
  solutions; the discrete MPC model matches the continuous plant; 26/26
  tests pass with zero test dependencies.
- The **measured PID-vs-MPC crossover** on dead time, reproduced live in the
  demo — the tool teaches the theory it implements.
- Zero-dependency, offline, shareable-by-link: a teacher can put one URL in
  slides and every student is tuning within seconds.

## What we learned

- Disturbance rejection is where controller designs actually differ;
  setpoint steps flatter everyone. Test the load step.
- Offset-free MPC is a modelling choice, not a checkbox: *where* you assume
  the disturbance enters decides which plants you can hold on target.
- A composite objective (IAE + overshoot + saturation penalties) matters as
  much as the optimiser — optimise the wrong scalar and you get a fast,
  ringing, actuator-cooking loop that "wins".
- Writing the simulation core as a pure module first, UI second, made the
  whole project testable and debuggable; every UI bug was separable from
  every numerics bug.

## What's next

- **Plant–model mismatch slider** for MPC (tune with a wrong model, watch
  robustness degrade) and measurement-noise injection with derivative-filter
  trade-offs.
- **Frequency-domain view**: Bode/Nyquist with gain/phase margins next to the
  step response, so time- and frequency-domain intuition connect.
- **Hardware-in-the-loop bridge**: stream gains to an ESP32/Arduino over
  WebSerial and overlay the real response on the simulated one — the natural
  Robotics & IoT endpoint for this lab bench.
- Cascade and feedforward structures, and a Smith-predictor mode for the
  dead-time plant to complete the PID-vs-MPC-vs-predictor comparison.

## Built with

JavaScript (ES2020, no framework), HTML5 Canvas, CSS Grid, Node.js built-in
test runner. No runtime dependencies.

## AI-use disclosure

AI tools were used in building this project, as permitted by the hackathon
rules with disclosure. Specifically: an AI assistant (Muse) was used for
code generation (simulation core, UI, and tests), debugging support, and
drafting this submission text and the demo-video script, and generating the
demo-video frames programmatically from real simulation output, working from the
author's specification of the control-theoretic design (plant families, PID
structure, MPC formulation, auto-tuning methods, and metrics). The author —
a control-engineering master's student — directed the design, reviewed the
generated code, and verified the results through the automated test suite
(analytic plant checks, MPC offset-free regression test) and manual
simulation experiments reported above. The demo video's frames are AI-assisted renders of genuine simulation data
(curves exported from `sim.js`, captioned for silent viewing); no
AI-generated media is used in the product itself; the application contains no AI/ML features and makes no
network calls.
