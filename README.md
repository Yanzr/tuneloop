<div align="center">

# 🎛️ TuneLoop

### Identify a process, tune its controller, and test how the loop behaves when the plant changes.

[![Demo video](https://img.shields.io/badge/▶_Demo_video-YouTube-red?style=for-the-badge&logo=youtube)](https://youtu.be/ODprHbLXpYI)
[![Devpost](https://img.shields.io/badge/Devpost-GenHacks_·_Robotics_%26_IoT-003E54?style=for-the-badge&logo=devpost)](https://devpost.com/software/tuneloop-pid-mpc-tuning-lab)

[![Tests](https://img.shields.io/badge/tests-30%2F30_passing-brightgreen?style=flat-square)](#verification)
[![Zero dependencies](https://img.shields.io/badge/dependencies-zero-blue?style=flat-square)](#quick-start)
[![Offline](https://img.shields.io/badge/runs-offline_in_browser-orange?style=flat-square)](#quick-start)
[![Version](https://img.shields.io/badge/version-2.0.0-purple?style=flat-square)](#roadmap)
[![Stack](https://img.shields.io/badge/stack-HTML_·_CSS_·_JavaScript_·_Arduino_C%2B%2B-informational?style=flat-square)](#project-structure)

<img src="thumbnail.png" alt="TuneLoop application view" width="820">

</div>

---

## ✨ Highlights

| Feature | What it does |
|---|---|
| 🔍 **System identification** | Fits a first-order-plus-dead-time model to a recorded step response (`t,u,y` CSV), with residual scope, R² and RMSE |
| 🎚️ **IMC + PID tuning** | Adjust the IMC response time or edit parallel PID gains and preview the closed loop instantly |
| 🌡️ **Parameter sweep** | Holds the controller fixed while plant gain and time constant each vary up to ±25% — robustness, cell by cell |
| 🧠 **PID & MPC lab** | Hand PID vs optimized PID vs constrained MPC on the same model, incl. second-order, integrating and delayed presets |
| 🔌 **ESP32 bench** | Firmware runs the PID on-board against a numerical load; connect over Web Serial or replay a Wokwi log |
| 📤 **Export** | Download the sweep table, traces and Arduino-ready gains |

## 🖼️ Gallery

<div align="center">
<img src="screenshot-identification.png" alt="System identification view" width="49%">
<img src="screenshot-sweep.png" alt="Parameter sweep view" width="49%">
<br>
<sub><b>Left:</b> step-response identification with residual &nbsp;·&nbsp; <b>Right:</b> ±25% gain / time-constant robustness sweep</sub>
</div>

## 🔄 How it works

```mermaid
flowchart LR
    A["📈 Step record<br/>CSV t,u,y"] --> B["🔍 Identification<br/>FOPDT fit: K, τ, L"]
    B --> C["🎚️ Tuning<br/>IMC / PID gains"]
    C --> D["🌡️ Parameter sweep<br/>±25% K and τ"]
    C --> E["🧠 PID & MPC lab<br/>RK4 · dead-time · constraints"]
    C --> F["🔌 ESP32 firmware<br/>Web Serial / Wokwi log"]
    D --> G["✅ Robustness verdict"]
    E --> G
    F --> G
```

The response model is `y₀ + K Δu (1 − exp(−max(0, t − t_step − L)/τ))`. The estimator searches delay `L` and time constant `τ` on a coarse grid, then refines locally; each trial solves offset and amplitude by linear least squares. R² and RMSE describe the fitting record — use independent data to evaluate predictions. The IMC preview supports positive-gain processes. The synthetic example uses K = 1.35, τ = 1.60 s, L = 0.48 s and a deterministic sinusoidal residual.

## 🚀 Quick start

No installation, no build step, no network:

1. Extract the folder and open **`index.html`** in a modern browser. The top navigation opens `workspace.html` for the full toolset.
2. Open the synthetic step or import a CSV with the exact header `t,u,y` (seconds; at least three samples before one input step and eight afterward; constant input on either side of the step).
3. Move across the scope to read the residual. Adjust the IMC response time or edit parallel PID gains. The preview uses a unit step in deviation variables, zero initial state, ±6 output limits and a 20 ms interval.
4. Choose **Parameter sweep** — each cell changes process gain and time constant independently by up to 25% while retaining the same controller. Select a cell to compare with nominal and download the table. Cases outside the simulator range are excluded.
5. Open the **PID & MPC lab** to compare the same model with alternative tunings.

## 🔌 ESP32 controller bench

The firmware runs a PID and a numerical load on the same ESP32, using an exact first-order update for held input (the browser uses RK4). The derivative acts on measurement with a 1/12 s filter; both implementations conditionally integrate and quantize delay to the nearest sample.

- **USB:** create an ESP32 Arduino sketch from `firmware/sketch.ino`, select the board and upload. Close other serial monitors, open the page in a Web Serial browser on localhost, choose **Connect USB**, wait for startup, then **Run PID**. Each run emits 601 samples in 12 seconds. No motor or GPIO wiring is used.
- **Wokwi:** copy `firmware/sketch.ino` and `firmware/diagram.json` into an ESP32 Arduino project. The board starts a default run at boot; to replay browser settings, paste the `RUN` line from the downloaded `run.txt` into the serial monitor (newline enabled), save the `DATA` lines and import under **Firmware log**. Wokwi uses a virtual board; USB and file import are separate paths.
- **Protocol:** 115200 baud, LF, `RUN K tau delay Kp Ki Kd`; replies are `BEGIN` plus command, `DATA,t,u,y` rows and `END`. The downloaded trace is a closed-loop record — identification expects an open-loop step.

## 📊 Evaluation

- On the bundled noisy step, the estimator recovers gain within 0.01, delay within 0.01 s and time constant within 0.02 s.
- A simulated thermal benchmark compares hand PID (IAE ≈ 3.39), optimized PID (≈ 2.75) and constrained MPC (≈ 2.12). Simulation results, not motor measurements.

## 🗂️ Project structure

```text
├── index.html / workspace.html   # entry pages
├── identify.js                   # FOPDT step-response fitting
├── sweep.js                      # ±25% robustness sweep
├── sim.js                        # RK4 plant, parallel PID, constrained MPC, optimizer
├── bench.js                      # plots + ESP32 / Wokwi device coordination
├── app.js                        # PID & MPC comparison workspace
├── firmware/
│   ├── sketch.ino                # ESP32 PID + numerical load
│   └── diagram.json              # Wokwi project
└── *.test.js                     # Node test suite (30 tests)
```

## ✅ Verification

```bash
node --test   # Node.js 22 or newer — 30/30 passing
```

## ⚠️ Honest limits

- The ESP32 load is a **numerical model on the same chip** — no motor, no GPIO. A physical load test would extend the comparison.
- Identification assumes a first-order-plus-dead-time process and one clean input step; the IMC preview supports positive-gain processes.
- Benchmark IAE values are from simulation, not hardware measurement.

## 🗺️ Roadmap

- [ ] Physical load test on a real motor / heater rig
- [ ] Second-order and integrating-process identification
- [ ] Auto-export of tuned gains as a ready-to-flash Arduino header
- [ ] Multi-step and PRBS excitation records

## 🤖 AI disclosure

Built with HTML, CSS and JavaScript. AI assistance supported implementation, interface design, test development and documentation.

<div align="center">
<sub>TuneLoop · GenHacks — Robotics &amp; IoT · <a href="https://youtu.be/ODprHbLXpYI">Demo video</a> · <a href="https://devpost.com/software/tuneloop-pid-mpc-tuning-lab">Devpost</a></sub>
</div>
