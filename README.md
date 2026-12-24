# TuneLoop

Identify a process, tune its controller and test how the loop behaves when the plant changes.

**Demo video:** https://youtu.be/ODprHbLXpYI · **Devpost:** https://devpost.com/software/tuneloop-pid-mpc-tuning-lab 

![Application view](thumbnail.png)

## Quick start

Extract the entire folder and open index.html in a modern browser. No installation is required. The top navigation opens workspace.html for the full toolset.

1. Open the synthetic step or import a CSV with the exact header t,u,y. Times are in seconds. Include at least three samples before one input step and eight afterward. Use a constant input on either side of the step.
2. Move across the scope to read the residual. Adjust the IMC response time or edit parallel PID gains. The preview uses a unit step in deviation variables, zero initial state, ±6 output limits and a 20 ms interval.
3. Choose Parameter sweep. Each cell changes the process gain and time constant independently by up to 25% while retaining the same controller. Select a cell to compare with nominal and download the table. Cases outside the simulator range are excluded.
4. Open the PID & MPC lab to compare the same model with alternative tunings. The lab also includes second-order, integrating and delayed presets.

## Method

The response model is y₀ + K Δu (1 − exp(−max(0, t − t_step − L)/τ)). The estimator searches delay L and time constant τ on a coarse grid, then refines locally. Each trial solves offset and amplitude by linear least squares. R² and RMSE describe the fitting record. Use independent data to evaluate predictions. The IMC preview supports positive-gain processes. The synthetic example uses K = 1.35, τ = 1.60 s, L = 0.48 s and a deterministic sinusoidal residual.

## ESP32 controller bench

The firmware runs a PID and a numerical load on the same ESP32. It uses an exact first-order update for held input. The browser uses RK4. The derivative acts on measurement with a 1/12 s filter. Both implementations conditionally integrate and quantize delay to the nearest sample.

- USB: create an ESP32 Arduino sketch using firmware/sketch.ino, select the corresponding board and upload. Close other serial monitors. Open the page in a Web Serial browser on localhost, choose Connect USB and select the board. Wait for startup, then Run PID. Each run emits 601 samples in 12 seconds. No motor or GPIO wiring is used.
- Wokwi: copy firmware/sketch.ino and firmware/diagram.json into an ESP32 Arduino project. The board starts a default run at boot. To replay browser settings, open the downloaded run.txt and paste its RUN line into the serial monitor with newline enabled. Save the DATA lines as a text file and import it under Firmware log. Wokwi uses a virtual board. USB and file import are separate paths.
- Protocol: 115200 baud, LF, RUN K tau delay Kp Ki Kd. Replies are BEGIN plus command, DATA,t,u,y rows and END. The downloaded trace is a closed-loop record. Identification expects an open-loop step.

## Code

identify.js fits the step. sweep.js evaluates uncertainty. bench.js coordinates the plots and device. sim.js contains the continuous-time plant integrator, parallel PID, delayed-state MPC and numerical optimization. app.js drives the comparison workspace.

## Verification

Run `node --test` in this directory with Node.js 22 or newer.
