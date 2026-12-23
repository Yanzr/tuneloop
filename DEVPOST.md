# TuneLoop

Identify a process, tune its controller and test how the loop behaves when the plant changes.

## Inspiration

A controller can perform well on the model used for tuning and still struggle after a load change. TuneLoop starts with one recorded step, lets a developer examine the fit, and keeps the controller fixed while changing the assumed plant. The resulting sensitivity table makes the trade-off visible before moving gains to firmware.

## What it does

Open the synthetic step or import a CSV with the exact header t,u,y. Times are in seconds. Include at least three samples before one input step and eight afterward. Use a constant input on either side of the step.

Move across the scope to read the residual. Adjust the IMC response time or edit parallel PID gains. The preview uses a unit step in deviation variables, zero initial state, ±6 output limits and a 20 ms interval.

Choose Parameter sweep. Each cell changes the process gain and time constant independently by up to 25% while retaining the same controller. Select a cell to compare with nominal and download the table. Cases outside the simulator range are excluded.

Open the PID & MPC lab to compare the same model with alternative tunings. The lab also includes second-order, integrating and delayed presets.

## How it works

The response model is y₀ + K Δu (1 − exp(−max(0, t − t_step − L)/τ)). The estimator searches delay L and time constant τ on a coarse grid, then refines locally. Each trial solves offset and amplitude by linear least squares. R² and RMSE describe the fitting record. Use independent data to evaluate predictions. The IMC preview supports positive-gain processes. The synthetic example uses K = 1.35, τ = 1.60 s, L = 0.48 s and a deterministic sinusoidal residual.

## ESP32 controller bench (hardware-in-the-loop)

The repository includes ESP32 firmware (`firmware/sketch.ino`) and a Wokwi project (`firmware/diagram.json`). The sketch runs the PID controller on the board against a numerical plant model on the same chip — there is no motor and no GPIO wiring, and we state that plainly. The browser connects over Web Serial (USB) to send gains and read back the closed-loop trace, or imports a Wokwi serial log for replay. This closes the loop between the tuning lab and real firmware timing and quantization, while the load itself remains simulated.

## Evaluation and next steps

On the bundled noisy step, the test recovers gain within 0.01, delay within 0.01 s and time constant within 0.02 s. A separate simulated thermal benchmark compares hand PID, optimized PID and constrained MPC. Their IAE values are approximately 3.39, 2.75 and 2.12. The ESP32 sketch models the load numerically. A physical load test would extend this comparison.

## Development

Built with HTML, CSS and JavaScript. AI assistance supported implementation, interface design, test development and documentation. 
