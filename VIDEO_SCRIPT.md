# Demo video script — TuneLoop (≤ 3:00)

> **Shipped video:** `demo.mp4` (1920×1080, captioned for silent viewing,
> curves drawn from real `sim.js` output; cover `thumbnail.png`). Upload it
> and paste the link into `DEVPOST.md` replacing `YOUTUBE_LINK_TBD`.
> The voice-over script below is an optional re-record version.

**Format:** screen recording of `index.html` (full-screen browser, 1080p),
English voice-over (record live or TTS), captions on. Total narration
≈ 400 words ≈ 2:40 at a natural pace, leaving breathing room under the
3-minute cap. Do a full dry run first; every number below is reproducible
with the shipped presets.

**Before recording:** open `index.html`, click **Reset** (robotic-arm
preset), clear saved runs, zoom browser to ~110% so text is legible,
close notifications.

---

### 0:00–0:18 — Hook (arm preset, default view)

*On screen:* TuneLoop landing view; slowly move the Kp slider so the curve
responds live.

> "Every robotics student knows this moment: you flash new PID gains to real
> hardware, and learn from the crash. TuneLoop is the lab bench where you
> crash safely first — real PID and MPC simulation, in your browser, no
> installs."

### 0:18–0:45 — The plant families + presets

*On screen:* click through presets: DC motor → quadcopter altitude → thermal
chamber; point at the plant equation line; drag ζ on the arm preset to show
ringing appear/disappear.

> "Four plant families cover most of robotics and IoT: first-order,
> second-order, integrating, and dead-time. Presets map them to hardware — a
> robot joint, a motor, a quadcopter's altitude, a thermal chamber. Every
> parameter is live, and the metrics — rise time, overshoot, IAE, saturation
> — update as you drag."

### 0:45–1:15 — Break it, then auto-tune (altitude preset)

*On screen:* select **Quadcopter altitude**. Note IAE ≈ 1.40 and 14%
overshoot. Click **Save run to compare**. Click **Optimise IAE**; show the
result box (cost down ~78%); click **Apply these gains**. The new curve
overlays the saved pink one.

> "This altitude loop is badly tuned: fourteen percent overshoot, IAE of
> one-point-four. Save it, then let the auto-tuner search gain space against
> the exact simulated loop — disturbance included. Apply… and IAE drops to
> zero-point-three-three. The saved curve stays on screen, so you see
> exactly what the change bought. Ziegler–Nichols and IMC tunings are here
> too — including their famous aggression."

### 1:15–1:50 — The MPC moment (thermal preset)

*On screen:* select **Thermal chamber (dead time)**. Save the PID run.
Switch controller to **MPC**. Point at IAE dropping from ≈3.39 to ≈2.12 and
the disturbance marker at t = 16 s being rejected.

> "Now the interesting fight. This thermal plant has 1.2 seconds of dead
> time — PID is always reacting to old news. Same plant, same disturbance…
> switch to model-predictive control. TuneLoop discretises the plant
> exactly, puts the dead time inside the prediction model, and re-solves a
> constrained optimisation ten times a second. IAE falls from 3.4 to 2.1 —
> better than even the optimised PID. That's prediction earning its keep,
> live."

### 1:50–2:20 — Engineering honesty

*On screen:* back on arm preset, shrink **umax** to ~1.2 to force saturation;
show the status line warning and the saturation metric; hover the chart for
the crosshair tooltip. Briefly show the runs table best-in-column highlight.

> "And it's honest about hardware limits: shrink the actuator and you see
> saturation, anti-windup containing the integrator, and a status line that
> tells you what's wrong — not just a pretty curve. Hover for exact values;
> compare tunings head-to-head in the table."

### 2:20–2:45 — Export, share, close

*On screen:* click **Download parameters (JSON)**, then **Copy share link**
(toast appears). End on the full UI.

> "Export parameters as JSON, curves as CSV, gains as an Arduino snippet —
> or share the whole experiment as one link. Zero dependencies, works
> offline from a file. TuneLoop: crash in simulation, so your robot doesn't
> have to. Thanks for watching!"

---

## Recording checklist

- [ ] Dry-run the exact click path; confirm IAE numbers on screen match the
      narration (altitude 1.40 → 0.33; thermal PID 3.39 → MPC 2.12).
- [ ] 1080p, browser zoom ~110%, cursor visible, notifications off.
- [ ] Captions burned in or uploaded; narration in English.
- [ ] Final duration ≤ 3:00 (target 2:45); upload unlisted/public per
      Devpost rules and paste the link into the submission.
- [ ] Mention AI assistance in the Devpost text (already in `DEVPOST.md`);
      no need to spend video time on it unless rules require on-video
      disclosure — check the current GenHacks rules before submitting.
