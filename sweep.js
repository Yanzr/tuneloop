'use strict';
// Sweep plant parameters independently while retaining the nominal controller.
function sweep(sim, config) {
    const rows = [];
    for (const gain of [.75, 1, 1.25])
        for (const time of [.75, 1, 1.25]) {
            const plant = { ...config.plant, K: config.plant.K * gain, tau: config.plant.tau * time };
            if (plant.K > 10 || plant.tau < .05 || plant.tau > 20)
                continue;
            const r = sim.simulate({ ...config, plant });
            rows.push({ gain, time, iae: r.metrics.iae, overshoot: r.metrics.overshoot, saturation: r.saturatedFraction, diverged: r.diverged, y: r.y, t: r.t });
        }
    return rows;
}
if (typeof module !== 'undefined')
    module.exports = sweep;
