'use strict';
// One open-loop step, time expressed in seconds. Profile out the linear
// parameters at each (time constant, delay) point by least squares.
function identify(csv) {
    const rows = csv.trim().split(/\r?\n/);
    if (!/^t,u,y$/i.test(rows.shift().trim()))
        throw Error('Use the header t,u,y (seconds, input, output).');
    const data = rows.map((line, i) => {
        const a = line.split(',');
        if (a.length !== 3 || a.some(v => !v.trim() || !Number.isFinite(+v)))
            throw Error('Check row ' + (i + 2));
        return a.map(Number);
    });
    if (data.length < 12 || data.length > 20000)
        throw Error('Provide 12 to 20,000 samples.');
    const [t, u] = data[0], end = data.at(-1)[0];
    if (data.some(([x], i) => i && x <= data[i - 1][0]))
        throw Error('Time must increase.');
    const k = data.findIndex(r => r[1] !== u);
    if (k < 3 || k > data.length - 8 || data.slice(k).some(r => r[1] !== data[k][1]))
        throw Error('Use one clean input step with 3 baseline and 8 response samples.');
    const [start, v] = data[k], span = end - start, dt = span / (data.length - k - 1);
    let best = { sse: Infinity };
    function candidate(T, L) {
        if (T < dt / 10 || T > span * 4 || L < 0 || L >= span - dt)
            return;
        let x = 0, y = 0, xx = 0, xy = 0;
        for (const [s, , z] of data) {
            const b = -Math.expm1(-Math.max(0, s - start - L) / T);
            x += b;
            y += z;
            xx += b * b;
            xy += b * z;
        }
        const n = data.length, amplitude = (xy - x * y / n) / (xx - x * x / n), offset = (y - amplitude * x) / n;
        const at = s => offset - amplitude * Math.expm1(-Math.max(0, s - start - L) / T);
        let sse = 0;
        for (const [s, , z] of data)
            sse += (at(s) - z) ** 2;
        if (sse < best.sse)
            best = { T, L, K: amplitude / (v - u), offset, sse, at };
    }
    for (let i = 0; i <= 24; i++)
        for (let j = 0; j <= 24; j++)
            candidate(dt / 5 * (15 * span / dt) ** (i / 24), span * j / 26);
    for (let i = 0; i < 15; i++) {
        const { T, L } = best;
        for (const a of [-1, 0, 1])
            for (const b of [-1, 0, 1])
                candidate(T * (1 + a * .35 / 2 ** i), L + b * span / (24 * 2 ** i));
    }
    const mean = data.reduce((s, r) => s + r[2], 0) / data.length;
    const variance = data.reduce((s, r) => s + (r[2] - mean) ** 2, 0);
    if (!variance || !Number.isFinite(best.K) || Math.abs(best.K) < 1e-8)
        throw Error('No measurable response.');
    return { ...best, data, rmse: Math.sqrt(best.sse / data.length), r2: 1 - best.sse / variance };
}
function sample() {
    return ['t,u,y', ...Array.from({ length: 301 }, (_, i) => {
            const t = i / 25, y = .2 + 1.35 * (1 - Math.exp(-Math.max(t - 1.48, 0) / 1.6)) + .012 * Math.sin(i * 1.4);
            return [t, +(i >= 25), y.toFixed(5)].join(',');
        })].join('\n');
}
if (typeof module !== 'undefined')
    module.exports = { identify, sample };
