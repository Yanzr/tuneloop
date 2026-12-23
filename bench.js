'use strict';
if (location.hash.length > 8)
    location.replace('workspace.html' + location.hash);
const el = id => document.getElementById(id);
let varied = false, cases = [];
let fit, raw, config, port, reader, points = [];
function save(name, body) {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([body], { type: 'text/plain' }));
    a.download = name;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 500);
}
function graph(id, t, values, reference) {
    const lo = Math.min(0, ...values, ...reference), hi = Math.max(1, ...values, ...reference);
    const x = i => 55 + 610 * (t[i] - t[0]) / (t.at(-1) - t[0]);
    const y = v => 245 - 220 * (v - lo) / (hi - lo);
    let grid = '';
    for (let i = 0; i <= 5; i++) {
        const X = 55 + i * 122, Y = 245 - i * 44;
        grid += '<path stroke="#25394b" d="M' + X + ' 25V245M55 ' + Y + 'H665"/><text x="46" y="' + (Y + 4) + '" text-anchor="end">' + (lo + (hi - lo) * i / 5).toFixed(2) + '</text><text x="' + X + '" y="267" text-anchor="middle">' + (t[0] + (t.at(-1) - t[0]) * i / 5).toFixed(1) + '</text>';
    }
    const line = (v, c) => '<polyline fill="none" stroke="' + c + '" stroke-width="2.4" points="' + v.map((a, i) => x(i).toFixed(2) + ',' + y(a).toFixed(2)).join(' ') + '"/>';
    el(id).innerHTML = '<svg viewBox="0 0 700 290" fill="#a9bed1" font-size="13" font-family="monospace" role="img" aria-label="Output versus time in seconds"><text x="12" y="15">y</text><text x="675" y="284">s</text>' + grid + line(values, '#ffbf6e') + line(reference, '#58e0c2') + '<path id="marker-' + id + '" stroke="white" stroke-dasharray="3 5"/></svg>';
    if (id === 'scope')
        el(id).firstChild.onpointermove = e => {
            const b = e.currentTarget.getBoundingClientRect(), f = ((e.clientX - b.left) / b.width * 700 - 55) / 610;
            let i = t.findIndex(v => v >= t[0] + f * (t.at(-1) - t[0]));
            if (i < 0)
                i = t.length - 1;
            el('marker-scope').setAttribute('d', 'M' + x(i) + ' 25V245');
            el('resCursor').setAttribute('x1', x(i));
            el('resCursor').setAttribute('x2', x(i));
            el('cursor').textContent = 't ' + t[i].toFixed(3) + ' s   ·   y ' + values[i].toFixed(4) + '   ·   model ' + reference[i].toFixed(4) + '   ·   residual ' + (values[i] - reference[i]).toFixed(4);
        };
}
function load(csv, name) {
    fit = identify(csv);
    raw = csv;
    const { data, K, T, L, r2, rmse } = fit;
    el('source').textContent = name;
    el('cursor').textContent = data.length + ' samples · RMSE ' + rmse.toPrecision(3);
    graph('scope', data.map(r => r[0]), data.map(r => r[2]), data.map(r => fit.at(r[0])));
    el('stats').innerHTML = ['Gain K', 'τ / s', 'Delay / s', 'R²'].map((a, i) => '<div><small>' + a + '</small>' + [K, T, L, r2][i].toFixed(3) + '</div>').join('');
    el('notice').textContent = r2 < .9 ? 'Weak fit. Check the input and residuals.' : '';
    residual();
    tune();
}
const keys = ['Kp', 'Ki', 'Kd'];
function tune() {
    const g = TuneLoop.imcTuning(fit, +el('speed').value / 100);
    el("formula").innerHTML = "<i>G</i>(s) = <span>" + fit.K.toFixed(3) + " e<sup>−" + fit.L.toFixed(2) + "s</sup><br><em>" + fit.T.toFixed(2) + "s + 1</em></span>";
    el('time').textContent = 'λ = ' + g.lambda.toFixed(3) + ' s';
    el('gains').innerHTML = keys.map(k => '<label>' + k + '<input type="number" step="any" id="' + k + '" value="' + g[k].toFixed(5) + '"></label>').join('');
    preview();
}
function preview() {
    const { K, T, L } = fit;
    config = null;
    el('send').disabled = el('openLab').disabled = el('command').disabled = true;
    const gains = Object.fromEntries(keys.map(k => [k, el(k).valueAsNumber]));
    if (K <= 0 || K > 10 || T < .05 || T > 20 || L > 5 || keys.some(k => !(gains[k] >= 0 && gains[k] <= (k === 'Kd' ? 50 : 100)))) {
        el('summary').textContent = 'Preview range: 0 < K ≤ 10, τ 0.05–20 s, delay ≤ 5 s, P/I 0–100, D 0–50.';
        el("preview").replaceChildren();
        el("matrix").replaceChildren();
        cases = [];
        el("exportSweep").disabled = true;
        return;
    }
    config = TuneLoop.normalizeConfig({ plant: { type: 'deadtime', K, tau: T, delay: L }, controller: gains, dt: .02, duration: 12, disturbance: { enabled: false } });
    const r = TuneLoop.simulate(config);
    graph('preview', r.t, r.y, r.sp);
    el('summary').textContent = 'Simulated · amber output / mint reference · IAE ' + r.metrics.iae.toFixed(3) + ' · overshoot ' + (r.metrics.overshoot ?? 0).toFixed(1) + '% · saturation ' + (100 * r.saturatedFraction).toFixed(1) + '%';
    drawSweep(r);
    el('send').disabled = !port;
    el('openLab').disabled = el('command').disabled = false;
}
el('openLab').onclick = () => location.href = 'workspace.html#' + btoa(JSON.stringify(config));
el('gains').oninput = preview;
el('speed').oninput = el('reset').onclick = tune;
el('sample').onclick = () => load(sample(), 'Synthetic step · 25 Hz');
el('csv').onclick = () => save('step.csv', raw);
el('file').onchange = async (e) => {
    try {
        if (e.target.files[0])
            load(await e.target.files[0].text(), e.target.files[0].name);
    }
    catch (err) {
        el('notice').textContent = err.message + ' Previous fit retained.';
    }
    e.target.value = '';
};
function command() {
    return 'RUN ' + [fit.K, fit.T, fit.L, ...keys.map(k => config.controller[k])].map(n => n.toFixed(7)).join(' ') + '\n';
}
el('command').onclick = () => save('run.txt', command());
function receive(line) {
    if (line.startsWith('BEGIN'))
        points = [];
    if (!line.startsWith('DATA,'))
        return;
    const p = line.split(',').slice(1).map(Number);
    if (p.length !== 3 || !p.every(Number.isFinite) || points.length >= 601)
        return;
    if (p[0] === 0)
        points = [];
    if (Math.abs(p[0] - points.length * .02) > .001)
        return;
    points.push(p);
}
function plot() {
    if (points.length < 2)
        return;
    el('live').hidden = false;
    graph('trace', points.map(r => r[0]), points.map(r => r[2]), points.map(() => 1));
    const iae = points.slice(1).reduce((sum, r, i) => sum + .01 * (Math.abs(1 - r[2]) + Math.abs(1 - points[i][2])), 0);
    el('readout').textContent = points.length + ' / 601 samples · t ' + points.at(-1)[0] + ' s · IAE ' + iae.toFixed(4);
}
el('saveLog').onclick = () => save('trace.csv', 't,u,y\n' + points.map(r => r.join(',')).join('\n'));
el('log').onchange = async (e) => {
    if (!e.target.files.length)
        return;
    points = [];
    el('live').hidden = true;
    (await e.target.files[0].text()).split(/\r?\n/).forEach(receive);
    if (points.length < 2)
        el('status').textContent = 'Expected DATA,t,u,y lines starting at t=0.';
    else {
        plot();
        el('live').scrollIntoView();
    }
    e.target.value = '';
};
el('connect').onclick = async () => {
    if (reader) {
        await reader.cancel();
        return;
    }
    if (!navigator.serial) {
        el('status').textContent = 'Use Edge or Chrome on localhost for USB.';
        return;
    }
    el('connect').disabled = true;
    try {
        const device = await navigator.serial.requestPort();
        await device.open({ baudRate: 115200 });
        port = device;
        reader = port.readable.getReader();
        el('status').textContent = 'USB · 115200 baud';
        el('connect').textContent = 'Disconnect';
        el('connect').disabled = false;
        el('send').disabled = !config;
        const decoder = new TextDecoder();
        let buffer = '';
        while (true) {
            const { value, done } = await reader.read();
            if (done)
                break;
            buffer += decoder.decode(value, { stream: true });
            const lines = buffer.split('\n');
            buffer = lines.pop();
            lines.forEach(receive);
            if (lines.length)
                plot();
        }
        el('status').textContent = 'Disconnected';
    }
    catch (e) {
        el('status').textContent = e.message;
    }
    finally {
        reader?.releaseLock();
        reader = null;
        if (port)
            await port.close().catch(() => { });
        port = null;
        el('send').disabled = true;
        el('connect').disabled = false;
        el('connect').textContent = 'Connect USB';
    }
};
el('send').onclick = async () => {
    const writer = port.writable.getWriter();
    try {
        await writer.write(new TextEncoder().encode(command()));
        el('status').textContent = 'Run requested · 12 s';
    }
    catch (e) {
        el('status').textContent = e.message;
    }
    finally {
        writer.releaseLock();
    }
};
function residual() {
    const a = fit.data.map(r => r[2] - fit.at(r[0])), bound = Math.max(1e-9, ...a.map(Math.abs));
    const t0 = fit.data[0][0], span = fit.data.at(-1)[0] - t0;
    el('residual').innerHTML = '<svg viewBox="0 0 700 67" font-size="12" font-family="Consolas" fill="#9bb1c6"><text x="10" y="36">Δy</text><text x="55" y="14">residual · ±' + bound.toPrecision(3) + '</text><path d="M55 39H665" stroke="#49647c"/><polyline fill="none" stroke="#7baaff" points="' + a.map((v, i) => (55 + 610 * (fit.data[i][0] - t0) / span) + ',' + (39 - 20 * v / bound)).join(' ') + '"/><line id="resCursor" stroke="white" y1="0" y2="65"/></svg>';
}
function drawSweep(r) {
    el('matrix').replaceChildren();
    cases = varied ? sweep(TuneLoop, config) : [];
    el('exportSweep').disabled = !varied;
    if (!varied)
        return;
    for (const c of cases) {
        const b = document.createElement('button');
        b.textContent = 'K ×' + c.gain + ' · τ ×' + c.time + ' / ' + (c.diverged ? 'diverged' : c.iae.toFixed(2));
        b.style.backgroundColor = c.diverged || c.iae > r.metrics.iae * 1.2 ? '#633e32' : '#164547';
        b.onclick = () => {
            graph('preview', c.t, c.y, r.y);
            el('summary').textContent = 'Amber: gain ×' + c.gain + ', τ ×' + c.time + ' · mint: nominal · IAE ' + c.iae.toFixed(3) + ' · saturation ' + (100 * c.saturation).toFixed(1) + '%';
        };
        el('matrix').appendChild(b);
    }
    el('summary').textContent = 'Select a cell to compare against nominal. Cell values: IAE. Amber cells exceed nominal IAE by 20% or diverge. Worst IAE ' + Math.max(...cases.map(c => c.iae)).toFixed(3);
}
for (const id of ['nominal', 'sweep'])
    el(id).onclick = () => {
        varied = id === 'sweep';
        el('nominal').setAttribute('aria-pressed', String(!varied));
        el('sweep').setAttribute('aria-pressed', String(varied));
        preview();
    };
el('exportSweep').onclick = () => save('sensitivity.csv', ['K,tau,delay,Kp,Ki,Kd,iae,overshoot_percent,saturated_fraction,diverged', ...cases.map(c => [fit.K * c.gain, fit.T * c.time, fit.L, ...keys.map(k => config.controller[k]), c.iae, c.overshoot, c.saturation, c.diverged].join(','))].join('\n'));
el('sample').click();
