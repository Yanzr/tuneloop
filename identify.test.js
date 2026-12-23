const test = require('node:test'), assert = require('node:assert/strict');
const { sample, identify } = require('./identify');
test('joint fit on a noisy delayed step', () => {
    const f = identify(sample());
    assert.ok(Math.abs(f.K - 1.35) < .01 && Math.abs(f.L - .48) < .01 && Math.abs(f.T - 1.6) < .02 && f.r2 > .999);
});
test('negative input and shifted time', () => {
    const f = identify(sample().split('\n').map((r, i) => { if (!i)
        return r; const [t, u, y] = r.split(','); return [+t + 20, 1 - u, -y].join(','); }).join('\n'));
    assert.ok(Math.abs(f.K - 1.35) < .01);
});
test('reject duplicate times, incomplete rows, extra steps and flat output', () => {
    for (const s of [sample().replace('0.04,', '0,'), sample().replace('0.04,', ' ,'), sample().replace(',1,', ',2,'), sample().replace(/,[\d.]+$/gm, ',0')])
        assert.throws(() => identify(s));
});
