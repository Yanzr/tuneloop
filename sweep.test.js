const test = require('node:test'), assert = require('node:assert/strict');
const sweep = require('./sweep'), sim = require('./sim');
test('uncertainty sweep preserves gains and includes nominal result', () => {
    const c = sim.defaultConfig();
    c.plant.type = 'deadtime';
    const old = JSON.stringify(c), cases = sweep(sim, c);
    assert.equal(cases.length, 9);
    assert.deepEqual(cases[4].y, sim.simulate(c).y);
    assert.equal(JSON.stringify(c), old);
});
