// The website's live figures give the same numbers as the MATLAB scripts. Run: node --test tests/models.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import * as M from '../docs/src/models.js';

const notes = (name) => readFileSync(new URL(`../matlab/results/${name}.txt`, import.meta.url), 'latin1');
const found = (name, pattern) => notes(name).match(pattern).slice(1).map(Number);
const near = (value, expected, tolerance) => assert.ok(Math.abs(value - expected) <= tolerance, `${value} instead of ${expected}`);

test('odometry drift on a 20 m line, right wheel 1 % larger', () => {
  const [expected] = found('path_tracking', /Final sideways error: simulated ([\d.]+)/);
  const line = Array.from({ length: 2001 }, (_, i) => [i / 100, 0, 0]);
  near(Math.abs(M.drift(line, 0.01).at(-1)[1]), expected, 0.002);
});

test('time to reach 1 m/s, with and without a jerk limit', () => {
  const [smooth, abrupt] = found('s_curve', /Speeding up 0 -> v_max: ([\d.]+) s \(trapezoid ([\d.]+)/);
  near(M.ramp().time, smooth, 0.006);
  near(M.ramp(1, 0.3, Infinity).time, abrupt, 0.006);
});

test('peak on the tray after each step of suspension.m', () => {
  const rows = [...notes('suspension').split('Test 2')[1].matchAll(/^ +(2|5|10) +(0\.3|1\.0) +([\d.]+) +([\d.]+) +([\d.]+)/gm)].slice(0, 6);
  assert.equal(rows.length, 6);
  for (const [, h, v, fixed, sprung, travel] of rows) {
    const s = M.step(h / 1000, +v);
    near(s.fixed, +fixed, 0.01); near(s.peak, +sprung, 0.03); near(s.travel * 1000, +travel, 0.02);
  }
});

test('motor torque in the four cases, and the brake on the ramp', () => {
  const torque = [...notes('motor_sizing').matchAll(/^ +(?:corridor|acceleration|ramp|start).*? (\d+) +[\d.]+\r?$/gm)].map((m) => +m[1]);
  assert.equal(torque.length, 4);
  [[0, 0], [0, 0.3], [0.05, 0], [0.05, 0.3]].forEach(([slope, a], i) => near(M.motor(slope, 50, a).torque * 1000, torque[i], 0.6));
  near(M.motor().hold, found('motor_sizing', /safety factor ([\d.]+)/)[0], 0.01);
});

test('stopping distance, flat and down the ramp', () => {
  const rows = [...notes('stopping_distance').matchAll(/^ +(0\.3|1\.0) +([\d.]+) +([\d.]+) +([\d.]+)/gm)].slice(0, 2);
  assert.equal(rows.length, 2);
  for (const [, v, flat, down, field] of rows) {
    near(M.stopping(+v).distance, +flat, 0.006);
    near(M.stopping(+v, 0.05).distance, +down, 0.006);
    near(M.stopping(+v, 0.05).field, +field, 0.006);
  }
});

test('cold box after 45 minutes, for every insulation and temperature', () => {
  const rows = [...notes('thermal_budget').split('Test 2')[1].matchAll(/^ +(20|30|40|60) +([\d.]+) +([\d.]+) +([\d.]+) +([\d.]+)/gm)].slice(0, 4);
  assert.equal(rows.length, 4);
  for (const [, foam, ...ends] of rows) ends.slice(0, 4).forEach((end, i) => near(M.box(25 + 5 * i, foam / 1000).end, +end, 0.006));
});
