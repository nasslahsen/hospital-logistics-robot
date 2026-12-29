// The sizing models of 03_matlab, in SI units, for the live figures of design.html.
// tests/models.test.mjs checks them against the results that MATLAB saved in 05_ma-partie_T1-T2/notes.

export const P = {
  r: 0.075, track: 0.5, m: 130, empty: 80, g: 9.81, vMax: 1, vCare: 0.3, aMax: 0.3, jMax: 0.5, slope: 0.05, crr: 0.03,
  motor: { n0: 5600, nominal: 0.134, nN: 4750, J: 181e-7 }, gear: { i: 36, eta: 0.81, J: 5e-7 }, brake: 4,
};

/** trajectoire.m, test 3: where a robot counting only its wheel turns really goes, if the right wheel is larger by `e`. */
export function drift(poses, e) {
  const out = [[poses[0][0], poses[0][1]]];
  let [x, y, yaw] = poses[0];
  for (let i = 1; i < poses.length; i++) {
    const [x0, y0, a0] = poses[i - 1], [x1, y1, a1] = poses[i];
    const turn = a1 - a0, middle = a0 + turn / 2;
    const s = (x1 - x0) * Math.cos(middle) + (y1 - y0) * Math.sin(middle);
    const right = (s + turn * P.track / 2) * (1 + e), left = s - turn * P.track / 2;
    const ds = (right + left) / 2, da = (right - left) / P.track;
    x += ds * Math.cos(yaw + da / 2);
    y += ds * Math.sin(yaw + da / 2);
    yaw += da;
    out.push([x, y]);
  }
  return out;
}

/** profil_S.m: time to reach `v`, with the acceleration limited to `a` and the jerk to `j` (Infinity: trapezoid). */
export function ramp(v = P.vMax, a = P.aMax, j = P.jMax) {
  if (!Number.isFinite(j)) return { tj: 0, ta: v / a, a, time: v / a };
  if (v * j >= a * a) return { tj: a / j, ta: v / a - a / j, a, time: v / a + a / j };
  const tj = Math.sqrt(v / j);
  return { tj, ta: 0, a: j * tj, time: 2 * tj };
}

/** suspension.m: a tray on a spring and damper, as the wheel climbs a step of height `h` at speed `v`. */
export function step(h, v, { fn = 3.75, zeta = 0.3, dt = 1e-4, duration = 0.8 } = {}) {
  const T = Math.sqrt(2 * P.r * h - h * h) / v, w = 2 * Math.PI * fn, end = Math.max(duration, T + 6 / fn);
  const floor = (t) => (t < T ? [h / 2 * (1 - Math.cos(Math.PI * t / T)), h / 2 * Math.PI / T * Math.sin(Math.PI * t / T)] : [h, 0]);
  const force = (z, dz, t) => { const [f, df] = floor(t); return -w * w * (z - f) - 2 * zeta * w * (dz - df); };
  const fixed = h / 2 * (Math.PI / T) ** 2, curve = [];
  let z = 0, dz = 0, peak = 0, travel = 0;
  for (let k = 0, t = 0; t < end; t = ++k * dt) {
    const a = force(z, dz, t), rigid = t < T ? fixed * Math.cos(Math.PI * t / T) : 0;
    if (k % 10 === 0 && t <= 0.4) curve.push([t, rigid, a]);
    peak = Math.max(peak, Math.abs(a));
    travel = Math.max(travel, Math.abs(z - floor(t)[0]));
    const zm = z + dz * dt / 2, dm = dz + a * dt / 2; // midpoint rule
    z += dm * dt;
    dz += force(zm, dm, t + dt / 2) * dt;
  }
  return { fixed, peak, travel, curve };
}

/** motorisation.m: force to move, and torque of each motor, on a slope with a load. */
export function motor(slope = P.slope, load = P.m - P.empty, a = 0) {
  const m = P.empty + load, th = Math.atan(slope), { motor: mot, gear } = P;
  const wheel = (mot.J + gear.J) * gear.i ** 2 / gear.eta + 0.5 * P.r ** 2;
  const force = { roll: P.crr * m * P.g * Math.cos(th), slope: m * P.g * Math.sin(th), speed: (m + 2 * wheel / P.r ** 2) * a };
  const total = force.roll + force.slope + force.speed;
  return { force, total, torque: total * P.r / 2 / (gear.i * gear.eta), hold: P.brake / (m * P.g * Math.sin(th) * P.r / 2) };
}

/** distance_arret.m: stopping with the two brakes alone, 10 % under their rated torque, fully loaded. */
export function stopping(v, slope = 0, reaction = 0.15) {
  const th = Math.atan(slope), equivalent = 141.6;
  const a = (2 * 0.9 * P.brake / P.r + P.crr * P.m * P.g * Math.cos(th) - P.m * P.g * Math.sin(th)) / equivalent;
  const thinking = v * reaction, braking = v * v / (2 * a);
  return { a, thinking, braking, distance: thinking + braking, field: thinking + braking + 0.1 };
}

/** bilan_thermique.m: temperature of the cold box, minute by minute, with the lid opened six times. */
export function box(outside = 30, foam = 0.04, gel = 2, minutes = 45, openings = 6) {
  const [L, W, H] = [0.4, 0.3, 0.25], area = (e) => 2 * ((L + 2 * e) * (W + 2 * e) + (L + 2 * e) * (H + 2 * e) + (W + 2 * e) * (H + 2 * e));
  const UA = 0.022 / foam * (area(0) + area(foam)) / 2, C = gel * 4186 + 3000, air = 1.2 * 1005 * L * W * H;
  const seconds = minutes * 60, keep = Math.exp(-UA / C), lids = new Set();
  for (let i = 1; i <= openings; i++) lids.add(Math.round(i * seconds / (openings + 1)));
  const curve = [[0, 3]];
  let T = 3;
  for (let t = 1; t <= seconds; t++) {
    T = outside - (outside - T) * keep;
    if (lids.has(t)) T += air * (outside - T) / C;
    if (t % 30 === 0) curve.push([t / 60, T]);
  }
  return { curve, end: T };
}
