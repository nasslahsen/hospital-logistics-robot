// The live figures of design.html. The equations are in models.js.
// Bundle: npx esbuild docs/src/design.js --bundle --minify --format=esm --outfile=docs/design.js
import * as M from './models.js';
import { number, say, translate } from './lang.js';

translate();
const $ = (selector, root = document) => root.querySelector(selector);
const path = (points) => points.map(([x, y], i) => `${i ? 'L' : 'M'}${x.toFixed(2)} ${y.toFixed(2)}`).join('');
const text = (x, y, content, extra = '') => `<text x="${x}" y="${y}" ${extra}>${content}</text>`;

/** Wires the sliders of a study: `draw` gets their values and returns the figure and the readouts. */
function study(id, draw) {
  const root = $(`#${id}`), figure = $('.live', root), inputs = [...root.querySelectorAll('input')];
  const update = () => {
    const values = Object.fromEntries(inputs.map((i) => [i.name, +i.value]));
    for (const i of inputs) i.style.setProperty('--at', `${(i.value - i.min) / (i.max - i.min) * 100}%`);
    const { svg, out } = draw(values);
    figure.innerHTML = svg;
    for (const [name, value] of Object.entries(out)) for (const node of root.querySelectorAll(`[data-out="${name}"]`)) node.innerHTML = value;
    for (const i of inputs) i.setAttribute('aria-valuetext', $(`[data-out="${i.name}"]`, root).textContent);
  };
  inputs.forEach((i) => i.addEventListener('input', update));
  update();
}

/* ---------- Braking ---------- */
study('braking', ({ speed, slope }) => {
  const s = M.stopping(speed, slope / 100), k = 200, left = 172, mid = 150, half = 0.35 * k;
  const at = (m) => left + m * k, end = at(s.field);
  const zone = (from, to, opacity) => `<rect x="${at(from)}" y="${mid - half}" width="${Math.max(0, (to - from) * k)}" height="${2 * half}" fill="#fff" opacity="${opacity}"/>`;
  const ticks = [0, 0.5, 1, 1.5, 2].map((m) => `<path d="M${at(m)} 258v8" stroke="#fff"/>${text(at(m), 288, number(m, m % 1 ? 1 : 0) + (m === 2 ? ' m' : ''), 'text-anchor="middle"')}`).join('');
  return {
    svg: `<svg viewBox="0 0 640 300" role="img" aria-label="${say('Robot seen from above with its stopping distance', 'Robot vu de dessus avec sa distance d’arrêt')}">
      <path d="M0 ${mid - 105}H640M0 ${mid + 95}H640" stroke="#fff" stroke-width="2" opacity=".35"/>
      ${zone(0, s.thinking, 0.85)}${zone(s.thinking, s.distance, 0.5)}${zone(s.distance, s.field, 0.22)}
      <path d="M${at(0)} 262H${at(2.25)}" stroke="#fff" opacity=".6"/>${ticks}
      <rect x="${left - 140}" y="${mid - half}" width="140" height="140" rx="22" fill="#fff"/><rect x="${left - 46}" y="${mid - 44}" width="24" height="88" rx="12" fill="#14161b"/>
      <g fill="#14161b"><circle cx="${left - 10}" cy="${mid - 60}" r="8"/><circle cx="${left - 130}" cy="${mid + 60}" r="8"/></g>
      <g transform="translate(${end + 34} ${mid})"><ellipse rx="19" ry="42" fill="#ffd34d"/><circle r="17" fill="#14161b"/></g></svg>`,
    out: { speed: `${number(speed, 1)} m/s`, slope: `${number(slope)} %`, distance: `${number(s.distance, 2)} m`, thinking: `${number(s.thinking, 2)} m`, braking: `${number(s.braking, 2)} m`, field: `${number(s.field, 2)} m` },
  };
});

/* ---------- Motors ---------- */
study('motors', ({ slope, load }) => {
  const s = M.motor(slope / 100, load), nominal = M.P.motor.nominal, angle = Math.atan(slope / 100) * 180 / Math.PI;
  const share = s.torque / nominal, x = (t) => 40 + t / 0.3 * 560, over = share > 1.0001;
  const box = load / 50 * 44;
  return {
    svg: `<svg viewBox="0 0 640 300" role="img" aria-label="${say('Robot on a slope, and the torque of each motor against its rating', 'Robot sur une pente, et couple de chaque moteur face à son couple nominal')}">
      <g transform="translate(320 176) rotate(${-angle})"><path d="M-420 0H420V260H-420Z" fill="#fff" opacity=".18"/><path d="M-420 0H420" stroke="#fff" stroke-width="3"/>
      <g transform="translate(-20 0)"><circle cx="0" cy="-15" r="15" fill="#14161b"/><circle cx="-44" cy="-9" r="9" fill="#14161b"/><circle cx="44" cy="-9" r="9" fill="#14161b"/>
      <rect x="-60" y="-46" width="120" height="30" rx="10" fill="#14161b"/><rect x="-50" y="-102" width="100" height="58" rx="8" fill="#fff"/>
      <rect x="-42" y="${-50 - box}" width="84" height="${box}" rx="4" fill="#ffd34d"/></g></g>
      <rect x="0" y="212" width="640" height="88" fill="var(--g)"/>
      <rect x="40" y="232" width="560" height="14" rx="7" fill="#fff" opacity=".25"/><rect x="40" y="232" width="${x(Math.min(0.3, s.torque)) - 40}" height="14" rx="7" fill="${over ? '#ffd34d' : '#fff'}"/>
      <path d="M${x(nominal)} 224v30" stroke="#fff" stroke-width="3"/>${text(x(nominal), 278, say('rated 134 mN·m', 'nominal 134 mN·m'), 'text-anchor="middle"')}</svg>`,
    out: { slope: `${number(slope)} %`, load: `${number(load)} kg`, torque: `${number(s.torque * 1000)} mN·m`,
      share: `${number(share * 100)} %`, verdict: over ? say('Over the rating: only for a short climb.', 'Au-dessus du nominal : seulement pour une courte montée.') : say('Within the continuous rating.', 'Sous le nominal, en continu.'),
      hold: slope ? `× ${number(s.hold, 1)}` : say('flat', 'plat') },
  };
});

/* ---------- Suspension ---------- */
study('suspension', ({ height, speed }) => {
  const s = M.step(height / 1000, speed), top = Math.max(s.fixed, 1) * 1.08, X = (t) => 40 + t / 0.4 * 580, Y = (a) => 140 - a / top * 112;
  const line = (k) => path(s.curve.map((r) => [X(r[0]), Y(r[k])]));
  return {
    svg: `<p class="key"><span><i class="dash"></i>${say('tray fixed to the robot', 'bac fixé au robot')}</span><span><i></i>${say('tray on its spring', 'bac sur son ressort')}</span></p><svg viewBox="0 0 640 300" role="img" aria-label="${say('Vertical acceleration of a fixed tray and of a sprung tray', 'Accélération verticale d’un bac fixe et d’un bac suspendu')}">
      <path d="M40 140H620" stroke="#fff" opacity=".4"/>
      <path d="${line(1)}" fill="none" stroke="#fff" stroke-width="2" stroke-dasharray="5 5" opacity=".85"/><path d="${line(2)}" fill="none" stroke="#ffd34d" stroke-width="4" stroke-linejoin="round"/>
      ${[0, 0.1, 0.2, 0.3, 0.4].map((t) => text(X(t), 288, t === 0.4 ? '0' + say('.', ',') + '4 s' : number(t, t ? 1 : 0), `text-anchor="${t === 0.4 ? 'end' : 'middle'}"`)).join('')}</svg>`,
    out: { height: `${number(height)} mm`, speed: `${number(speed, 1)} m/s`, fixed: `${number(s.fixed, 1)} m/s²`, peak: `${number(s.peak, 1)} m/s²`,
      less: `${number(s.fixed / s.peak, 1)} ×`, travel: `${number(s.travel * 1000, 1)} mm` },
  };
});

/* ---------- Cold box ---------- */
study('cold', ({ outside, foam }) => {
  const s = M.box(outside, foam / 1000), X = (t) => 52 + t / 45 * 560, Y = (T) => 258 - T / 12 * 236;
  const ok = s.end <= 8, last = s.curve.at(-1);
  return {
    svg: `<svg viewBox="0 0 640 300" role="img" aria-label="${say('Temperature inside the box during 45 minutes', 'Température dans le conteneur pendant 45 minutes')}">
      <rect x="52" y="${Y(8)}" width="560" height="${Y(2) - Y(8)}" fill="#fff" opacity=".18"/>
      ${[2, 8].map((T) => `<path d="M52 ${Y(T)}H612" stroke="#fff" opacity=".5"/>${text(42, Y(T) + 6, `${T}°`, 'text-anchor="end"')}`).join('')}
      <path d="${path(s.curve.map(([t, T]) => [X(t), Y(Math.min(12, T))]))}" fill="none" stroke="#fff" stroke-width="4" stroke-linejoin="round"/>
      <circle cx="${X(last[0])}" cy="${Y(Math.min(12, last[1]))}" r="9" fill="${ok ? '#fff' : '#ffd34d'}" stroke="var(--g)" stroke-width="3"/>
      ${[0, 15, 30, 45].map((t) => text(X(t), 288, t === 45 ? '45 min' : t, `text-anchor="${t === 45 ? 'end' : 'middle'}"`)).join('')}</svg>`,
    out: { outside: `${number(outside)} °C`, foam: `${number(foam)} mm`, end: `${number(s.end, 1)} °C`,
      verdict: ok ? say('Still cold enough after 45 minutes.', 'Encore assez froid après 45 minutes.') : say('Too warm: the samples would be lost.', 'Trop chaud : les prélèvements seraient perdus.') },
  };
});

/* ---------- Wheels ---------- */
fetch('data/mission.json').then((r) => r.json()).then(({ walls, log }) => {
  const poses = log.filter((_, i) => i % 3 === 0 || i === log.length - 1).map((r) => r.slice(1, 4));
  // The floor, turned a quarter so that the trip runs from left to right
  const place = ([x, y]) => [(28.2 - y) * 20 + 20, (x - 24) * 20 - 16];
  const plan = walls.filter(([x, , w]) => (x + w) / 10 > 24 && x / 10 < 46)
    .map(([x, y, w, h]) => { const [a, b] = place([x / 10, (y + h) / 10]); return `M${a.toFixed(1)} ${b.toFixed(1)}h${h * 2}v${w * 2}h${-h * 2}z`; }).join('');
  const real = path(poses.map(place));
  study('wheels', ({ error }) => {
    const lost = M.drift(poses, error / 100), a = place(poses.at(-1)), b = place(lost.at(-1));
    const off = Math.hypot(lost.at(-1)[0] - poses.at(-1)[0], lost.at(-1)[1] - poses.at(-1)[1]);
    return {
      svg: `<p class="key"><span><i class="white"></i>${say('where it thinks it is', 'où il croit être')}</span><span><i></i>${say('where it really goes', 'où il va vraiment')}</span></p><svg viewBox="0 0 580 400" role="img" aria-label="${say('Floor plan with the planned route and the route driven with one wheel too large', 'Plan de l’étage avec le trajet prévu et le trajet suivi avec une roue trop grande')}">
        <path d="${plan}" fill="#fff" opacity=".22"/><path d="${real}" fill="none" stroke="#fff" stroke-width="4" stroke-linecap="round"/>
        <path d="${path(lost.map(place))}" fill="none" stroke="#ffd34d" stroke-width="4" stroke-linecap="round"/>
        <circle cx="${a[0]}" cy="${a[1]}" r="8" fill="#fff"/><circle cx="${b[0]}" cy="${b[1]}" r="8" fill="#ffd34d"/></svg>`,
      out: { error: `${number(error, 1)} %`, off: `${number(off, 1)} m`, mm: `${number(error * 1.5, 2)} mm` },
    };
  });
});
