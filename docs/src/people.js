// "When someone steps in front": the first test at each distance, before and with the person guard, seen from above.
import { number, say } from './lang.js';

const LEFT = 17, TOP = 42.35, K = 100; // the robot drives towards smaller y: left to right on the page
const place = (x, y) => [(LEFT - y) * K, (TOP - x) * K];

export function people(root, data, walls, calm) {
  const plan = walls.map(([x, y, w, h]) => [...place((x + w) / 10, (y + h) / 10), h * 10, w * 10])
    .filter(([x, y, w, h]) => x < 620 && x + w > 0 && y < 360 && y + h > 0)
    .map(([x, y, w, h]) => `M${x.toFixed(0)} ${y.toFixed(0)}h${w}v${h}h${-w}z`).join('');
  const lanes = ['before', 'after'].map((name) => {
    const lane = root.querySelector(`[data-lane="${name}"]`);
    lane.querySelector('.floor').innerHTML = `<svg viewBox="0 0 620 360" aria-hidden="true"><path d="${plan}" fill="#fff" opacity=".28"/><path class="track" fill="none" stroke="#fff" stroke-width="5" stroke-linecap="round" stroke-linejoin="round" opacity=".5"/>
      <line class="gap" stroke="#fff" stroke-width="3" stroke-dasharray="4 7"/>
      <g class="bot"><rect x="-35" y="-35" width="70" height="70" rx="12" fill="#fff"/><rect x="10" y="-22" width="13" height="44" rx="6.5" fill="#14161b"/></g>
      <g class="who"><ellipse rx="13" ry="21" fill="#ffd34d"/><circle r="9" fill="#14161b"/></g></svg>`;
    const find = (selector) => lane.querySelector(selector);
    return { name, track: find('.track'), gap: find('.gap'), bot: find('.bot'), who: find('.who'), value: find('.value'), label: find('.label') };
  });
  const buttons = [...root.querySelectorAll('[data-gap]')], play = root.querySelector('.play');
  let chosen = '1.0', t = 0, playing = !calm, visible = false, last = performance.now();
  const draw = () => {
    for (const lane of lanes) {
      const { log } = data[lane.name].tests[chosen], i = Math.min(log.length - 1, Math.floor(t * 10)), n = Math.min(log.length - 1, i + 1), f = Math.min(1, t * 10 - i);
      const [x, y, yaw, person, gap] = log[i].map((v, k) => v + (log[n][k] - v) * f);
      const [rx, ry] = place(x, y), [px, py] = place(person, data.person[0]);
      lane.bot.setAttribute('transform', `translate(${rx} ${ry}) rotate(${-(yaw + Math.PI / 2) * 180 / Math.PI})`);
      lane.who.setAttribute('transform', `translate(${px} ${py}) rotate(90)`);
      lane.track.setAttribute('d', log.slice(0, i + 1).map((r, k) => `${k ? 'L' : 'M'}${place(r[0], r[1]).map((v) => v.toFixed(1)).join(' ')}`).join(''));
      for (const [k, v] of Object.entries({ x1: rx, y1: ry, x2: px, y2: py })) lane.gap.setAttribute(k, v);
      const touch = gap <= 0;
      lane.value.textContent = touch ? 'Contact' : `${number(gap, 2)} m`;
      lane.label.textContent = touch ? say('with the person', 'avec la personne') : say('to the person', 'de la personne');
    }
  };
  const end = () => data.before.tests[chosen].log.length / 10 - 0.1;
  const setPlaying = (on) => { playing = on; play.classList.toggle('on', on); play.setAttribute('aria-label', on ? 'Pause' : say('Play', 'Lecture')); };
  play.onclick = () => { if (t >= end()) t = 0; setPlaying(!playing); };
  buttons.forEach((b) => {
    b.onclick = () => { chosen = b.dataset.gap; buttons.forEach((o) => o.setAttribute('aria-pressed', o === b)); t = calm ? 7 : 0; if (!calm) setPlaying(true); draw(); };
  });
  new IntersectionObserver(([entry]) => { visible = entry.isIntersecting; }).observe(root);
  if (calm) t = 7;
  setPlaying(playing);
  draw();
  requestAnimationFrame(function loop(now) {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (visible && playing) { t += dt * 2; if (t >= end() + 2) t = 0; draw(); }
    requestAnimationFrame(loop);
  });
}
