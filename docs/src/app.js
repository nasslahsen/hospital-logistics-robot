// The hospital robot in 3D: the replay of the measured trip, and the robot on its own.
// Bundle: npx esbuild docs/src/app.js --bundle --minify --format=esm --outfile=docs/app.js
import * as T from 'three';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { french, number, say, translate } from './lang.js';
import { people } from './people.js';

translate();
const PHASES = { 'At the laboratory': 'Au laboratoire', Driving: 'En route', 'Driving through the door': 'Passe la porte', 'Folding the arm': 'Replie le bras', 'Lining up with the door': 'S’aligne sur la porte', 'Opening the door': 'Ouvre la porte', 'Raising the arm': 'Lève le bras' };

const $ = (selector, root = document) => root.querySelector(selector);
const $$ = (selector, root = document) => [...root.querySelectorAll(selector)];
const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;
const mix = (a, b, f) => a + (b - a) * f;

// The arm as in robot.urdf.xacro: shoulder position, then two 0.48 m segments.
const SHOULDER = [0.14, 0.272, 1.365], ARM = 0.48;
const FOLDED = [Math.PI, 0.41, 2.64, 2.165];
const HINGE = [39.42, 6.5], CELL = 0.1;

function stage(canvas, background) {
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: !background });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.toneMapping = T.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  const scene = new T.Scene();
  if (background) scene.background = new T.Color(background);
  scene.environment = new T.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.55;
  const camera = new T.PerspectiveCamera(32, 1, 0.1, 120);
  const world = new T.Group(); // ROS axes: x forward, y left, z up
  world.rotation.x = -Math.PI / 2;
  scene.add(world);
  const sun = new T.DirectionalLight('#fff4e2', 2.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.02;
  scene.add(sun, sun.target);
  const stageState = {
    renderer, scene, camera, world, sun, visible: false,
    fit() {
      const { clientWidth: w, clientHeight: h } = canvas;
      if (!w || !h) return;
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    },
    draw() { renderer.render(scene, camera); },
  };
  new ResizeObserver(() => { stageState.fit(); stageState.redraw?.(); }).observe(canvas);
  new IntersectionObserver(([entry]) => { stageState.visible = entry.isIntersecting; }).observe(canvas);
  stageState.fit();
  return stageState;
}

/** The robot, with its parts mounted on the joints of the arm. */
function build(gltf) {
  const robot = new T.Group(), parts = {};
  for (const node of gltf.scene.clone(true).children.slice()) parts[node.name] = node;
  const mount = (name, parent, x, y, z) => {
    const joint = new T.Group();
    joint.position.set(x, y, z);
    joint.add(parts[name]);
    parent.add(joint);
    return joint;
  };
  mount('base', robot, 0, 0, 0.075);
  mount('cabinet', robot, 0, 0, 0);
  mount('torso', robot, 0, 0, 0);
  const yaw = mount('shoulder', robot, ...SHOULDER);
  const upper = mount('arm1', yaw, 0, 0, 0.09);
  const lower = mount('arm2', upper, ARM, 0, 0);
  const hand = mount('hand', lower, ARM, 0, 0);

  const dark = new T.MeshStandardMaterial({ color: '#14161b', roughness: 0.6 });
  const wheels = parts.wheels = new T.Group(), lidars = parts.lidars = new T.Group();
  for (const side of [-0.25, 0.25]) {
    const wheel = new T.Mesh(new T.CylinderGeometry(0.075, 0.075, 0.04, 40), dark);
    wheel.position.set(0, side, 0.075);
    wheels.add(wheel);
  }
  for (const corner of [-0.31, 0.31]) {
    const lidar = new T.Mesh(new T.CylinderGeometry(0.05, 0.05, 0.09, 40), dark);
    lidar.rotation.x = Math.PI / 2;
    lidar.position.set(corner, corner, 0.175);
    lidars.add(lidar);
  }
  robot.add(wheels, lidars);
  robot.traverse((o) => {
    if (!o.isMesh) return;
    o.castShadow = o.receiveShadow = true;
    if (o.material.name === 'light') o.material = new T.MeshBasicMaterial({ color: '#7df3ea', toneMapped: false });
  });
  const pose = (q) => {
    yaw.rotation.z = q[0]; upper.rotation.y = q[1]; lower.rotation.y = q[2]; hand.rotation.y = q[3];
  };
  pose(FOLDED);
  return { robot, parts, pose };
}

/* ---------- The trip ---------- */
function trip(gltf, data) {
  const root = $('#trip'), canvas = $('canvas', root);
  const s = stage(canvas, '#23252d');
  s.scene.fog = new T.Fog('#23252d', 26, 60);
  const { log } = data, end = log.at(-1)[0];
  const add = (geometry, material, x, y, z) => {
    const mesh = new T.Mesh(geometry, material);
    mesh.position.set(x, y, z);
    mesh.receiveShadow = true;
    s.world.add(mesh);
    return mesh;
  };

  // Hospital
  add(new T.PlaneGeometry(200, 200), new T.MeshStandardMaterial({ color: '#3b3f4b', roughness: 1 }), 27, 14, -0.02);
  const block = new T.InstancedMesh(new T.BoxGeometry(1, 1, 1), new T.MeshStandardMaterial({ color: '#aab1c2', roughness: 0.9 }), data.walls.length);
  const HEIGHT = 0.95, m = new T.Matrix4();
  data.walls.forEach(([x, y, w, h], i) => {
    m.makeScale(w * CELL, h * CELL, HEIGHT).setPosition((x + w / 2) * CELL, (y + h / 2) * CELL, HEIGHT / 2);
    block.setMatrixAt(i, m);
  });
  block.castShadow = block.receiveShadow = true;
  s.world.add(block);

  // Route: planned path, and the part already driven
  const ribbon = (points, width) => {
    const position = [], index = [];
    points.forEach((p, i) => {
      const a = points[Math.max(0, i - 1)], b = points[Math.min(points.length - 1, i + 1)];
      const l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, nx = -(b[1] - a[1]) / l * width / 2, ny = (b[0] - a[0]) / l * width / 2;
      position.push(p[0] + nx, p[1] + ny, 0, p[0] - nx, p[1] - ny, 0);
      if (i) index.push(2 * i - 2, 2 * i - 1, 2 * i, 2 * i - 1, 2 * i + 1, 2 * i);
    });
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(position, 3));
    g.setIndex(index);
    g.computeVertexNormals();
    return g;
  };
  const flat = (color) => new T.MeshBasicMaterial({ color, side: T.DoubleSide });
  add(ribbon(data.plan, 0.1), flat('#ffffff'), 0, 0, 0.012);
  const trail = add(ribbon(log.map((r) => [r[1], r[2]]), 0.16), flat('#ff5a1f'), 0, 0, 0.02);
  for (const [r, color] of [[log[0], '#0fb5ac'], [log.at(-1), '#ff5a1f']]) add(new T.RingGeometry(0.52, 0.64, 64), flat(color), r[1], r[2], 0.016);

  // Laboratory door
  const door = new T.Group();
  door.position.set(...HINGE, 0);
  const leaf = new T.Mesh(new T.BoxGeometry(1.16, 0.04, 1.2), new T.MeshStandardMaterial({ color: '#0fb5ac', roughness: 0.5 }));
  leaf.position.set(0.58, 0, 0.6);
  leaf.castShadow = true;
  door.add(leaf);
  s.world.add(door);

  const { robot, pose } = build(gltf);
  s.world.add(robot);

  // Distance driven at each sample
  const driven = [0];
  for (let i = 1; i < log.length; i++) driven.push(driven[i - 1] + Math.hypot(log[i][1] - log[i - 1][1], log[i][2] - log[i - 1][2]));

  const asked = new URLSearchParams(location.search);
  const state = { t: 0, playing: !calm, rate: 4, view: 'front', heading: log[0][3], fresh: true };
  const range = $('input[type=range]', root), play = $('.play', root);
  range.max = end;

  const position = new T.Vector3(), look = new T.Vector3(), goal = new T.Vector3(), aim = new T.Vector3();
  function place(dt) {
    let lo = 0, hi = log.length - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (log[mid][0] <= state.t) lo = mid; else hi = mid; }
    const a = log[lo], b = log[hi], f = Math.min(1, Math.max(0, (state.t - a[0]) / (b[0] - a[0] || 1)));
    const v = (k) => mix(a[k], b[k], f);
    const x = v(1), y = v(2), yaw = v(3);
    robot.position.set(x, y, 0);
    robot.rotation.z = yaw;
    pose([v(6), v(7), v(8), v(9)]);
    door.rotation.z = -v(10);
    trail.geometry.setDrawRange(0, lo * 6);

    // Camera: in front of the robot, behind it, or above the whole floor
    state.heading = state.fresh ? yaw : mix(state.heading, yaw, 1 - Math.exp(-dt * 1.6));
    const tall = s.camera.aspect < 1, c = Math.cos(state.heading), n = Math.sin(state.heading);
    const local = (fx, fy, z) => goal.set(x + c * fx - n * fy, z, -(y + n * fx + c * fy));
    if (state.view === 'front') { local(tall ? 5.2 : 3.7, tall ? 1.9 : 1.7, tall ? 3 : 2.35); aim.set(x, tall ? 0.9 : 0.98, -y); }
    else if (state.view === 'behind') { local(tall ? -5.6 : -4.4, 0.5, tall ? 5 : 3.9); aim.set(x + c * 0.9, 0.7, -(y + n * 0.9)); }
    else { const full = rates.length > 0 && s.camera.aspect > 1, k = Math.max(1, 1.75 / s.camera.aspect) * (full ? 1.24 : 1), z = full ? 2.5 : 0; goal.set(29, 33 * k, -8 + z + 14 * k * 0.6); aim.set(29, 0, -14.5 + z); }
    s.scene.fog.near = state.view === 'map' ? 200 : 14;
    s.scene.fog.far = state.view === 'map' ? 400 : 40;
    const ease = state.fresh ? 1 : 1 - Math.exp(-dt * 3.2);
    position.lerp(goal, ease); look.lerp(aim, ease);
    s.camera.position.copy(position);
    s.camera.lookAt(look);
    robot.scale.setScalar(state.view === 'map' ? 1.7 : 1);
    state.fresh = false;

    const reach = state.view === 'map' ? 32 : 7, sun = s.sun.shadow.camera;
    if (sun.right !== reach) { Object.assign(sun, { left: -reach, right: reach, top: reach, bottom: -reach, far: 90 }); sun.updateProjectionMatrix(); }
    const cx = state.view === 'map' ? 28 : x, cy = state.view === 'map' ? 14 : y;
    s.sun.target.position.set(cx, 0, -cy);
    s.sun.position.set(cx + 12, 26, -cy + 10);

    // Readouts
    range.value = state.t;
    range.style.setProperty('--at', `${state.t / end * 100}%`);
    $('#speed').textContent = number(Math.max(0, v(4)), 2);
    $('#distance').textContent = number(mix(driven[lo], driven[hi], f), 1);
    $('#phase').textContent = french ? PHASES[data.phases[a[11]]] : data.phases[a[11]];
  }

  const render = (dt = 0) => { place(dt); s.draw(); };
  s.redraw = () => render();
  const setPlaying = (on) => { state.playing = on; play.classList.toggle('on', on); play.setAttribute('aria-label', on ? 'Pause' : say('Play', 'Lecture')); };
  const rates = $$('[data-rate]', root);
  const setRate = (rate) => { state.rate = rate; rates.forEach((b) => b.setAttribute('aria-pressed', +b.dataset.rate === rate)); };
  rates.forEach((b) => { b.onclick = () => setRate(+b.dataset.rate); });
  setRate(4);
  play.onclick = () => { if (!rates.length) setRate(4); if (state.t >= end) state.t = 0; setPlaying(!state.playing); };
  range.oninput = () => { state.t = +range.value; settle(); };
  const choose = (buttons, button) => buttons.forEach((b) => b.setAttribute('aria-pressed', b === button));
  const views = $$('[data-view]', root);
  const video = $('video', root);
  const film = (on) => {
    video.hidden = !on;
    root.classList.toggle('filming', on);
    if (on) { setPlaying(false); video.play().catch(() => {}); } else video.pause();
  };
  views.forEach((b) => {
    b.onclick = () => {
      choose(views, b);
      film(b.dataset.view === 'film');
      if (b.dataset.view !== 'film') { state.view = b.dataset.view; settle(); }
    };
  });
  const poster = $('[data-film]');
  if (poster) poster.onclick = () => { views.at(-1).click(); root.scrollIntoView({ behavior: calm ? 'auto' : 'smooth', block: 'center' }); };

  const start = (name) => (log.find((r) => data.phases[r[11]] === name) || log[0])[0];
  const door0 = start('Raising the arm');
  setPlaying(state.playing);
  const jumps = { room: 0, corridor: (log.find((r) => r[5] === 0.4) || log[0])[0] + 2, door: door0, lab: end - 9 };
  const jump = (moment) => {
    state.t = jumps[moment];
    film(false);
    state.view = 'front'; choose(views, views[0]);
    setRate(moment === 'door' ? 1 : 4);
    state.fresh = true;
    setPlaying(!calm);
    if (calm) render();
  };
  $$('[data-jump]').forEach((b) => { b.onclick = () => jump(b.dataset.jump); });

  // While paused, keep drawing until the camera has settled.
  let until = 0;
  const settle = () => { until = performance.now() + 2500; if (calm) { state.fresh = true; } };
  let before = performance.now();
  requestAnimationFrame(function loop(now) {
    const dt = Math.min(0.1, (now - before) / 1000);
    before = now;
    if (s.visible && (state.playing || now < until)) {
      if (state.playing) {
        state.t = Math.min(end, state.t + dt * state.rate);
        if (state.t >= end) { setPlaying(false); settle(); }
      }
      render(dt);
    }
    requestAnimationFrame(loop);
  });
  // Links from the first page: app?at=door, app?view=map
  if (asked.get('at') in jumps) jump(asked.get('at'));
  views.find((b) => b.dataset.view === asked.get('view'))?.click();
  render();
  root.classList.add('ready');
  window.replay = { state, render, jumps, end };
}

// The app has two tabs on this page: the trip, and the person who steps in front.
const tabs = $$('[data-tab]');
if (tabs.length) {
  const show = () => {
    const tab = location.hash === '#person' ? 'person' : 'trip';
    $('#trip').hidden = tab !== 'trip';
    $('#people').hidden = tab !== 'person';
    tabs.forEach((a) => { if (a.dataset.tab === tab) a.setAttribute('aria-current', 'page'); else a.removeAttribute('aria-current'); });
    scrollTo(0, 0);
  };
  tabs.forEach((a) => { a.onclick = (event) => { event.preventDefault(); history.replaceState(null, '', a.dataset.tab === 'person' ? '#person' : location.pathname + location.search); show(); }; });
  addEventListener('hashchange', show);
  show();
}

const replayData = fetch('data/mission.json').then((r) => r.json());
Promise.all([replayData, fetch('data/people.json').then((r) => r.json())])
  .then(([{ walls }, data]) => people($('#people'), data, walls, calm))
  .catch((error) => { console.error(error); $('#people .lanes').hidden = true; $('#people .choose').hidden = true; });

Promise.all([new GLTFLoader().loadAsync('data/robot.glb'), replayData])
  .then(([gltf, data]) => { trip(gltf, data); })
  .catch((error) => { console.error(error); document.body.classList.add('no-3d'); $('#trip').dataset.sorry = say('The 3D view could not load here. The film shows the same trip.', 'La vue 3D ne se charge pas ici. Le film montre le même trajet.'); });
