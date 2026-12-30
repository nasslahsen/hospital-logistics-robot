// Takes the pictures of the app for the cards of the first page, from the real pages.
// Needs Google Chrome, Playwright (npm i playwright) and ffmpeg, and the website served on its own:
//   npx serve docs            then   node docs/src/pictures.mjs http://localhost:3000
import { execFileSync } from 'node:child_process';
import { createRequire } from 'node:module';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const { chromium } = createRequire(import.meta.url)(process.env.PLAYWRIGHT || 'playwright');
const site = process.argv[2] || 'http://localhost:3000', images = new URL('../images/', import.meta.url).pathname;
const folder = mkdtempSync(join(tmpdir(), 'pictures-'));
const save = async (page, name, clip, size = '800:600') => {
  await page.screenshot({ path: `${folder}/${name}.png`, clip });
  execFileSync('ffmpeg', ['-v', 'error', '-y', '-i', `${folder}/${name}.png`, '-vf', `scale=${size}`, '-c:v', 'libwebp', '-quality', '84', '-compression_level', '6', `${images}${name}.webp`]);
};
const browser = await chromium.launch();
const open = async (path, viewport) => {
  const page = await browser.newPage({ viewport, deviceScaleFactor: 2 });
  await page.goto(`${site}/${path}`);
  return page;
};

const trip = await open('app', { width: 1440, height: 900 });
await trip.waitForFunction(() => window.replay);
const at = async (t, view) => {
  await trip.evaluate(([time, name]) => { Object.assign(replay.state, { t: time, view: name, playing: false, fresh: true }); document.querySelectorAll('[data-view]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.view === name)); replay.render(); }, [t, view]);
};
await at(await trip.evaluate(() => replay.jumps.corridor + 6), 'front');
await save(trip, 'app', undefined, '1800:1125');
await at(await trip.evaluate(() => replay.jumps.door - 20), 'map');
await trip.addStyleTag({ content: '.now,.seg,.moments,.bar{display:none!important}' });
await save(trip, 'app-map', { x: 420, y: 70, width: 960, height: 720 });

const person = await open('app#person', { width: 1440, height: 900 });
await person.waitForTimeout(6500);
const lane = await person.locator('.lane.after').boundingBox();
await save(person, 'app-person', { x: lane.x + 40, y: lane.y + 20, width: 580, height: 435 });

const design = await open('design', { width: 1440, height: 900 });
for (const id of ['suspension', 'motors', 'braking', 'cold']) {
  const figure = design.locator(`#${id} .show`);
  await figure.scrollIntoViewIfNeeded();
  const box = await figure.boundingBox(), width = 660, x = box.x - 20, y = box.y - 24;
  await save(design, `app-${id}`, { x, y, width, height: width * 0.75 });
}
await browser.close();
rmSync(folder, { recursive: true });
