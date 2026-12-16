// Run against the official fingertip example built with its joint config.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const base = process.argv[2] ?? 'http://localhost:8090';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
try {
  const page = await browser.newPage();
  const panel = '#default-actuator-diagnostics';
  const joint = 'fingertip_front_2__fingertip_back_1';
  await page.setViewport({ width: 1500, height: 900 });
  await waitForEditor(page, base + '/?lang=en', async name => {
    const { rows } = await import('./joint-rows.js');
    return rows.has(name);
  }, {args: [joint], stage: 'fingertip joint'});
  await page.waitForSelector(panel + ' li');
  await page.click('#notice-pill');
  await page.waitForSelector(panel, { visible: true });
  async function checkLimits(name) {
    await page.waitForFunction((selector, expected) =>
      document.querySelector(selector)?.textContent === expected, {}, panel + ' li span',
      name + ': effort 10 N·m, velocity 3.14 rad/s — Placeholder values. Set the joint’s real limits.');
  }
  await checkLimits(joint);
  console.log('PASS  editor shows the joint and both placeholder values');

  await page.click('#notice-pill');
  await page.evaluate(async name => {
    const { rows } = await import('./joint-rows.js');
    const { selectLink } = await import('./link-info.js');
    selectLink(rows.get(name).child);
  }, joint);
  const damping = '.jp-phys[data-key="damping"]';
  await page.waitForSelector(damping, { visible: true });
  if (process.argv[3]) await page.screenshot({ path: process.argv[3] });
  await page.type(damping, '0.5');
  const saved = page.waitForResponse(response =>
    response.url().endsWith('/api/set_physics') && response.request().method() === 'POST');
  await page.click('.jp-phys-apply');
  const response = await saved;
  assert.equal(response.status(), 200);
  const [physics] = JSON.parse(response.request().postData()).physics;
  assert.equal(physics.damping, 0.5);
  assert.equal(physics.effort ?? null, null, 'Apply must preserve placeholder effort');
  assert.equal(physics.velocity ?? null, null, 'Apply must preserve placeholder velocity');
  const savedPhysics = await page.evaluate(async () => {
    const { effective } = await fetch('/api/joint_config').then(response => response.json());
    return effective.joints.find(entry => entry.child === 'fingertip_back_1');
  });
  assert.equal(savedPhysics.dynamics.damping, 0.5);
  assert.equal(savedPhysics.effort, undefined);
  assert.equal(savedPhysics.velocity, undefined);
  const urdf = await page.evaluate(async () => {
    const info = await fetch('/api/info').then(response => response.json());
    return fetch(info.urdf, { cache: 'no-store' }).then(response => response.text());
  });
  assert.match(urdf, /<dynamics damping="0\.5"\/>/);
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.waitForSelector(panel + ' li');
  await page.click('#notice-pill');
  await page.waitForSelector(panel, { visible: true });
  await checkLimits(joint);
  console.log('PASS  applying only damping preserves both placeholder warnings');

  async function edit(route, payload) {
    const status = await page.evaluate(async (path, body) => {
      const response = await fetch(path, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      });
      return response.status;
    }, route, payload);
    assert.equal(status, 200);
    await page.reload({ waitUntil: 'domcontentloaded' });
  }

  await edit('/api/rename', { kind: 'joint', old: joint, new: 'tip_hinge' });
  await page.waitForSelector(panel + ' li');
  await page.click('#notice-pill');
  await page.waitForSelector(panel, { visible: true });
  await checkLimits('tip_hinge');
  console.log('PASS  editor shows the new joint name');

  await edit('/api/set_physics', {
    physics: [{ child: 'fingertip_back_1', effort: 42, velocity: 7 }],
  });
  await page.waitForFunction(selector =>
    !!document.querySelector('urdf-manipulator')?.robot
    && document.querySelector(selector).hidden
    && !document.querySelector(selector + ' li'), {}, panel);
  console.log('PASS  editor clears the warning after explicit limits are saved');
} finally {
  await browser.close();
}
