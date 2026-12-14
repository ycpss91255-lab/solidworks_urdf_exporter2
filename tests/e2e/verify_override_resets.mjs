import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

import { waitForEditor } from './wait-for-editor.mjs';

const [base, screenshots] = process.argv.slice(2);
const link = 'fingertip_back_1';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1500, height: 950 },
});
try {
  const page = await browser.newPage();
  await waitForEditor(page, base + '?lang=en', () =>
    document.querySelector('urdf-manipulator')?.robot);
  const openLink = () => page.evaluate(name => [...document.querySelectorAll('.joint .jname')]
    .find(element => element.textContent === name).click(), link);
  const shot = async (selector, name) => {
    const element = await page.waitForSelector(selector, { visible: true });
    if (screenshots) await element.screenshot({ path: screenshots + '/' + name + '.png' });
  };
  const change = async (endpoint, action) => {
    const [response] = await Promise.all([
      page.waitForResponse(r => r.url().endsWith(endpoint)),
      action(),
    ]);
    assert.ok(response.ok(), await response.text());
  };

  await openLink();
  await page.waitForSelector('.jp-type');
  await change('/api/set_types', () => page.select('.jp-type', 'fixed'));
  await page.waitForFunction(() => document.querySelector('.jp-type:enabled')?.value === 'fixed');
  await shot('.jpanel', 'joint-before');
  await change('/api/reset_overrides', () => page.click('.jp-reset'));
  await page.waitForFunction(() => document.querySelector('.jp-type:enabled')?.value === 'revolute');
  await shot('.jpanel', 'joint-after');

  // Start from the persisted row reset so a rebuild from the previous click
  // cannot replace the joint panel while the next change is being applied.
  const reopen = async () => {
    await waitForEditor(page, base + '?lang=en', name =>
      document.querySelector('urdf-manipulator')?.robot &&
      [...document.querySelectorAll('.joint .jname')].some(node => node.textContent === name),
    { args: [link] });
    await openLink();
  };
  await reopen();
  await page.waitForSelector('.jp-type:enabled');
  await change('/api/set_types', () => page.select('.jp-type', 'fixed'));
  await page.waitForFunction(() => document.querySelector('.jp-type:enabled')?.value === 'fixed');
  const allJoints = '#reset-all-joints';
  const ask = () => new Promise(resolve => page.once('dialog', resolve));
  const confirmReset = async selector => {
    const prompt = ask();
    const click = page.click(selector);
    await (await prompt).accept();
    await click;
  };
  const shotAllJoints = async name => {
    if (!screenshots) return;
    await page.$eval(allJoints, button => button.scrollIntoView({ block: 'center' }));
    await page.screenshot({ path: screenshots + '/' + name + '.png' });
  };
  await shotAllJoints('all-joints-before');
  await change('/api/reset_overrides', () => confirmReset(allJoints));
  await reopen();
  await page.waitForFunction(() => document.querySelector('.jp-type:enabled')?.value === 'revolute');
  await shotAllJoints('all-joints-after');

  await page.waitForSelector('#li_coll .cl-mode');
  await change('/api/set_collision', () => page.select('#li_coll .cl-mode', 'none'));
  await page.waitForFunction(() => document.querySelector('#li_coll .cl-mode')?.value === 'none');
  await shot('#li_coll', 'collision-before');
  const scopedReset = '#li_coll .cl-reset-all';
  assert.equal(await page.$eval(scopedReset, button => button.textContent),
    'Reset all collision overrides');
  const prompt = ask();
  const click = page.click(scopedReset);
  const cancel = await prompt;
  assert.match(cancel.message(), /collision/);
  await cancel.dismiss();
  await click;
  assert.equal(await page.$eval('#li_coll .cl-mode', select => select.value), 'none');
  await change('/api/reset_overrides', () => confirmReset(scopedReset));
  await page.waitForFunction(() => document.querySelector('#li_coll .cl-mode')?.value === 'mesh');
  await shot('#li_coll', 'collision-after');

  const rootReset = '#root-pose-reset';
  await page.waitForSelector(rootReset, { visible: true });
  const defaultYaw = await page.$eval('#r_y', input => input.value);
  await change('/api/set_root_pose', () => page.click('#rootbox .rot[data-ax="2"][data-s="1"]'));
  await page.waitForFunction(() => Number(document.querySelector('#r_y').value) === 90);
  await shot('#rootbox', 'root-pose-before');
  await change('/api/reset_overrides', () => page.click(rootReset));
  await page.waitForFunction(yaw => document.querySelector('#r_y').value === yaw, {}, defaultYaw);
  await shot('#rootbox', 'root-pose-after');
  console.log('PASS joint-row, root pose, all joint overrides, and collision resets');
} finally {
  await browser.close();
}
