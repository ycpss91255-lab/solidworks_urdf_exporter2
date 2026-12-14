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

  await page.waitForSelector('#li_coll .cl-mode');
  await change('/api/set_collision', () => page.select('#li_coll .cl-mode', 'none'));
  await page.waitForFunction(() => document.querySelector('#li_coll .cl-mode')?.value === 'none');
  await shot('#li_coll', 'collision-before');
  const scopedReset = '#li_coll .cl-reset-all';
  assert.equal(await page.$eval(scopedReset, button => button.textContent),
    'Reset all collision overrides');
  const ask = () => new Promise(resolve => page.once('dialog', resolve));
  let prompt = ask();
  const click = page.click(scopedReset);
  const cancel = await prompt;
  assert.match(cancel.message(), /collision/);
  await cancel.dismiss();
  await click;
  assert.equal(await page.$eval('#li_coll .cl-mode', select => select.value), 'none');
  prompt = ask();
  await change('/api/reset_overrides', async () => {
    const submit = page.click(scopedReset);
    await (await prompt).accept();
    await submit;
  });
  await page.waitForFunction(() => document.querySelector('#li_coll .cl-mode')?.value === 'mesh');
  await shot('#li_coll', 'collision-after');
  console.log('PASS joint-row reset, collision section reset and cancel');
} finally {
  await browser.close();
}
