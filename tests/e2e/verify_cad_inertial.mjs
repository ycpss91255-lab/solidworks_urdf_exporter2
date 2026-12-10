import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

import {waitForEditor} from './wait-for-editor.mjs';

const [base = 'http://localhost:8090', mode, screenshot] = process.argv.slice(2);
const link = 'fingertip_back_1';
const row = `#masslist tr[data-link="${link}"]`;
const summary = `${row} .mass-inertial summary`;
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: {width: 1440, height: 900},
});

try {
  const page = await browser.newPage();
  await waitForEditor(page, base + '?lang=en', () =>
    document.querySelector('#masschip')?.getClientRects().length
    && document.querySelector('urdf-manipulator')?.robot);
  await page.click('#masschip');
  await page.waitForSelector(row, {visible: true});
  if (mode === 'before') {
    assert.equal(await page.$(summary), null);
    await page.screenshot({path: screenshot});
  } else {
    const metadata = () => page.evaluate(async name =>
      (await (await fetch('/api/components')).json()).links[name], link);
    const original = await metadata();
    await page.click(summary);
    const initial = await page.$eval(`${row} input[name="mass"]`, field =>
      [field.value, Number(field.placeholder)]);
    assert.deepEqual(initial, ['', original.current_mass]);
    const submit = async (selector, fields, status) => {
      await page.evaluate((selector, fields) => {
        for (const [name, value] of Object.entries(fields)) {
          document.querySelector(`${selector} input[name="${name}"]`).value = value;
        }
      }, row, fields);
      const response = page.waitForResponse(r => r.url().endsWith('/api/set_inertial'));
      await page.click(`${row} ${selector}`);
      assert.equal((await response).status(), status);
    };
    await submit('button[type="submit"]', {izz: '10'}, 400);
    assert.equal((await metadata()).inertial, null);
    await submit('button[type="submit"]', {
      mass: '0.42', com0: '0.01', com1: '-0.02', com2: '0.03',
      rpy0: '0.1', rpy1: '0.2', rpy2: '0.3', ixx: '0.002',
      ixy: '0.0001', ixz: '0.0002', iyy: '0.003', iyz: '0.0003', izz: '0.004',
    }, 200);
    await page.waitForFunction(selector =>
      document.querySelector(selector)?.textContent.includes('override'), {}, summary);
    await page.click(summary);
    const current = await metadata();
    assert.deepEqual(current.current_inertial, current.inertial);
    if (screenshot) { await page.screenshot({path: screenshot}); }
    await submit('.inertial-clear', {}, 200);
    await page.waitForFunction(selector =>
      document.querySelector(selector)?.textContent.includes('CAD'), {}, summary);
    assert.deepEqual((await metadata()).current_inertial, original.current_inertial);
    console.log('PASS CAD inertial editor, validation, export and reset');
  }
} finally {
  await browser.close();
}
