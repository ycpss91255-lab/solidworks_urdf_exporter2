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
  page.on('dialog', dialog => dialog.accept());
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
    const openDetails = () => page.waitForFunction(selector => {
      const toggle = document.querySelector(selector);
      if (!toggle?.getClientRects().length) { return false; }
      toggle.parentElement.open = true;
      return true;
    }, {}, summary);
    await page.hover(summary);
    const help = await page.$eval(summary, el => el.title);
    for (const term of ['final link frame', 'Make root', 'mirroring', 'ROS re-centring',
                        'RPY', 'about the COM', 'Ixy = −∫xy dm', 'Ixz', 'Iyz']) {
      assert.ok(help.includes(term), help);
    }
    await page.click(summary);
    assert.equal(await page.$eval(`${row} .mass-inertial[open] p`, el => el.textContent), help);
    const initial = await page.$eval(`${row} input[name="mass"]`, field =>
      [field.value, Number(field.placeholder)]);
    assert.deepEqual(initial, ['', original.current_mass]);
    const submit = async (selector, fields, status) => {
      const response = page.waitForResponse(r => r.url().endsWith('/api/set_inertial'));
      await page.evaluate((row, selector, fields) => {
        const element = document.querySelector(row);
        for (const [name, value] of Object.entries(fields)) {
          element.querySelector(`input[name="${name}"]`).value = value;
        }
        element.querySelector(selector).click();
      }, row, selector, fields);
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
    await page.waitForNetworkIdle({idleTime: 400});
    await openDetails();
    const current = await metadata();
    assert.deepEqual(current.current_inertial, current.inertial);
    if (screenshot && mode !== 'reset-evidence') { await page.screenshot({path: screenshot}); }
    await submit('.inertial-clear', {}, 200);
    await page.waitForFunction(selector =>
      document.querySelector(selector)?.textContent.includes('CAD'), {}, summary);
    assert.deepEqual((await metadata()).current_inertial, original.current_inertial);
    if (mode === 'reset-evidence') {
      const massEdit = await page.evaluate(async name => (await fetch('/api/set_masses', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({link: name, mass: 0.5}),
      })).ok, link);
      assert.ok(massEdit);
      await page.reload({waitUntil: 'domcontentloaded'});
      await page.waitForSelector('#masschip', {visible: true});
      await page.click('#masschip');
      await openDetails();
      assert.equal((await metadata()).current_mass, 0.5);
      const reset = await page.waitForSelector('.inertial-clear-all', {visible: true});
      await reset.scrollIntoView();
      await page.screenshot({path: screenshot + '/mass-before.png'});
      const [response] = await Promise.all([
        page.waitForResponse(r => r.url().endsWith('/api/reset_overrides')),
        reset.click(),
      ]);
      assert.ok(response.ok());
      await openDetails();
      await page.waitForNetworkIdle({idleTime: 400});
      assert.deepEqual((await metadata()).current_inertial, original.current_inertial);
      await (await page.waitForSelector('.inertial-clear-all', {visible: true})).scrollIntoView();
      await page.screenshot({path: screenshot + '/mass-after.png'});
    }
    console.log('PASS CAD inertial editor, validation, export and reset');
  }
} finally {
  await browser.close();
}
