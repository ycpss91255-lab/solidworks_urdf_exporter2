import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import puppeteer from 'puppeteer-core';

const [base, packagePath, sourceConfig, phase] = process.argv.slice(2);
const browser = await puppeteer.launch({ executablePath: process.env.CHROME_PATH, args: process.env.CHROME_ARGS.split(',') });
try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(base, { waitUntil: 'domcontentloaded' });
  await page.waitForFunction(async () =>
    (await import('/state.js')).packageState.currentInfo &&
    (await import('/dom.js')).viewer.robot, { timeout: 45000 });
  const info = await (await fetch(base + '/api/info')).json();
  const readUrdf = async () => {
    const response = await fetch(new URL(info.urdf, base));
    assert.ok(response.ok);
    return response.text();
  };
  const original = await readUrdf();
  const topology = xml => xml.match(/<(?:link|joint) name="[^"]+"/g);
  const buttons = await page.$$('#rootbox .rot');
  assert.equal(buttons.length, 6);
  let previous = original;
  for (const [index, button] of buttons.entries()) {
    const label = await button.evaluate(el => el.textContent);
    const pending = page.waitForResponse(response => response.url().endsWith('/api/set_root_pose'));
    await button.click();
    const response = await pending;
    const result = await response.json();
    console.log(label, response.status(), result);
    if (phase === 'before') {
      assert.equal(response.status(), 400);
      assert.match(result.error, /joints\.yaml not found/);
      await page.waitForFunction(() => document.querySelector('#status').textContent.includes('joints.yaml'));
      await page.screenshot({ path: '/slot/artifacts/issue-111-before.png' });
      break;
    }
    assert.ok(response.ok(), JSON.stringify(result));
    const status = await page.evaluate(() => t('root.okStatus'));
    await page.waitForFunction(expected => document.querySelector('#status').textContent === expected, {}, status);
    const current = await readUrdf();
    assert.notEqual(current, previous);
    assert.deepEqual(topology(current), topology(original));
    if (index === 0) await page.screenshot({ path: '/slot/artifacts/issue-111-after.png' });
    previous = current;
  }
  assert.deepEqual(errors, []);
  if (phase === 'after') {
    const [bundled, source] = await Promise.all([
      readFile(packagePath + '/fingertip.joints.yaml', 'utf8'),
      readFile(sourceConfig, 'utf8'),
    ]);
    assert.match(bundled, /^root_rpy:/m);
    assert.equal(bundled.replace(/^root_(?:rpy|xyz):.*\n/gm, ''), source);
    console.log('All six rotations changed the URDF and preserved topology and source settings.');
  }
} finally {
  await browser.close();
}
