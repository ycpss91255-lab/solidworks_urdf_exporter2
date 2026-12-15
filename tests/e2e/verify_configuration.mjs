// Run against a copy of the four-wheeler with wheel 2 suppressed in 三輪.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH, headless: true,
  args: (process.env.CHROME_ARGS || '').split(',').filter(Boolean),
});
try {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', err => errors.push(err.message));
  page.on('request', req => {
    if (/\/api\/(extract|configurations)\b/.test(req.url())) { errors.push(req.url()); }
  });
  await page.setViewport({ width: 1500, height: 900 });
  await page.goto(process.argv[2] + '?lang=en', { waitUntil: 'networkidle2' });
  const picker = '#offline-config';
  await page.waitForSelector(picker, { visible: true });
  for (const [step, name, count] of [['before', 'Default', 4], ['after', '三輪', 3],
    ['restored', 'Default', 4]]) {
    if (step !== 'before') {
      await page.hover(picker);
      await page.click(picker);
      await page.keyboard.press('Escape');
      await page.select(picker, name);
    }
    await page.waitForFunction((expected, n) => {
      const select = document.querySelector('#offline-config');
      const robot = document.querySelector('#viewer').robot;
      return !select.disabled && select.value === expected && robot &&
        Object.values(robot.joints).filter(j => j.jointType !== 'fixed').length === n;
    }, { timeout: 60000 }, name, count);
    await page.waitForNetworkIdle();
    if (process.env.SCREEN_DIR) {
      await page.screenshot({ path: process.env.SCREEN_DIR + '/' + step + '.png' });
    }
    console.log('PASS', name, count, 'movable joints');
  }
  // Only inject faults into an explicitly supplied disposable test copy.
  const scratch = process.env.CONFIGURATION_TEST_COPY;
  if (scratch) {
    const index = join(scratch, 'configurations.yaml');
    const graph = join(scratch, '.sw2robot-configurations', '1', 'graph.json');
    const yaml = await readFile(index);
    const saved = await readFile(graph);
    assert.equal(JSON.parse(saved).configuration, '三輪');
    try {
      await writeFile(graph, '{}');
      await page.select(picker, '三輪');
      await page.waitForFunction(() =>
        document.querySelector('#status').textContent.includes("mismatched snapshot for '三輪'"));
      assert.equal(await page.$eval(picker, el => el.value), 'Default');
      if (process.env.SCREEN_DIR) {
        await page.screenshot({ path: join(process.env.SCREEN_DIR, 'switch-error.png') });
      }
      await writeFile(index, 'active: A\nsnapshots: {A: a, a: b}');
      await page.reload({ waitUntil: 'networkidle2' });
      await page.waitForSelector('#configuration-warning', { visible: true });
      assert.match(await page.$eval('#configuration-warning', el => el.innerText),
        /Offline switching disabled.*configurations.yaml.*duplicate/);
      assert.equal(await page.$eval(picker, el => el.hidden), true);
      await page.waitForFunction(() => !!document.querySelector('#viewer').robot);
      if (process.env.SCREEN_DIR) {
        await page.screenshot({ path: join(process.env.SCREEN_DIR, 'index-warning.png') });
      }
      console.log('PASS switch cause, rollback, disabled picker and visible model');
    } finally {
      await writeFile(graph, saved);
      await writeFile(index, yaml);
    }
  }
  assert.deepEqual(errors, []);
} finally {
  await browser.close();
}
