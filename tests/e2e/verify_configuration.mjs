// Run against a copy of the four-wheeler with wheel 2 suppressed in 三輪.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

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
  assert.deepEqual(errors, []);
} finally {
  await browser.close();
}
