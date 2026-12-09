// Run against a disposable copy of examples/jefy, served with --no-browser.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://127.0.0.1:8093';
const output = process.argv[3];
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
  defaultViewport: { width: 1600, height: 1000 },
});
try {
  const page = await browser.newPage();
  const settled = () => page.waitForFunction(() => {
    const viewer = document.querySelector('urdf-manipulator');
    return !!viewer?.robot && getComputedStyle(document.querySelector('#loadbar')).display === 'none';
  }, { timeout: 60000 });
  await page.goto(base + '?lang=en', { waitUntil: 'domcontentloaded' });
  await settled();
  await page.waitForSelector('#cadmotionbtn:enabled', { timeout: 10000 });
  await page.click('#cadmotionbtn');
  const panel = '#cadmotionpanel';
  const solving = panel + ' select[data-kind="solving"]';
  const rotation = panel + ' select[data-kind="lock_rotation"]';
  await page.waitForSelector(solving);
  await page.waitForSelector(rotation);
  if (output) await page.screenshot({ path: output + '/before.png' });
  async function choose(selector, value, source) {
    await page.waitForSelector(selector + ':enabled');
    const response = page.waitForResponse(r => r.url().endsWith('/api/cad_motion')
      && r.request().method() === 'POST');
    await page.select(selector, value);
    assert.equal((await response).status(), 200);
    await page.waitForFunction((s, v, expected) => {
      const input = document.querySelector(s);
      return input?.value === v && input.dataset.source === expected && !input.disabled;
    }, {}, selector, value, source);
  }
  await choose(solving, 'rigid', 'override');
  await choose(rotation, 'true', 'override');
  await settled();
  if (output) await page.screenshot({ path: output + '/after.png' });
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.waitForSelector('#cadmotionbtn:enabled');
  await page.click('#cadmotionbtn');
  await page.waitForSelector(solving);
  assert.equal(await page.$eval(solving, e => e.value), 'rigid');
  assert.equal(await page.$eval(rotation, e => e.value), 'true');
  await choose(rotation, '', 'cad');
  await choose(solving, '', 'cad');
  for (const [lang, expected] of Object.entries({
    'zh-TW': ['沿用 CAD', '剛性', '彈性', '已鎖定', '自由旋轉'],
    'zh-CN': ['沿用 CAD', '刚性', '柔性', '已锁定', '自由旋转'],
  })) {
    await page.goto(base + '?lang=' + lang, { waitUntil: 'domcontentloaded' });
    await page.waitForSelector('#cadmotionbtn:enabled');
    await page.click('#cadmotionbtn');
    await page.waitForSelector(solving);
    const options = selector => page.$eval(selector, e => Array.from(e.options, o => o.text));
    const solveOptions = await options(solving);
    const lockOptions = await options(rotation);
    assert.equal(lockOptions[0], solveOptions[0]);
    assert.deepEqual([...solveOptions, ...lockOptions.slice(1)], expected);
  }
  console.log('PASS CAD motion controls, persistence, reset, zh-TW and zh-CN');
} finally {
  await browser.close();
}
