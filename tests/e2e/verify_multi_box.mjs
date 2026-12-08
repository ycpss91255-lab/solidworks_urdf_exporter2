import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const [base, mode, screenshot] = process.argv.slice(2);
const link = 'fingertip_back_1';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
});
try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  await page.goto(base + '?lang=en', { waitUntil: 'networkidle2' });
  await page.waitForFunction(name => [...document.querySelectorAll('.joint .jname')]
    .some(e => e.textContent === name), {}, link);
  await page.evaluate(name => [...document.querySelectorAll('.joint .jname')]
    .find(e => e.textContent === name).click(), link);
  const selector = '#li_coll .cl-fmethod';
  await page.waitForSelector(selector);
  const methods = await page.$$eval(selector + ' option', options => options.map(o => o.value));
  const method = mode === 'before' ? 'auto' : 'multi-box';
  assert.equal(methods.includes('multi-box'), mode === 'after');
  await page.select(selector, method);
  assert.equal(await page.$('#li_coll .cl-fby'), null);
  if (mode === 'after') {
    const fit = page.waitForResponse(r => r.url().endsWith('/api/collision/fit'));
    const saved = page.waitForResponse(r => r.url().endsWith('/api/set_collision'));
    await page.click('#li_coll .cl-fgo');
    const response = await fit;
    assert.equal(response.ok(), true, await response.text());
    const { primitives } = await response.json();
    assert.ok(primitives.length > 0 && primitives.every(p => p.type === 'box'));
    assert.equal((await saved).ok(), true);
    await page.waitForFunction(name => {
      const linkObj = document.getElementById('viewer').robot?.links?.[name];
      return linkObj?.children.some(child => child.name === 'collision-primitives:' + name);
    }, {}, link);
  }
  await page.evaluate(() => document.querySelector('#li_coll').scrollIntoView({ block: 'end' }));
  await page.screenshot({ path: screenshot });
  console.log('PASS: ' + method);
} finally {
  await browser.close();
}
