import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = new URL(process.argv[2] ?? 'http://localhost:8090');
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: ['--disable-gpu', ...(process.env.CHROME_ARGS ?? '').split(',').map(s => s.trim()).filter(Boolean)],
});

try {
  const page = await browser.newPage();
  await page.setViewport({width: 1440, height: 900});
  const blocked = new Set();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.setRequestInterception(true);
  page.on('request', request => {
    const url = new URL(request.url());
    if (url.origin === base.origin || ['data:', 'blob:'].includes(url.protocol)) {
      return request.continue();
    }
    blocked.add(url.href);
    return request.abort('internetdisconnected');
  });
  await page.evaluateOnNewDocument(() => {
    document.addEventListener('geometry-loaded', event => {
      if (event.target.id === 'viewer') window.editorGeometryLoaded = true;
    }, {capture: true});
  });
  await page.goto(base.href, {waitUntil: 'domcontentloaded'});
  try {
    await page.waitForFunction(() => {
      const robot = document.querySelector('#viewer')?.robot;
      return window.editorGeometryLoaded && Object.keys(robot?.links ?? {}).length > 0;
    }, {timeout: 30000});
  } catch (error) {
    throw new Error('Robot did not load with external network blocked. ' +
      JSON.stringify({blocked: [...blocked], errors}), {cause: error});
  }
  assert.deepEqual([...blocked], [], 'Editor attempted external requests');
  assert.deepEqual(errors, [], 'Editor raised browser errors');
  if (process.argv[3]) await page.screenshot({path: process.argv[3]});
  console.log('PASS robot geometry loads with external network blocked');
} finally {
  await browser.close();
}
