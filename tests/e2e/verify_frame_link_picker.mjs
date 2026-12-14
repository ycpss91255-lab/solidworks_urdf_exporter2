// Run against a --no-browser editor serving a temporary copy of
// examples/fingertip with coordinate systems MountA, MountB and MountC.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const [url, screenshot, afterReset] = process.argv.slice(2);
const chromePath = process.env.CHROME_PATH;
assert.ok(chromePath, 'Set CHROME_PATH to a Chromium executable');
const chromeArgs = (process.env.CHROME_ARGS ?? '').split(',')
  .map(arg => arg.trim()).filter(Boolean);
const browser = await puppeteer.launch({
  executablePath: chromePath,
  args: ['--no-sandbox', ...chromeArgs],
});
try {
  const page = await browser.newPage();
  page.on('dialog', dialog => dialog.accept());
  await page.setViewport({ width: 1500, height: 950 });
  await page.goto(url + '?lang=en', { waitUntil: 'networkidle2' });
  await page.waitForFunction(() => !!document.querySelector('urdf-manipulator')?.robot);
  if (process.env.FRAME_PICKER_BEFORE) {
    await page.screenshot({ path: process.env.FRAME_PICKER_BEFORE });
  }
  assert.ok(await page.$('#frame-link-picker'), 'the CAD frame link picker is available');
  await page.click('#frame-link-picker summary');
  await page.waitForSelector('[data-frame-name="MountA"]');
  for (const [language, expected] of [
    ['zh-TW', '套用並重建'], ['zh-CN', '应用并重建'], ['en', 'Apply and rebuild'],
  ]) {
    await page.evaluate(lang => window.setLang(lang), language);
    assert.equal(await page.$eval('#frame-link-apply', button => button.textContent), expected);
  }
  await page.click('#frame-link-all');
  assert.equal(await page.$$eval('#frame-link-rows input:checked', boxes => boxes.length), 3);
  await page.type('#frame-link-search', 'mountb');
  assert.deepEqual(await page.$$eval('[data-frame-name]', rows =>
    rows.map(row => row.dataset.frameName)), ['MountB']);
  await page.$eval('#frame-link-search', input => {
    input.value = '';
    input.dispatchEvent(new Event('input'));
  });
  await page.click('#frame-link-none');
  await page.click('[data-frame-name="MountA"] input');
  await page.click('[data-frame-name="MountB"] input');

  async function apply(expected) {
    const response = page.waitForResponse(res =>
      ['/api/frame_links', '/api/reset_overrides'].includes(new URL(res.url()).pathname)
      && res.request().method() === 'POST');
    await page.click('#frame-link-apply');
    const result = await response;
    assert.ok(result.ok(), await result.text());
    const frames = await page.evaluate(async () => {
      const info = await (await fetch('/api/info')).json();
      const urdf = await (await fetch(info.urdf, { cache: 'no-store' })).text();
      const doc = new DOMParser().parseFromString(urdf, 'application/xml');
      return [...doc.querySelectorAll('link')].flatMap(link =>
        [...link.childNodes].filter(node => node.nodeType === Node.COMMENT_NODE)
          .map(node => node.data.trim())
          .filter(comment => comment.startsWith('sw2robot-cad-frame: '))
          .map(comment => JSON.parse(comment.slice('sw2robot-cad-frame: '.length)))).sort();
    });
    assert.deepEqual(frames, expected);
    await page.waitForFunction(() => !document.querySelector('#frame-link-apply').disabled);
  }

  await apply(['MountA', 'MountB']);
  await page.waitForFunction(() => !!document.querySelector('urdf-manipulator')?.robot?.links.MountB);
  await page.click('[data-frame-name="MountB"] button');
  assert.equal(await page.$eval('[data-frame-name="MountB"] button', button =>
    button.getAttribute('aria-pressed')), 'true');
  if (screenshot && !afterReset) await page.screenshot({ path: screenshot });
  const duringReload = await page.evaluate(() => new Promise(resolve => {
    const viewer = document.querySelector('urdf-manipulator');
    viewer.addEventListener('urdf-change', () => {
      const preview = document.querySelector('[data-frame-name="MountB"] button');
      resolve(preview.getAttribute('aria-pressed'));
    }, { once: true });
    viewer.urdf = viewer.urdf + '&preview-regression=1';
  }));
  assert.equal(duringReload, 'false', 'the highlight clears when a viewer reload starts');
  await page.waitForFunction(() => !!document.querySelector('urdf-manipulator')?.robot?.links.MountB);
  assert.equal(await page.$eval('[data-frame-name="MountB"] button', button =>
    button.getAttribute('aria-pressed')), 'false', 'the replacement robot has no stale highlight');
  console.log('PASS: the CAD frame highlight clears at viewer reload and stays clear');
  const resetC = '[data-frame-name="MountC"] .frame-link-row-reset';
  assert.ok(await page.$(resetC), 'each CAD frame has a reset to its default');
  await page.click(resetC);
  assert.equal(await page.$eval('[data-frame-name="MountC"] input', box => box.checked), true);
  await apply(['MountA', 'MountB', 'MountC']);
  await page.click('[data-frame-name="MountC"] input');
  await apply(['MountA', 'MountB']);
  if (afterReset) await page.screenshot({ path: screenshot });
  const [resetResponse] = await Promise.all([
    page.waitForResponse(res => res.url().endsWith('/api/reset_overrides')),
    page.click('#frame-link-reset'),
  ]);
  assert.ok(resetResponse.ok());
  await page.waitForFunction(() =>
    [...document.querySelectorAll('#frame-link-rows input')].every(box => box.checked));
  await page.waitForFunction(() => !!document.querySelector('urdf-manipulator')?.robot?.links.MountC);
  if (afterReset) await page.screenshot({ path: afterReset });
  await page.click('[data-frame-name="MountC"] input');
  await page.click('[data-frame-name="MountA"] input');
  await page.click('[data-frame-name="MountB"] input');
  await apply([]);
  console.log('PASS: selecting two CAD frames exports exactly those two links and clearing them removes both');
} finally {
  await browser.close();
}
