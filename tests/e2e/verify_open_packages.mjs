// sh tests/e2e/verify_fixture.sh examples/fingertip 8386 verify_open_packages.mjs
import assert from 'node:assert/strict';
import { cp, mkdir } from 'node:fs/promises';
import { join } from 'node:path';
import puppeteer from 'puppeteer-core';

const work = process.env.SHOT_DIR;
const src = join(work, 'src');
const packages = ['arms/fingertip', 'direct', 'hands/fingertip'];
for (const name of [...packages, 'deep/group/hidden']) {
  await cp(join(work, 'fingertip'), join(src, name), { recursive: true });
}
await mkdir(join(src, 'empty'));

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1280, height: 800 });
  await page.goto(process.argv[2] + '/?lang=en');
  await page.waitForFunction(() => window.t && document.querySelector('#log')
    .textContent.includes(t('fit.ok')));
  await page.evaluate(() => document.querySelector('#fsbrowse').click());
  await page.waitForSelector('#fsmodal', { visible: true });
  async function enter(path) {
    await page.$eval('#fspath', (el, value) => { el.value = value; el.focus(); }, path);
    await page.keyboard.press('Enter');
  }
  async function folder() {
    await enter(src);
    await page.waitForSelector('#fslist [data-fsname="arms"]');
  }
  async function home() {
    await page.waitForFunction(() => document.querySelector('#fsup').disabled &&
      !document.querySelector('#fspath').value && !localStorage.getItem('sw2robot.fsdir') &&
      !document.querySelector('#fslist [data-fsname="arms"]') &&
      document.querySelector('#fslist [data-fsname]'));
  }
  await folder();
  if (process.argv[3]) await (await page.$('#fsmodal')).screenshot({ path: process.argv[3] });
  const names = await page.$$eval('#fslist [data-fsname]', rows => rows.map(r => r.dataset.fsname));
  assert.deepEqual(names, [...packages, 'arms', 'deep', 'empty', 'hands']);
  assert.equal(await page.$eval('#fslist', el => el.firstElementChild.textContent), 'Packages here');
  await enter('');
  await home();
  for (const [lang, button, heading] of [
    ['ja', 'ホーム', 'このフォルダー内のパッケージ'],
    ['zh-TW', '首頁', '此資料夾中的套件'],
    ['zh-CN', '主页', '此文件夹中的功能包'],
    ['en', 'Home', 'Packages here'],
  ]) {
    await page.select('#langbar', lang);
    await folder();
    assert.equal(await page.$eval('#fshome', el => el.textContent), button);
    assert.equal(await page.$eval('#fslist strong', el => el.textContent), heading);
    await page.click('#fshome');
    await home();
  }
  // Hold a real folder response until after Home has rendered.
  await folder();
  await page.evaluate(() => {
    const original = window.fetch;
    window.fetch = async (...args) => {
      if (!String(args[0]).startsWith('/api/fs?')) return original(...args);
      window.fetch = original;
      const response = await original(...args);
      const data = await response.json();
      return { json: () => new Promise(resolve => { window.releaseFolder = () => resolve(data); }) };
    };
  });
  await page.click('#fslist [data-fsname="empty"]');
  await page.waitForFunction(() => !!window.releaseFolder);
  await page.click('#fshome');
  await home();
  await page.evaluate(() => window.releaseFolder());
  assert.equal(await page.$eval('#fspath', el => el.value), '');
  console.log('PASS four locales and Home during a pending folder request');
  await folder();
  const target = 'hands/fingertip';
  const opened = page.waitForResponse(r => new URL(r.url()).pathname === '/api/open');
  await page.click('#fslist [data-fsname="' + target + '"]');
  const response = await opened;
  assert.equal(new URL(response.url()).searchParams.get('path'), join(src, target));
  assert.equal(response.status(), 200);
  assert.ok(!(await response.json()).error);
  await page.waitForSelector('#fsmodal', { hidden: true });
  console.log('PASS 3 packages at depths 1–2, depth 3 excluded, empty path, Home, one-click open');
} finally {
  await browser.close();
}
