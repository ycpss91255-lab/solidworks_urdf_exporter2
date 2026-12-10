import assert from 'node:assert/strict';
import { join } from 'node:path';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, phase = 'after'] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
});
try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 950 });
  page.on('dialog', dialog => dialog.accept());
  await waitForEditor(page, base + '?lang=en',
    () => document.querySelector('urdf-manipulator')?.robot);
  if (phase === 'before') {
    assert.equal(await page.$('#expcapturelog'), null);
  } else {
    assert.equal(await page.$eval('#expcapturelog', el => el.checked), false);
    await page.click('#expcapturelog');
    await page.$eval('#expros2', el => el.click());
    await page.waitForFunction(() => !document.querySelector('#expdownloadlog').hidden,
      { timeout: 90000 });
  }
  await (await page.$('#exportbox')).screenshot({
    path: join(process.env.SHOT_DIR || '/slot/artifacts', `export-log-${phase}.png`),
  });
  if (phase !== 'before') {
    const url = await page.$eval('#expdownloadlog', el => el.href);
    const result = await page.evaluate(async href => {
      const response = await fetch(href);
      const text = await response.text();
      return [response.status, text, (await fetch(href)).status];
    }, url);
    assert.equal(result[0], 200);
    assert.match(result[1], /Export complete: .*\.zip/);
    assert.equal(result[2], 404);
  }
  console.log(`Verified export log UI (${phase}).`);
} finally {
  await browser.close();
}
