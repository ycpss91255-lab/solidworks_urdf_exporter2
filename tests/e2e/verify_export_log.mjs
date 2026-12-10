import assert from 'node:assert/strict';
import { mkdtemp, readFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, phase = 'after'] = process.argv.slice(2);
const downloads = await mkdtemp(join(tmpdir(), 'sw2robot-export-log-'));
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
    const client = await browser.target().createCDPSession();
    await client.send('Browser.setDownloadBehavior', {
      behavior: 'allow', downloadPath: downloads, eventsEnabled: true,
    });
    let logId;
    client.on('Browser.downloadWillBegin', event => {
      if (event.url === url && event.suggestedFilename === 'export.log') logId = event.guid;
    });
    const completed = new Promise(resolve => {
      client.on('Browser.downloadProgress', event => {
        if (event.guid === logId && event.state !== 'inProgress') resolve(event.state);
      });
    });
    await page.click('#expdownloadlog');
    let timeout;
    try {
      const state = await Promise.race([completed, new Promise((_, reject) => {
        timeout = setTimeout(() => reject(new Error('Export log download timed out')), 15000);
      })]);
      assert.equal(state, 'completed');
    } finally {
      clearTimeout(timeout);
    }
    assert.match(await readFile(join(downloads, 'export.log'), 'utf8'), /Export complete: .*\.zip/);
    await page.waitForFunction(() => document.querySelector('#expdownloadlog').hidden);
    assert.equal(await page.evaluate(async href => (await fetch(href)).status, url), 404);
  }
  console.log(`Verified export log UI (${phase}).`);
} finally {
  await browser.close();
  await rm(downloads, { recursive: true, force: true });
}
