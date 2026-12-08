// Step-3 check: the action log exports as readable text and as raw JSON.
//  - actionLogText() renders "+<sec>s  <label>" lines from the op() stream
//  - a real action (select) shows up with its readable label
//  - the ⤓ button downloads a .txt (click) and a .json (shift+click)
//  - no page errors
import puppeteer from 'puppeteer-core';

const BASE = process.argv[2] ?? 'http://localhost:8090';
const URL = BASE + (BASE.includes('?') ? '&' : '?') + 'lang=ja';
const CHROME = process.env.CHROME_PATH
  ?? 'C:/Program Files/Google/Chrome/Application/chrome.exe';
const EXTRA = (process.env.CHROME_ARGS ?? '').split(',').map(s => s.trim()).filter(Boolean);
const sleep = ms => new Promise(r => setTimeout(r, ms));
import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
let failures = 0;
const check = (n, ok, d = '') => {
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${n}${d ? '  -- ' + d : ''}`);
  if (!ok) failures++;
};

const browser = await puppeteer.launch({
  executablePath: CHROME, headless: 'new', args: ['--disable-gpu', ...EXTRA] });
const page = await browser.newPage();
const errs = [];
page.on('pageerror', e => errs.push(e.message.split('\n')[0]));

// route downloads to a temp dir so we can assert the files land
const dlDir = fs.mkdtempSync(path.join(os.tmpdir(), 'sw2log-'));
const client = await browser.target().createCDPSession();
await client.send('Browser.setDownloadBehavior', {
  behavior: 'allow', downloadPath: dlDir, eventsEnabled: true,
});

// Listen before the click so even a download that completes immediately is observed.
async function clickForDownload(extension, click) {
  const suffix = `-actions.${extension}`;
  const suggestedNames = [];
  let matchingDownload;
  let finish;
  const result = new Promise(resolve => { finish = resolve; });
  const began = event => {
    suggestedNames.push(event.suggestedFilename);
    if (event.suggestedFilename.endsWith(suffix)) matchingDownload = event;
  };
  const progressed = event => {
    if (event.guid !== matchingDownload?.guid) return;
    const name = matchingDownload.suggestedFilename;
    if (event.state === 'completed') {
      const file = event.filePath ?? path.join(dlDir, name);
      finish({ file, detail: name });
    } else if (event.state === 'canceled') {
      finish({ detail: `${name} was canceled` });
    }
  };

  client.on('Browser.downloadWillBegin', began);
  client.on('Browser.downloadProgress', progressed);
  const timer = setTimeout(() => {
    const detail = matchingDownload
      ? `${matchingDownload.suggestedFilename} started but did not complete`
      : `suggested filenames: ${suggestedNames.join(', ') || '(none)'}`;
    finish({ detail: `timed out waiting for ${suffix}; ${detail}` });
  }, 10000);

  try {
    await click();
    const { file, detail } = await result;
    const landed = !!file && fs.existsSync(file);
    check(`download: a .${extension} file landed`, landed, detail);
    return landed ? file : undefined;
  } finally {
    clearTimeout(timer);
    client.off('Browser.downloadWillBegin', began);
    client.off('Browser.downloadProgress', progressed);
  }
}

await page.goto(URL, { waitUntil: 'domcontentloaded', timeout: 60000 });
await page.waitForFunction(() => window.sw2robot, { timeout: 60000 });
// wait for the model itself, not a fixed delay: under software GL (CI) it can
// take longer than any guess, and viewer.robot is null until it is in
await page.waitForFunction(() => window.viewer?.robot, { timeout: 60000 });
await sleep(500);

// do a real, labelled action
const link = await page.evaluate(() => {
  const n = Object.keys(window.viewer.robot.links)[0];
  window.sw2robot.select(n);
  return n;
});

const txt = await page.evaluate(() => window.sw2robot.actionLogText());
check('actionLogText: renders "+<sec>s  <label>" lines',
      /\+\d+\.\d+s\s+\S/.test(txt), JSON.stringify(txt.split('\n')[0]));
check('actionLogText: includes the select action with its label',
      txt.includes('Select: ' + link), `link=${link}`);

const shouldDelayJson = process.env.E2E_DELAY_JSON_DOWNLOAD === '1';
if (shouldDelayJson) {
  await page.evaluate(() => {
    const button = document.querySelector('#savelog');
    // Simulate a JSON export that starts after the old snapshot deadline.
    button.addEventListener('click', function delayJson(event) {
      if (!event.shiftKey) return;
      event.stopImmediatePropagation();
      button.removeEventListener('click', delayJson, true);
      const deferred = new MouseEvent('click', event);
      setTimeout(() => button.dispatchEvent(deferred), 1000);
    }, true);
  });
}

// ⤓ click -> .txt, shift+click -> .json
await clickForDownload('txt', () => page.click('#savelog'));
const jf = await clickForDownload('json', async () => {
  await page.keyboard.down('Shift');
  try {
    await page.click('#savelog');
  } finally {
    await page.keyboard.up('Shift');
  }
});
if (jf) {
  const parsed = JSON.parse(fs.readFileSync(jf, 'utf8'));
  check('download: .json is the raw oplog array', Array.isArray(parsed)
        && parsed.some(o => o.op === 'select'), `entries=${parsed.length}`);
}

check('no page errors', errs.length === 0, errs.join(' | '));

await browser.close();
fs.rmSync(dlDir, { recursive: true, force: true });
console.log(failures ? `\n${failures} FAILURE(S)` : '\nALL PASS');
process.exit(failures ? 1 : 0);
