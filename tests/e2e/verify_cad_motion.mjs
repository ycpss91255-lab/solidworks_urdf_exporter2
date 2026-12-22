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
  page.on('dialog', dialog => dialog.accept());
  const settled = () => page.waitForFunction(() => {
    const viewer = document.querySelector('urdf-manipulator');
    return !!viewer?.robot && getComputedStyle(document.querySelector('#loadbar')).display === 'none';
  }, { timeout: 60000 });
  await page.goto(base + '?lang=en', { waitUntil: 'domcontentloaded' });
  await settled();
  await page.waitForSelector('#cadmotionbtn:enabled', { timeout: 10000 });
  await page.click('#cadmotionbtn');
  const panel = '#cadmotionpanel';
  const solving = panel + ' select[data-kind="solving"]:not([data-top-level])';
  const topLevel = panel + ' select[data-top-level]';
  const rotation = panel + ' select[data-kind="lock_rotation"]';
  const lockAll = panel + ' button[data-action="lock_all_concentric"]';
  await page.waitForSelector(solving);
  await page.waitForSelector(rotation);
  const options = selector => page.$eval(selector, e => Array.from(e.options, o => o.text));
  assert.deepEqual(await options(topLevel), ['Normal solving', 'Rigid']);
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
  const jointTypes = () => page.evaluate(async () => {
    const { urdf } = await fetch('/api/info').then(response => response.json());
    const xml = await fetch(urdf, { cache: 'no-store' }).then(response => response.text());
    return [...new DOMParser().parseFromString(xml, 'application/xml').querySelectorAll('joint')]
      .map(joint => joint.getAttribute('type'));
  });
  assert.ok((await jointTypes()).some(type => type !== 'fixed'));
  await choose(topLevel, 'rigid', 'override');
  const rigidTypes = await jointTypes();
  assert.ok(rigidTypes.length && rigidTypes.every(type => type === 'fixed'));
  await choose(topLevel, '', 'cad');
  assert.ok((await jointTypes()).some(type => type !== 'fixed'));
  await choose(topLevel, 'rigid', 'override');
  const bulkResponse = page.waitForResponse(r => r.url().endsWith('/api/cad_motion')
    && r.request().method() === 'POST');
  await page.click(lockAll);
  assert.equal((await bulkResponse).status(), 200);
  await page.waitForFunction(selector => {
    const inputs = [...document.querySelectorAll(selector)];
    return inputs.length && inputs.every(input => input.value === 'true'
      && input.dataset.source === 'override' && input.matches(':enabled'));
  }, {}, rotation);
  await settled();
  if (output) await page.screenshot({ path: output + '/after.png' });
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.waitForSelector('#cadmotionbtn:enabled');
  await page.click('#cadmotionbtn');
  await page.waitForSelector(solving);
  assert.equal(await page.$eval(topLevel, e => e.value), 'rigid');
  assert.equal(await page.$eval(rotation, e => e.value), 'true');
  await choose(solving, 'rigid', 'override');
  for (const [kind, selector] of [
    ['lock_rotation', rotation], ['solving', solving + ', ' + topLevel],
  ]) {
    const reset = panel + ' button[data-action="reset_' + kind + '"]';
    assert.ok(await page.$(reset), 'Missing section reset for ' + kind);
    const response = page.waitForResponse(r => r.url().endsWith('/api/cad_motion')
      && r.request().method() === 'POST');
    await page.click(reset);
    assert.equal((await response).status(), 200);
    await page.waitForFunction(s => [...document.querySelectorAll(s)].every(
      input => input.value === '' && input.dataset.source === 'cad' && input.matches(':enabled')
    ), {}, selector);
  }
  await settled();
  if (output) await page.screenshot({ path: output + '/reset.png' });
  assert.ok((await jointTypes()).some(type => type !== 'fixed'));
  await choose(solving, 'rigid', 'override');
  await choose(rotation, 'false', 'override');
  await choose(rotation, '', 'cad');
  await choose(solving, '', 'cad');
  const stored = await page.evaluate(async () => {
    const response = await fetch('/api/cad_motion', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ kind: 'solving', key: '', value: 'flexible' }),
    });
    return response.json();
  });
  assert.equal(stored.effective, 'flexible');
  assert.equal(stored.source, 'override');
  for (const [lang, expected] of Object.entries({
    'zh-TW': ['沿用 CAD', '剛性', '彈性', '已鎖定（固定配合）', '自由旋轉'],
    'zh-CN': ['沿用 CAD', '刚性', '柔性', '已锁定（固定配合）', '自由旋转'],
  })) {
    await page.goto(base + '?lang=' + lang, { waitUntil: 'domcontentloaded' });
    await page.waitForSelector('#cadmotionbtn:enabled');
    await page.click('#cadmotionbtn');
    await page.waitForSelector(solving);
    const solveOptions = await options(solving);
    const lockOptions = await options(rotation);
    const [normal, bulk] = lang === 'zh-TW'
      ? ['一般求解', '鎖定所有同心結合的旋轉']
      : ['常规求解', '锁定所有同心配合的旋转'];
    assert.deepEqual(await options(topLevel), [normal, expected[1]]);
    assert.deepEqual(await page.$eval(topLevel, e => ({
      value: e.value,
      source: e.parentElement.querySelector('small').textContent,
    })), { value: '', source: normal });
    assert.equal(await page.$eval(lockAll, e => e.textContent), bulk);
    assert.equal(lockOptions[0], solveOptions[0]);
    assert.deepEqual([...solveOptions, ...lockOptions.slice(1)], expected);
  }
  console.log('PASS CAD motion controls, persistence, reset, zh-TW and zh-CN');
} finally {
  await browser.close();
}
