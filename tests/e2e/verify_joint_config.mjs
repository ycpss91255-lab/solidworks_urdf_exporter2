// Prepare the package with python tests/e2e/joint_config_fixture.py <package>.
// Serve it with python -m sw2robot.editor.webserver <package> --port 18401 --no-browser.
// Run with node tests/e2e/verify_joint_config.mjs [URL] [screenshot.png] [zh-TW.png] [reset-shot-dir].
// Set CHROME_PATH to a Chrome or Chromium executable. CHROME_ARGS is optional.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const url = process.argv[2] ?? 'http://127.0.0.1:18401';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1500, height: 900 },
});
try {
  const page = await browser.newPage();
  await page.goto(url + '?lang=en', { waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => document.querySelector('urdf-manipulator')?.robot);
  await page.waitForSelector('#joint-config-button', { visible: true });
  assert.match(await page.$eval('#joint-config-button', el => el.textContent), /Closed/);
  await page.click('#joint-config-button');
  await page.waitForSelector('#joint-config-save:enabled');
  assert.equal(await page.$eval('#joint-config-scope', el => el.value), 'override');
  assert.match(await page.$eval('#joint-config-yaml', el => el.value), /closed_base/);
  assert.equal(await page.$eval('#joint-config-from', el => el.value), 'Old');
  assert.equal(await page.$eval('#joint-config-to', el => el.value), 'Open');
  await page.click('#joint-config-dialog summary');
  if (process.argv[3]) await page.screenshot({ path: process.argv[3] });

  async function submit(selector) {
    const response = page.waitForResponse(r => r.url().endsWith('/api/joint_config')
      && r.request().method() === 'POST');
    await page.click(selector);
    const result = await response;
    assert.equal(result.status(), 200, await result.text());
    await page.waitForFunction(() => document.querySelector('#joint-config-message')
      .textContent.includes('saved'));
    await page.waitForSelector('#joint-config-save:enabled');
    return result.json();
  }
  const reassigned = await submit('#joint-config-move');
  assert.deepEqual(reassigned.orphans, []);
  assert.deepEqual(reassigned.sections, ['Closed', 'Open']);

  await page.select('#joint-config-scope', 'shared');
  assert.match(await page.$eval('#joint-config-yaml', el => el.value), /shared_base/);
  await page.$eval('#joint-config-yaml', el => {
    el.value = el.value.replace('shared_base', 'edited_shared');
  });
  assert.equal((await submit('#joint-config-save')).shared.root_link_name, 'edited_shared');

  await page.select('#joint-config-scope', 'override');
  await page.$eval('#joint-config-yaml', el => { el.value = 'root_link_name: edited_closed'; });
  const updated = await submit('#joint-config-save');
  assert.equal(updated.effective.root_link_name, 'edited_closed');
  assert.equal(updated.shared.root_link_name, 'edited_shared');
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.waitForSelector('#joint-config-button', { visible: true });
  await page.click('#joint-config-button');
  await page.waitForSelector('#joint-config-save:enabled');
  assert.match(await page.$eval('#joint-config-yaml', el => el.value), /edited_closed/);
  console.log('PASS active configuration, layer edits, orphan recovery, reload persistence');

  const endpoint = url + '/api/joint_config';
  const beforeInvalid = await (await fetch(endpoint)).json();
  const rejected = await fetch(endpoint, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      configuration: 'Closed', scope: 'override', revision: beforeInvalid.revision,
      yaml: 'density: [1, 2]',
    }),
  });
  assert.equal(rejected.status, 400);
  assert.match((await rejected.json()).error, /rebuild failed/);
  const restored = await (await fetch(endpoint)).json();
  assert.equal(restored.revision, beforeInvalid.revision);
  const info = await (await fetch(url + '/api/info')).json();
  assert.match(await (await fetch(url + info.urdf)).text(), /name="edited_closed"/);
  console.log('PASS rebuild failure restores configuration and URDF');
  const resetShots = process.argv[5];
  const dialog = await page.$('#joint-config-dialog');
  const reset = '#joint-config-reset';
  await page.waitForSelector(reset + ':enabled', { visible: true });
  if (resetShots) await dialog.screenshot({ path: resetShots + '/joint-config-before.png' });
  const cleared = await submit(reset);
  assert.ok(!cleared.sections.includes('Closed'));
  assert.equal(cleared.effective.root_link_name, 'edited_shared');
  assert.equal(await page.$eval('#joint-config-yaml', el => el.value.trim()), '');
  await page.waitForSelector(reset + ':disabled', { visible: true });
  if (resetShots) await dialog.screenshot({ path: resetShots + '/joint-config-after.png' });
  console.log('PASS joint configuration reset restores shared defaults');
  for (const [lang, label, save] of [
    ['zh-TW', '關節組態', '儲存設定'],
    ['zh-CN', '关节配置', '保存设置'],
  ]) {
    await page.goto(url + '?lang=' + lang, { waitUntil: 'domcontentloaded' });
    await page.waitForSelector('#joint-config-button', { visible: true });
    assert.match(await page.$eval('#joint-config-button', el => el.textContent), new RegExp(label));
    await page.click('#joint-config-button');
    await page.waitForSelector('#joint-config-save:enabled');
    assert.equal(await page.$eval('#joint-config-save', el => el.textContent), save);
    if (lang === 'zh-TW' && process.argv[4]) {
      await page.screenshot({ path: process.argv[4] });
    }
  }
  console.log('PASS joint configuration translations');
} finally {
  await browser.close();
}
