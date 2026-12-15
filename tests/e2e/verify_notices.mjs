// Run with verify_fixture.sh on examples/fingertip. Optional screenshot prefix.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, prefix] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
try {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.setViewport({width: 1440, height: 960});
  await waitForEditor(page, base + '/?lang=zh-TW', () =>
    window.sw2robot?.dump().links && !window.sw2robot.dump().coverPresent
    && document.querySelector('#default-actuator-diagnostics li')
    && document.querySelector('#masschip').offsetWidth > 0);
  const size = () => page.$eval('#viewer', el => [el.offsetWidth, el.offsetHeight]);
  const original = await size();
  console.log('fingertip viewer (px)', original);
  const shot = async name => {
    if (prefix) await page.screenshot({path: prefix + '-' + name + '.png'});
  };
  await shot('closed');
  const pill = '#notice-pill';
  const pop = '#notices';
  assert.ok(await page.$('#viewwrap ' + pill), 'floating notice pill in the 3D view');
  assert.equal(await page.$$eval('#panel #cad-source-status, #panel [id$="-diagnostics"]',
    nodes => nodes.length), 0);
  const open = async () => {
    await page.click(pill);
    await page.waitForSelector(pop, {visible: true});
    assert.deepEqual(await size(), original);
  };
  const closed = async () => {
    assert.equal(await page.$eval(pop, el => el.hidden), true);
    assert.deepEqual(await size(), original);
  };
  await closed();
  await page.hover(pill);
  assert.deepEqual(await page.$eval(pill, el => {
    const box = el.getBoundingClientRect();
    const view = document.querySelector('#viewer').getBoundingClientRect();
    return [box.height, view.right - box.right, view.bottom - box.bottom];
  }), [28, 14, 14]);
  await open();
  await shot('open');
  await page.click('#default-actuator-diagnostics button');
  await closed();
  await page.waitForSelector('.jp-phys[data-key="effort"]', {visible: true});
  await open();
  await page.click('#notice-mass button');
  await closed();
  await page.waitForSelector('#masslist', {visible: true});
  await page.reload({waitUntil: 'domcontentloaded'});
  await page.waitForSelector('#default-actuator-diagnostics li');
  await page.waitForFunction(() => document.querySelector('#masschip').offsetWidth > 0);
  await page.evaluate(async () => {
    const { showCadSource } = await import('/cad-source.js');
    const { showExportDiagnostics, showExportChecks } = await import('/notices.js');
    showCadSource({status: 'package_unavailable', mounts: {
      arm: {status: 'no_manifest', package: '腕', changes: [], searched: ['/example']},
    }});
    const diagnostics = {
      dropped_hidden_components: [null, {}, {subassembly_path: '腕', name: '<cover>'}],
      default_actuator_limits: [{joint: 'missing'}, {joint: 'bad', limits: {effort: NaN}}],
    };
    showExportDiagnostics(diagnostics);
    showExportDiagnostics(diagnostics);
    showExportChecks(['Dropped-geometry check skipped on export: test']);
  });
  await open();
  for (const [lang, title, go] of [
    ['en', 'Notices', 'Go to'], ['ja', '通知', '移動'],
    ['zh-CN', '通知', '前往'], ['zh-TW', '通知', '前往'],
  ]) {
    await page.select('#langbar', lang);
    assert.equal(await page.$eval(pill, el => el.title), title);
    assert.equal(await page.$eval('#hidden-export-diagnostics button', el => el.textContent), go);
    assert.deepEqual(await page.$$eval('#notice-pill [data-count]:not([hidden])',
      els => els.map(el => el.dataset.count)), ['1', '2', '1']);
    assert.deepEqual(await size(), original);
  }
  await page.click('#notice-cad button');
  await page.waitForSelector('#cad-source-status summary', {visible: true});
  await page.click('#hidden-export-diagnostics button');
  await page.waitForSelector('#hidden-export-diagnostics small', {visible: true});
  assert.equal(await page.$eval('#hidden-export-diagnostics small', el => el.innerText), '腕/<cover>');
  await page.click('#notice-checks button');
  await page.waitForSelector('#notice-checks small', {visible: true});
  await page.keyboard.press('Escape');
  await closed();
  await open();
  await page.click('#title');
  await closed();
  await open();
  await page.evaluate(async () => {
    const { showCadSource } = await import('/cad-source.js');
    const { showExportDiagnostics, showExportChecks } = await import('/notices.js');
    const { updateMassChip } = await import('/mass-editor.js');
    showCadSource({status: 'unchanged', changes: []});
    showExportChecks([]);
    showExportDiagnostics(null);
    updateMassChip({urdf_masses: {base: 1}, default_mass_links: []});
  });
  await closed();
  assert.equal(await page.$eval(pill, el => el.hidden), true);
  assert.deepEqual(errors, []);
  console.log('PASS notices, four languages, actions, malformed data, dismissal, empty state, 0 px resize');
} finally {
  await browser.close();
}
