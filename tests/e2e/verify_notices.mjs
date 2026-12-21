// Run with verify_fixture.sh on examples/fingertip. Optional screenshot prefix.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, prefix] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
async function verifyNotices(available) {
  const page = await browser.newPage();
  await page.setRequestInterception(true);
  page.on('request', request => {
    if (new URL(request.url()).pathname !== '/api/version') return request.continue();
    return request.respond({
      contentType: 'application/json',
      body: JSON.stringify({
        current: '0.5.18', latest: available ? '0.5.19' : '0.5.18',
        update_available: available, frozen: false, html_url: base + '/release-notes',
      }),
    });
  });
  const versionReady = () => page.waitForFunction(() =>
    document.querySelector('#verChip').textContent.includes('0.5.18'));
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.setViewport({width: 1440, height: 960});
  await waitForEditor(page, base + '/?lang=en', () =>
    window.sw2robot?.dump().links && !window.sw2robot.dump().coverPresent
    && document.querySelector('#default-actuator-diagnostics li')
    && document.querySelector('#masschip').offsetWidth > 0);
  const size = () => page.$eval('#viewer', el => [el.offsetWidth, el.offsetHeight]);
  await versionReady();
  const bar = await page.$eval('#updateBar', el => el.offsetHeight);
  assert.equal(bar > 0, available);
  console.log('update bar (px)', bar);
  const original = await size();
  // The release banner occupies a row whose height depends on system fonts.
  assert.deepEqual(original, [1069, 960 - bar]);
  console.log('fingertip viewer (px)', original);
  const shot = async name => {
    if (prefix) await page.screenshot({path: prefix + (available ? '-update-' : '-') + name + '.png'});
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
  const joint = '#joints .joint:has(.jtypesel.t-revolute)';
  await page.hover(joint);
  // Chromium versions serialize the outline shorthand in different orders.
  assert.deepEqual(await page.$eval(joint, row => {
    const style = getComputedStyle(row);
    return [style.outlineWidth, style.outlineStyle, style.outlineColor];
  }), ['1px', 'solid', 'rgb(255, 233, 61)']);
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
  await versionReady();
  await page.waitForFunction(() => window.sw2robot?.dump().links
    && !window.sw2robot.dump().coverPresent && document.querySelector('#default-actuator-diagnostics li')
    && document.querySelector('#masschip').offsetWidth > 0);
  await page.evaluate(async () => {
    const { showCadSource } = await import('/cad-source.js');
    const { showExportDiagnostics, resetExportChecks } = await import('/notices.js');
    showCadSource({status: 'package_unavailable', mounts: {
      arm: {status: 'no_manifest', package: '腕', changes: [], searched: ['/example']},
    }});
    const diagnostics = {
      dropped_hidden_components: [null, {}, {subassembly_path: '腕', name: '<cover>'}],
      default_actuator_limits: [{joint: 'missing'}, {joint: 'bad', limits: {effort: NaN}}],
    };
    showExportDiagnostics(diagnostics);
    showExportDiagnostics(diagnostics);
    const finish = resetExportChecks();
    finish([{kind: 'skipped', message: 'Dropped-geometry check skipped on export: test'}]);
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
  assert.match(await page.$eval('#hidden-export-diagnostics li', el => el.innerText), /腕\/<cover>.*keep_hidden/s);
  assert.match(await page.$eval('#hidden-export-diagnostics small', el => el.innerText), /改名或移除/);
  await page.click('#notice-checks button');
  await page.waitForSelector('#notice-checks small', {visible: true});
  await page.evaluate(async () => {
    const { showMountChecks } = await import('/notices.js');
    showMountChecks([{name: '腕', mount: {cad_source_check_skipped: true}},
      {name: 'ok', mount: {cad_source_check_skipped: false}}, {name: 'unset'}]);
  });
  assert.equal(await page.$$eval('#notice-mounts li', items => items.length), 1);
  await page.click('#notice-mounts button');
  await page.waitForSelector('#notice-mounts small', {visible: true});
  assert.match(await page.$eval('#notice-mounts small', el => el.innerText), /work_dir/);
  await page.keyboard.press('Escape');
  await closed();
  await open();
  await page.click('#title');
  await closed();
  await open();
  await page.evaluate(async () => {
    const { showExportDiagnostics } = await import('/notices.js');
    showExportDiagnostics({default_actuator_limits: [{joint: '不存在', limits: {velocity: 1}}]});
  });
  await page.click('#default-actuator-diagnostics button');
  await page.waitForSelector('#default-actuator-diagnostics small', {visible: true});
  assert.match(await page.$eval('#default-actuator-diagnostics small', el => el.innerText), /此視圖無此關節.*改名或移除/);
  await page.evaluate(async () => {
    const { showCadSource } = await import('/cad-source.js');
    const { showExportDiagnostics, resetExportChecks } = await import('/notices.js');
    const { updateMassChip } = await import('/mass-editor.js');
    showCadSource({status: 'unchanged', changes: []});
    const late = resetExportChecks();
    const next = resetExportChecks();
    next([{kind: 'missing', message: 'Geometry missing from export: sample'}]);
    late([{kind: 'skipped', message: 'stale'}]);
    if (document.querySelector('#notice-checks small').textContent !== 'Geometry missing from export: sample') {
      throw new Error('Late export replaced the current diagnostic');
    }
    resetExportChecks();
    showExportDiagnostics(null);
    updateMassChip({urdf_masses: {base: 1}, default_mass_links: []});
  });
  await closed();
  assert.equal(await page.$eval(pill, el => el.hidden), true);
  await page.evaluate(async () => {
    const { resetExportChecks } = await import('/notices.js');
    const { refreshHistory } = await import('/root-frame.js');
    const late = resetExportChecks();
    await refreshHistory();
    late([{kind: 'missing', message: 'before edit'}]);
  });
  assert.equal(await page.$eval('#notice-checks', el => el.hidden), true);
  await page.evaluate(async () => {
    const { resetExportChecks } = await import('/notices.js');
    const late = resetExportChecks();
    document.getElementById('clearview').click();
    late([{kind: 'skipped', message: 'stale'}]);
  });
  assert.equal(await page.$eval(pill, el => el.hidden), true);
  assert.deepEqual(errors, []);
  console.log('PASS notices, four languages, actions, malformed data, dismissal, empty state, 0 px resize');
  await page.close();
}

try {
  await verifyNotices(false);
  await verifyNotices(true);
} finally {
  await browser.close();
}
