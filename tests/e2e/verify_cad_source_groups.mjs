// Run against a built copy of examples/jefy with the editor E2E toolkit.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const [base = 'http://localhost:8090', screenshotPrefix] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});

try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  await page.evaluateOnNewDocument(() => localStorage.setItem('sw2robot.lang', 'en'));
  await page.goto(base, { waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => document.getElementById('viewer')?.robot);

  // Jefy has two instances each of the left and right leg subassemblies.
  // Supply a synthetic source check for those mounts without modifying the CAD.
  const mounts = {};
  for (const side of ['left', 'right']) {
    for (const position of ['front', 'rear']) {
      mounts[position + '_' + side] = {
        package: 'leg_' + side + '_krs', status: 'unchanged', changes: [],
      };
    }
  }
  const render = report => page.evaluate(async report => {
    const { showCadSource } = await import('/cad-source.js');
    showCadSource(report);
  }, report);
  const report = { status: 'unchanged', changes: [], mounts };
  await render(report);

  const panel = await page.$('#cad-source-status');
  const rows = await page.$eval('#cad-source-status > ul', list => list.childElementCount);
  console.log('Jefy CAD source top-level rows: ' + rows);
  if (screenshotPrefix) await panel.screenshot({ path: screenshotPrefix + '-en.png' });
  assert.equal(rows, 2, 'one top-level row per child package');

  const state = () => page.$$eval('#cad-source-status details', groups => groups.map(group => ({
    open: group.open, summary: group.querySelector('summary').textContent,
  })));
  const locales = {
    en: '2 instances',
    ja: '2 インスタンス',
    'zh-TW': '2 個實例',
    'zh-CN': '2 个实例',
  };
  for (const [lang, count] of Object.entries(locales)) {
    await page.evaluate(lang => window.setLang(lang), lang);
    const groups = await state();
    assert.equal(groups.length, 2);
    assert.ok(groups.every(group => !group.open && group.summary.includes(count)));
    if (screenshotPrefix) await panel.screenshot({ path: screenshotPrefix + '-' + lang + '.png' });
  }
  await page.evaluate(() => window.setLang('en'));
  await page.click('#cad-source-status summary');
  assert.equal((await state())[0].open, true);
  assert.match(await panel.evaluate(node => node.innerText), /front_left[\s\S]*rear_left/);

  for (const [status, file] of [
    ['changed', 'changed'],
    ['changed', 'missing'],
    ['source_unavailable', 'unreadable'],
    ['no_manifest', null],
  ]) {
    const changes = file ? [{ path: 'leg_left_krs.SLDASM', status: file, configurations: ['Default'] }] : [];
    await render({
      ...report,
      mounts: { ...mounts, rear_left: { ...mounts.rear_left, status, changes } },
    });
    assert.deepEqual((await state()).map(group => group.open), [true, false]);
    assert.match((await state())[0].summary, new RegExp(status === 'no_manifest'
      ? 'no source manifest' : status.replaceAll('_', ' ')));
    if (file) {
      const visible = await panel.evaluate(node => node.innerText);
      assert.ok(visible.includes(`leg_left_krs.SLDASM (Default) — ${file}`));
    }
    if (screenshotPrefix && file === 'changed') {
      await panel.screenshot({ path: screenshotPrefix + '-changed.png' });
    }
  }
  await render(report);
  assert.deepEqual((await state()).map(group => group.open), [false, false]);
  console.log('PASS  package counts, collapsed and expanded details, and four UI languages');
} finally {
  await browser.close();
}
