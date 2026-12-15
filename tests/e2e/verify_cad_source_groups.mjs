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
  const report = { status: 'changed', changes: [], mounts };
  await render(report);
  await page.click('#notice-pill');
  await page.click('#notice-cad button');

  const panel = await page.$('#cad-source-status');
  const headingCases = [
    ['unchanged', {}, 'unchanged'],
    ['changed', {}, 'changed'],
    ['unchanged', { rear_left: 'changed' }, 'changed'],
    ['unchanged', { rear_right: 'package_unavailable' }, 'package unavailable'],
    ['changed', { front_left: 'package_unavailable', rear_right: 'changed' }, 'package unavailable'],
    ['unchanged', { front_left: 'no_manifest', rear_left: 'changed' }, 'no source manifest'],
    ['unchanged', { front_left: 'invalid_manifest', rear_left: 'source_unavailable' }, 'source unavailable'],
    ['package_unavailable', { rear_right: 'changed' }, 'package unavailable'],
  ];
  const incorrectHeadings = [];
  for (const [status, overrides, expected] of headingCases) {
    const instances = Object.fromEntries(Object.entries(mounts).map(([name, instance]) => [
      name, { ...instance, status: overrides[name] ?? instance.status },
    ]));
    await render({ ...report, status, mounts: instances });
    const actual = await panel.$eval(':scope > span', node => node.textContent);
    if (expected !== 'unchanged' && await page.$eval('#notices', el => el.hidden)) {
      await page.click('#notice-pill');
    }
    if (screenshotPrefix && overrides.rear_right === 'package_unavailable') {
      await panel.screenshot({ path: screenshotPrefix + '-heading.png' });
    }
    if (actual !== `CAD source: ${expected}`) incorrectHeadings.push({ status, overrides, expected, actual });
  }
  console.log(`Jefy CAD source headings: ${headingCases.length - incorrectHeadings.length}/${headingCases.length} correct across ${Object.keys(mounts).length} instances`);
  assert.deepEqual(incorrectHeadings, [], 'the heading shows the worst parent or child status');
  await render(report);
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
  const changedFile = { path: 'shin.SLDPRT', status: 'changed', configurations: ['Default'] };
  const sharedChange = {
    status: 'changed',
    changes: [{ ...changedFile, path: 'child/shin.SLDPRT' }],
    mounts: {
      ...mounts,
      front_left: { ...mounts.front_left, status: 'changed', changes: [
        { ...changedFile, parent_paths: ['child/shin.SLDPRT'] },
      ] },
      rear_left: { ...mounts.rear_left, status: 'changed', changes: [
        { ...changedFile, parent_paths: ['child/shin.SLDPRT'] },
      ] },
    },
  };
  await render(sharedChange);
  const sharedRows = await panel.evaluate(node => ({
    files: node.innerText.match(/shin\.SLDPRT/g)?.length ?? 0,
    rows: node.querySelectorAll('li').length,
    topLevel: node.querySelector(':scope > ul').childElementCount,
  }));
  console.log('Jefy shared change: ' + JSON.stringify(sharedRows));
  if (screenshotPrefix) await panel.screenshot({ path: screenshotPrefix + '-shared.png' });
  assert.equal(sharedRows.files, 1, 'one visible file for both instances and the parent');
  assert.deepEqual(sharedRows, { files: 1, rows: 7, topLevel: 2 });
  const visible = await panel.evaluate(node => node.innerText);
  assert.match(visible, /front_left[^\n]*changed/);
  assert.match(visible, /rear_left[^\n]*changed/);

  await render({
    ...sharedChange,
    changes: [...sharedChange.changes, { ...changedFile, path: 'other/shin.SLDPRT' }],
  });
  const distinctFiles = await panel.evaluate(node => node.innerText);
  assert.equal(distinctFiles.match(/shin\.SLDPRT/g)?.length, 2);
  assert.match(distinctFiles, /other\/shin\.SLDPRT/);

  const separateChanges = ['child/shin.SLDPRT', 'other/shin.SLDPRT'];
  await render({
    ...sharedChange,
    changes: separateChanges.map(path => ({ ...changedFile, path })),
    mounts: {
      ...sharedChange.mounts,
      ...Object.fromEntries(['front_left', 'rear_left'].map((instance, index) => [
        instance, { ...sharedChange.mounts[instance], changes: [
          { ...changedFile, source_index: index, parent_paths: [separateChanges[index]] },
        ] },
      ])),
    },
  });
  const separateSources = await panel.evaluate(node => node.innerText);
  assert.equal(separateSources.match(/shin\.SLDPRT/g)?.length, 2);
  for (const path of separateChanges) assert.ok(separateSources.includes(path));
  assert.equal(await page.$eval('#cad-source-status > ul', list => list.childElementCount), 2);

  await page.setRequestInterception(true);
  let refreshedReport = sharedChange;
  page.on('request', request => {
    if (new URL(request.url()).pathname === '/api/cad_source') {
      return request.respond({
        contentType: 'application/json', body: JSON.stringify(refreshedReport),
      });
    }
    return request.continue();
  });
  const refresh = () => page.evaluate(async () => {
    const { refreshCadSource } = await import('/cad-source.js');
    await refreshCadSource();
  });
  await render(report);
  assert.deepEqual((await state()).map(group => group.open), [false, false]);
  await refresh();
  if (screenshotPrefix) await panel.screenshot({ path: screenshotPrefix + '-refresh.png' });
  assert.match((await state())[0].summary, /changed/);
  assert.equal((await state())[0].open, true, 'refresh expands the untouched group that just changed');
  assert.match(await panel.evaluate(node => node.innerText), /shin\.SLDPRT/);
  assert.equal((await state())[1].open, false);

  refreshedReport = report;
  await refresh();
  assert.deepEqual((await state()).map(group => group.open), [false, false]);
  await page.focus('#cad-source-status details[data-package="leg_left_krs"] summary');
  await page.keyboard.press('Enter');
  assert.equal((await state())[0].open, true);
  await page.keyboard.press('Enter');
  assert.equal((await state())[0].open, false);
  refreshedReport = sharedChange;
  await refresh();
  assert.equal((await state())[0].open, true, 'a new change supersedes an earlier manual collapse');

  await page.click('#cad-source-status details[data-package="leg_left_krs"] summary');
  await page.click('#cad-source-status details[data-package="leg_right_krs"] summary');
  assert.deepEqual((await state()).map(group => group.open), [false, true]);
  refreshedReport = {
    ...sharedChange,
    mounts: {
      ...sharedChange.mounts,
      rear_right: { ...mounts.rear_right, status: 'no_manifest' },
    },
  };
  await refresh();
  assert.deepEqual((await state()).map(group => group.open), [false, true]);
  assert.match(await panel.evaluate(node => node.innerText), /rear_right[^\n]*no source manifest/);

  await render({
    ...report,
    mounts: {
      ...mounts,
      rear_left: {
        ...mounts.rear_left, status: 'package_unavailable', searched: ['/example/share/leg_left_krs'],
      },
    },
  });
  const searchedText = {
    en: ['package unavailable', 'Searched'],
    ja: ['パッケージを参照できません', '検索先:'],
    'zh-TW': ['無法存取套件', '已搜尋'],
    'zh-CN': ['无法访问软件包', '已搜索'],
  };
  const missingSeparators = [];
  for (const [lang, [status, searched]] of Object.entries(searchedText)) {
    await page.evaluate(lang => window.setLang(lang), lang);
    await page.$eval('#cad-source-status details[data-package="leg_left_krs"]', group => {
      group.open = true;
    });
    const row = await panel.evaluate(node => node.innerText.split('\n').find(line =>
      line.startsWith('rear_left — ') && line.includes('/example/share/leg_left_krs')));
    const expected = `rear_left — ${status} — ${searched} /example/share/leg_left_krs`;
    if (!row?.startsWith(expected)) missingSeparators.push({ lang, expected, row });
    if (screenshotPrefix) await panel.screenshot({ path: screenshotPrefix + '-searched-' + lang + '.png' });
  }
  console.log(`Searched path separator: ${4 - missingSeparators.length}/4 locales`);
  assert.deepEqual(missingSeparators, []);

  console.log('PASS  package counts, collapsed and expanded details, and four UI languages');
} finally {
  await browser.close();
}
