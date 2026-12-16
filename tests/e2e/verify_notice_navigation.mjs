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
  page.on('pageerror', e => errors.push(e.message));
  await page.setViewport({width: 1440, height: 960});
  const hidden = '#hidden-export-diagnostics';
  const limits = '#default-actuator-diagnostics';
  await waitForEditor(page, base + '/?lang=en', () =>
    window.sw2robot?.dump().links && !window.sw2robot.dump().coverPresent
    && document.querySelector('#hidden-export-diagnostics li')
    && document.querySelector('#default-actuator-diagnostics li'));
  const shot = async name => {
    if (prefix) await page.screenshot({path: prefix + '-' + name + '.png'});
  };
  const camera = () => page.evaluate(async () => {
    const { viewer } = await import('/dom.js');
    return [viewer.camera.position.toArray(), viewer.controls.target.toArray()];
  });
  const framed = async link => {
    const error = await page.evaluate(async name => {
      const { viewer } = await import('/dom.js');
      const { ownLinkBox } = await import('/axis-markers.js');
      const { THREE } = await import('/three-setup.js');
      const box = ownLinkBox(viewer.robot.links[name], new THREE.Box3());
      if (box.isEmpty()) throw new Error('Missing geometry for ' + name);
      return box.getCenter(new THREE.Vector3()).distanceTo(viewer.controls.target);
    }, link);
    console.log(link, 'camera centre error (m)', error);
    assert.ok(error < 1e-7);
  };
  const open = () => page.click('#notice-pill');
  await open();
  await shot('open');
  const before = await camera();
  await page.click(hidden + ' button');
  await shot('part');
  assert.match(await page.$eval(hidden + ' li', el => el.innerText), /keep_hidden/);
  await page.waitForSelector('#joints .notice-omitted', {visible: true});
  assert.match(await page.$eval('#joints .notice-omitted', el => el.innerText),
    /screwlock_male_hard_jointbase_v4-1.*not exported/is);
  assert.equal(await page.$eval('#treemode', el => el.value), 'subassembly');
  await framed('base_link');
  assert.notDeepEqual(await camera(), before);
  await page.type('#jfilter', 'no matches');
  await open();
  assert.match(await page.$eval(limits + ' li', el => el.innerText),
    /10 N·m.*3\.14 rad\/s.*placeholder.*real/i);
  await page.click(limits + ' button');
  await page.waitForSelector('.jp-physics[open] .jp-phys[data-key="effort"]', {visible: true});
  assert.match(await page.$eval('#joints .selrow', el => el.innerText), /fingertip_front_2/);
  await framed('fingertip_front_2');
  await shot('joint');
  // Same leaf under two CAD instances. Only the full path identifies the parent.
  await page.evaluate(async () => {
    const { packageState } = await import('/state.js');
    const { showExportDiagnostics } = await import('/notices.js');
    packageState.compMeta.base_link.cad_path = ['腕-1'];
    packageState.compMeta.fingertip_front_2.cad_path = ['腕-2'];
    packageState.hiddenPaths = ['腕-1/cover', '腕-2/cover'];
    showExportDiagnostics({dropped_hidden_components: ['腕-1', '腕-2'].map(
      subassembly_path => ({name: 'cover', subassembly_path}))});
  });
  await open();
  await page.click(hidden + ' li:first-child button');
  await page.waitForSelector('#joints .notice-omitted', {visible: true});
  assert.equal(await page.$eval('#joints .notice-omitted', el =>
    el.previousElementSibling.dataset.groupKey), '腕-1');
  await framed('base_link');
  for (const [selector, name, count] of [
    [hidden, 'removed', 1], [limits, 'renamed', 1],
    [hidden, 'screwlock_male_hard_jointbase_v4-1', 2],
    [limits, 'fingertip_back_1__fingertip_front_2', 2],
  ]) {
    await page.evaluate(async (part, name, count) => {
      const { showExportDiagnostics } = await import('/notices.js');
      const items = Array(count).fill(part ? {name, subassembly_path: ''}
        : {joint: name, limits: {effort: 10}});
      showExportDiagnostics(part ? {dropped_hidden_components: items}
        : {default_actuator_limits: items});
    }, selector === hidden, name, count);
    const previous = await camera();
    await open();
    await page.click(selector + ' button');
    await page.waitForSelector(selector + ' small', {visible: true});
    assert.match(await page.$eval(selector + ' small', el => el.innerText),
      count === 2 ? /duplicate/i : /renamed|removed/i);
    assert.deepEqual(await camera(), previous);
    await page.keyboard.press('Escape');
    assert.ok(await page.$eval('#notices', el => el.hidden));
  }
  assert.deepEqual(errors, []);
  console.log('PASS notice navigation, stale and duplicate targets');
} finally {
  await browser.close();
}
