import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const screenshot = process.argv[3];
const ros = process.argv[4] === 'ros';
const name = ros ? 'gripper_extension' : 'travel';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH ?? 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless: true,
  args: ['--disable-gpu', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
});
let failures = 0;
function check(label, actual, expected) {
  try {
    assert.deepEqual(actual, expected);
    console.log('PASS', label);
  } catch {
    failures += 1;
    console.error('FAIL', label, 'actual', JSON.stringify(actual), 'expected', JSON.stringify(expected));
  }
}

try {
  const page = await browser.newPage();
  await page.setViewport({width: 1440, height: 900});
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(base + '/?lang=en', {waitUntil: 'domcontentloaded'});
  await page.waitForFunction(async name => {
    const {rows} = await import('./joint-rows.js');
    return !!rows.get(name)?.slider;
  }, {timeout: 60000}, name);

  await page.evaluate(async name => {
    const {rows} = await import('./joint-rows.js');
    const {selectLink} = await import('./link-info.js');
    const row = rows.get(name);
    row.slider.id = 'endpoint-tree';
    selectLink(row.child);
  }, name);
  await page.waitForSelector('.jp-slider', {visible: true});
  const tree = '#endpoint-tree';
  const panel = '.jp-slider';
  const panelNumber = '.jp-slider + .jp-num';

  const state = joint => page.evaluate(async joint => {
    const {rows, playRows} = await import('./joint-rows.js');
    const row = rows.get(joint);
    const play = playRows.get(joint);
    return {
      position: Number(row.joint.angle),
      transform: row.joint.position.toArray(),
      tree: Number(row.slider.value),
      treeText: row.val.textContent,
      panel: Number(document.querySelector('.jp-slider')?.value),
      panelText: document.querySelector('.jp-slider + .jp-num')?.value,
      play: play ? Number(play.slider.value) : null,
      playText: play?.val.value,
    };
  }, joint);
  const key = async (selector, key) => {
    await page.focus(selector);
    await page.keyboard.press(key);
  };
  const enter = async (selector, value) => {
    await page.click(selector, {clickCount: 3});
    await page.keyboard.press('Backspace');
    await page.keyboard.type(String(value));
    await page.keyboard.press('Tab');
  };
  const initial = await state(name);
  const lower = ros ? -0.38 : -2.217008376;
  const exact = async (label, selector, field, scale, lo, hi, joint = name) => {
    await key(selector, 'Home');
    const home = await state(joint);
    check(label + ' Home joint', home.position, lo);
    // Converting metres to millimetres can differ by one floating-point digit.
    const homeSlider = scale === 1 ? home[field] : Number(home[field].toPrecision(15));
    const lowerSlider = scale === 1 ? lo : Number((lo * scale).toPrecision(15));
    check(label + ' Home slider', homeSlider, lowerSlider);
    await key(selector, 'End');
    const end = await state(joint);
    check(label + ' End joint', end.position, hi);
    check(label + ' End slider', end[field], hi * scale);
    if (hi === 0) {
      check(label + ' zero readout', end[field + 'Text'], field === 'tree' ? '0.0mm' : '0.0');
    }
  };
  const zeroPose = (label, actual) => {
    check(label + ' joint', actual.position, 0);
    check(label + ' rest transform', actual.transform, initial.transform);
    check(label + ' tree slider', actual.tree, 0);
  };

  await exact('tree', tree, 'tree', 1, lower, 0);
  await exact('joint panel', panel, 'panel', 1000, lower, 0);
  for (const [label, action] of [
    ['panel numeric zero', () => enter(panelNumber, '0.0')],
    ['panel zero snap', () => page.click('.jp-snaps [data-v="0"]')],
  ]) {
    await key(panel, 'Home');
    await action();
    const actual = await state(name);
    zeroPose(label, actual);
    check(label + ' panel slider', actual.panel, 0);
    check(label + ' panel readout', actual.panelText, '0.0');
  }

  await page.click('#playmode');
  await page.evaluate(async name => {
    const {playRows} = await import('./joint-rows.js');
    playRows.get(name).row.id = 'endpoint-play';
    if (playRows.has('offset_travel')) playRows.get('offset_travel').row.id = 'offset-play';
  }, name);
  const play = '#endpoint-play input[type=range]';
  const playNumber = '#endpoint-play .pval';
  await exact('play', play, 'play', 1, lower, 0);
  if (screenshot) await page.screenshot({path: screenshot});

  for (const [label, action] of [
    ['play numeric zero', () => enter(playNumber, '0.0')],
    ['play row reset', () => page.click('#endpoint-play .preset')],
    ['play global reset', () => page.click('#playhome')],
  ]) {
    await key(play, 'Home');
    await action();
    const actual = await state(name);
    zeroPose(label, actual);
    check(label + ' play slider', actual.play, 0);
    check(label + ' play readout', actual.playText, '0.0');
  }

  await key(play, 'ArrowLeft');
  check('play arrow nudge from zero', (await state(name)).position, -0.005);
  await enter(playNumber, '1000');
  check('play numeric clamps above upper bound', (await state(name)).position, 0);
  await enter(playNumber, '-9999');
  check('play numeric clamps below lower bound', (await state(name)).position, lower);

  if (!ros) {
    const offset = 'offset_travel';
    await exact('play nonzero upper limit', '#offset-play input[type=range]',
      'play', 1, -1.003, 0.4, offset);
    await page.click('#playmode');
    await page.evaluate(async name => {
      const {rows} = await import('./joint-rows.js');
      const {selectLink} = await import('./link-info.js');
      const row = rows.get(name);
      row.slider.id = 'offset-tree';
      selectLink(row.child);
    }, offset);
    await exact('tree nonzero upper limit', '#offset-tree', 'tree', 1, -1.003, 0.4, offset);
    await exact('panel nonzero upper limit', panel, 'panel', 1000, -1.003, 0.4, offset);
  }
  check('uncaught page errors', errors, []);
} finally {
  await browser.close();
}
process.exitCode = failures ? 1 : 0;

