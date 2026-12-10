import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [url, screenshot] = process.argv.slice(2);
const withoutFrames = process.env.E2E_ROOT_WITHOUT_FRAMES === '1';
const executablePath = process.env.CHROME_PATH;
assert.ok(executablePath, 'Set CHROME_PATH to a Chrome or Chromium executable');
const browser = await puppeteer.launch({
  executablePath,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
});
const picker = '#root-cad-frame';
const nameInput = '#root-cad-name';

try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  const robotReady = () => document.querySelector('#viewer')?.robot
    && document.querySelector('#loadbackdrop').style.display === 'none';
  const expectPicker = async () => {
    assert.ok(await page.$(picker), 'CAD root picker exists');
    await page.waitForFunction(
      () => !document.querySelector('#root-cad-controls').hidden,
      { timeout: 10000 },
    ).catch(error => {
      throw new Error('CAD root picker is visible, including on packages with no authored frames',
        { cause: error });
    });
  };
  await waitForEditor(page, url + '?lang=en', robotReady, { stage: 'robot' });
  await expectPicker();
  const info = await (await fetch(url + '/api/info')).json();
  const urdf = () => fetch(url + info.urdf).then(response => response.text());
  const initial = await urdf();
  assert.equal(await page.$eval(picker, select => select.value), 'null');

  const save = async action => {
    await page.evaluate(() => { window.previousRobot = document.querySelector('#viewer').robot; });
    const rebuilt = page.waitForResponse(response => {
      const request = response.request();
      return request.method() === 'POST' && new URL(response.url()).pathname === '/api/root_cad_frame';
    });
    await action();
    const response = await rebuilt;
    assert.equal(response.status(), 200, await response.text());
    await page.waitForFunction(() => {
      const robot = document.querySelector('#viewer').robot;
      return robot && robot !== window.previousRobot;
    });
    await page.waitForFunction(robotReady);
    await expectPicker();
    await page.waitForFunction(selector => !document.querySelector(selector).disabled, {}, picker);
  };
  if (withoutFrames) {
    assert.deepEqual(await page.$$eval(`${picker} option`, options => options.map(o => o.value)),
      ['null', 'true']);
    await save(() => page.select(picker, 'true'));
    assert.match(await urdf(), /<link name="world"/);
    await save(() => page.select(picker, 'null'));
    assert.equal(await urdf(), initial);
    console.log('PASS: CAD package without authored frames can select and restore origin');
  } else {
    await page.select('#langbar', 'zh-TW');
    await save(() => page.select(picker, JSON.stringify('PanelMount')));
    await page.waitForSelector('#r_r:disabled');
    const panel = () => page.evaluate(() => ({
      values: Array.from(document.querySelectorAll('#rootbox .rnum'), input => Number(input.value)),
      locked: Array.from(document.querySelectorAll('#rootbox .rot, #rootbox .rnum'))
        .every(control => control.disabled),
      mapping: document.getElementById('root-frame-mapping').textContent,
    }));
    if (screenshot) {
      const rootBox = await page.$('#rootbox');
      await rootBox.screenshot({ path: screenshot });
    }
    const traditional = await panel();
    assert.deepEqual(traditional, {
      values: [0, 0, 90, 20, 10, 30], locked: true,
      mapping: 'CAD 世界座標系 PanelMount。URDF X = CAD +Y, Y = CAD -X, Z = CAD +Z',
    });
    await page.select('#langbar', 'zh-CN');
    assert.equal((await panel()).mapping,
      'CAD 世界坐标系 PanelMount。URDF X = CAD +Y, Y = CAD -X, Z = CAD +Z');
    await page.select('#langbar', 'en');
    await save(() => page.select(picker, 'null'));
    await page.waitForSelector('#r_r:not([disabled])');
    assert.equal((await panel()).locked, false);

    const [group, frame] = await page.$eval(picker, select => {
      const option = [...select.options].find(option => option.text === 'InspectionMount');
      return [option.parentElement.label, option.value];
    });
    assert.ok(group);
    await save(() => page.select(picker, frame));
    assert.notEqual(await urdf(), initial);
    await page.waitForFunction(() => document.querySelector('#origin').classList.contains('active'));
    await save(async () => {
      await page.type(nameInput, 'inspection_root');
      await page.keyboard.press('Tab');
    });
    assert.match(await urdf(), /<link name="inspection_root"/);
    await waitForEditor(page, url + '?lang=zh-TW', robotReady);
    await expectPicker();
    assert.equal(await page.$eval(picker, select => select.value), frame);
    assert.equal(await page.$eval(nameInput, input => input.value), 'inspection_root');
    assert.equal(await page.$eval('label[for="root-cad-frame"]', label => label.textContent), 'CAD 根座標系');
    await page.select('#langbar', 'zh-CN');
    assert.equal(await page.$eval('label[for="root-cad-frame"]', label => label.textContent), 'CAD 根坐标系');
    assert.equal(await page.$eval(picker, select => select.options[0].text), '模型原点');
    await save(() => page.select(picker, 'null'));
    assert.equal(await urdf(), initial);
    await save(() => page.select(picker, 'true'));
    assert.match(await urdf(), /<link name="world"/);
    await save(() => page.select(picker, 'null'));
    assert.equal(await urdf(), initial);
    console.log('PASS: grouped frame selection, origin highlight, naming, reopen, localization, assembly origin and default restore');
  }
} finally {
  await browser.close();
}
