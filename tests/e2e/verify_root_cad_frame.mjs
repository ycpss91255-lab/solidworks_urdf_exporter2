import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [url, screenshot] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
});
const picker = '#root-cad-frame';
const nameInput = '#root-cad-name';

try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  const ready = () => document.querySelector('#viewer')?.robot
    && document.querySelector('#loadbackdrop').style.display === 'none'
    && !document.querySelector('#root-cad-controls').hidden;
  await waitForEditor(page, url + '?lang=en', ready, { stage: 'CAD root picker and robot' });
  const info = await (await fetch(url + '/api/info')).json();
  const urdf = () => fetch(url + info.urdf).then(response => response.text());
  const initial = await urdf();
  const [group, frame] = await page.$eval(picker, select => {
    const option = [...select.options].find(option => option.text === 'InspectionMount');
    return [option.parentElement.label, option.value];
  });
  assert.ok(group);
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
    await page.waitForFunction(ready);
    await page.waitForFunction(selector => !document.querySelector(selector).disabled, {}, picker);
  };
  await save(() => page.select(picker, frame));
  assert.notEqual(await urdf(), initial);
  await page.waitForFunction(() => document.querySelector('#origin').classList.contains('active'));
  if (screenshot) {
    await page.$eval('#rootbox', box => box.scrollIntoView({ block: 'center' }));
    await page.screenshot({ path: screenshot });
  }

  await save(async () => {
    await page.type(nameInput, 'inspection_root');
    await page.keyboard.press('Tab');
  });
  assert.match(await urdf(), /<link name="inspection_root"/);
  await waitForEditor(page, url + '?lang=zh-TW', ready);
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
} finally {
  await browser.close();
}
