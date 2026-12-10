// Build a disposable copy of examples/fingertip with --ros2 and serve it with
// --no-browser. Usage: node verify_ros2_package.mjs URL PACKAGE_URDF [SCREENSHOT_DIR]
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, urdf, screenshots] = process.argv.slice(2);
assert.ok(base && urdf, 'Supply the editor URL and the generated ROS 2 URDF path');
const endpoint = '/api/ros2_package';
const selector = '#ros2package [role="status"]';
const current = 'ROS 2 package up to date';
const stale = 'ROS 2 package out of date';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
  defaultViewport: { width: 1600, height: 1000 },
});

try {
  const page = await browser.newPage();
  await waitForEditor(page, new URL('/?lang=en', base).href,
    () => !!document.querySelector('urdf-manipulator')?.robot);
  const status = text => page.waitForFunction((s, expected) =>
    document.querySelector(s)?.textContent === expected, { timeout: 10000 }, selector, text);
  const reply = (url, method) => page.waitForResponse(r => r.url().endsWith(url)
    && r.request().method() === method, { timeout: 10000 });
  const screenshot = async name => {
    if (screenshots) await page.screenshot({ path: path.join(screenshots, name + '.png') });
  };
  const singleColor = async color => {
    const queried = reply(endpoint, 'GET');
    await Promise.all([queried, page.evaluate(async value => {
      const { setLinkColor } = await import('/link-look.js');
      const { viewer } = await import('/dom.js');
      await setLinkColor(Object.keys(viewer.robot.links)[0], value);
    }, color)]);
    return (await queried).json();
  };
  const bulkColor = async reset => {
    const queried = reply(endpoint, 'GET');
    await Promise.all([queried, page.evaluate(clear => {
      if (clear) document.querySelector('#bulk_resetcolor').click();
      else {
        const input = document.querySelector('#bulk_color');
        input.value = '#354ae8';
        input.dispatchEvent(new Event('change'));
      }
    }, reset)]);
    return (await queried).json();
  };

  await status(current);
  fs.unlinkSync(urdf);
  assert.deepEqual(await singleColor('#aa3366'), { enabled: true, up_to_date: true });
  assert.ok(fs.existsSync(urdf));
  await status(current);

  await page.evaluate(async () => {
    const { boxSelected } = await import('/box-select.js');
    const { viewer } = await import('/dom.js');
    for (const name of Object.keys(viewer.robot.links).slice(0, 2)) boxSelected.add(name);
  });
  fs.unlinkSync(urdf);
  assert.deepEqual(await bulkColor(false), { enabled: true, up_to_date: true });
  fs.unlinkSync(urdf);
  assert.deepEqual(await bulkColor(true), { enabled: true, up_to_date: true });
  assert.ok(fs.existsSync(urdf));

  // Force a real ROS writer failure without disrupting the working CAD files.
  fs.unlinkSync(urdf);
  fs.mkdirSync(urdf);
  try {
    assert.deepEqual(await singleColor('#116638'), { enabled: true, up_to_date: false });
    await status(stale);
    await screenshot('ros2-review-stale');
  } finally {
    fs.rmdirSync(urdf);
  }
  const regenerated = reply(endpoint, 'POST');
  await page.click('#ros2package button');
  assert.deepEqual(await (await regenerated).json(), { enabled: true, up_to_date: true });
  await status(current);
  assert.ok(fs.statSync(urdf).isFile());
  await screenshot('ros2-review-after');
  console.log('PASS ROS 2 automatic refresh, single and bulk colors, failed refresh, and manual recovery');
} finally {
  await browser.close();
}
