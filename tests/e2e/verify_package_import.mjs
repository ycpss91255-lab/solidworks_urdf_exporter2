// Start the editor on a writable copy of examples/jefy with --no-browser.
// Set AMENT_PREFIX_PATH for that server to a test install containing the
// module name passed below and revision metadata that differs from Jefy.
// Set CHROME_PATH to an installed Chrome or Chromium executable.
// Usage: node verify_package_import.mjs URL PACKAGE [SCREENSHOT]
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, modulePackage, screenshot] = process.argv.slice(2);
assert.ok(base && modulePackage, 'expected URL and installed module package');
assert.ok(process.env.CHROME_PATH, 'set CHROME_PATH to a Chrome or Chromium executable');
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  headless: true,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',')
    .map(arg => arg.trim()).filter(Boolean)],
  defaultViewport: { width: 1600, height: 1000 },
});

const form = '.subasm-package-form';
const field = name => `${form} [name="${name}"]`;
const button = `${form} button[type="submit"]`;
const robotReady = () => !!document.querySelector('urdf-manipulator')?.robot;

try {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await waitForEditor(page, `${base}?lang=en`, robotReady);
  await page.click('#subassemblybtn');
  await page.waitForSelector(form, { timeout: 15000 }).catch(() => {
    assert.fail('CAD Sub-assemblies did not render the ROS 2 package import form');
  });
  const name = 'leg_left_krs-1';
  assert.deepEqual(await page.select(field('instance'), name), [name]);
  assert.equal(await page.$eval(field('package'), el => el.value), '');
  console.log('PASS: CAD instance and installed package controls render');
  const save = async () => {
    const response = page.waitForResponse(res =>
      new URL(res.url()).pathname === '/api/subassembly_packages'
      && res.request().method() === 'POST');
    await page.click(button);
    const result = await response;
    const data = await result.json();
    assert.equal(result.status(), 200, data.error);
    assert.equal(data.rebuilt, true);
    await page.waitForSelector(`${button}:enabled`);
    return data.instances.find(instance => instance.name === name).mount;
  };

  await page.select(field('package'), modulePackage);
  await page.click(field('automatic'));
  await page.type(field('prefix'), 'arm_');
  const mount = await save();
  assert.equal(mount.package, modulePackage);
  assert.equal(mount.prefix, 'arm_');
  assert.match(mount.diagnostic, /does not match/);
  console.log('PASS: selecting a package and explicit prefix rebuilds the CAD package');
  await page.waitForFunction(selector => document.querySelector(selector)
    .selectedOptions[0].textContent.includes('Imported'), {}, field('instance'));
  assert.match(await page.$eval('.subasm-packages [role="status"]', el => el.textContent),
    /does not match/);
  console.log('PASS: mapped instance is marked Imported and shows its revision mismatch');
  if (screenshot) { await page.screenshot({ path: screenshot }); }

  await waitForEditor(page, `${base}?lang=en`, robotReady);
  await page.click('#subassemblybtn');
  await page.waitForSelector(form);
  assert.equal(await page.$eval(field('package'), el => el.value), modulePackage);
  assert.equal(await page.$eval(field('prefix'), el => el.value), 'arm_');
  console.log('PASS: installed module and explicit prefix persist after reopening');
  await page.select(field('package'), '');
  assert.equal(await save(), null);
  assert.deepEqual(errors, []);
  console.log('PASS: clearing the package removes the mapping and rebuilds');
} finally {
  await browser.close();
}
