// Start the editor on a writable copy of examples/jefy with --no-browser.
// Set AMENT_PREFIX_PATH for that server to a test install containing the
// module name passed below and revision metadata that differs from Jefy.
// Omit the CAD-source manifest so a mount without work_dir reports the skip.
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
  assert.equal(mount.cad_source_check_skipped, true);
  console.log('PASS: selecting a package and explicit prefix rebuilds the CAD package');
  await page.waitForFunction(selector => document.querySelector(selector)
    .selectedOptions[0].textContent.includes('Imported'), {}, field('instance'));
  assert.match(await page.$eval('.subasm-packages [role="status"]', el => el.textContent),
    /does not match/);
  console.log('PASS: mapped instance is marked Imported and shows its revision mismatch');
  if (screenshot) { await page.screenshot({ path: screenshot }); }

  const skippedWarnings = {
    en: 'The CAD-source check was skipped because the child working folder is unavailable and the installed package has no CAD-source manifest. Set work_dir to the child working folder.',
    ja: '子アセンブリの作業フォルダーを利用できず、インストール済みのパッケージに CAD ソースマニフェストがないため、CAD ソースの確認をスキップしました。work_dir に子アセンブリの作業フォルダーを指定してください。',
    'zh-TW': '子組合件的工作資料夾無法使用，且已安裝的套件沒有 CAD 來源資訊清單，因此已略過 CAD 來源檢查。請將 work_dir 設為子組合件的工作資料夾。',
    'zh-CN': '子装配体的工作文件夹不可用，且已安装的软件包没有 CAD 源清单，因此已跳过 CAD 源检查。请将 work_dir 设置为子装配体的工作文件夹。',
  };
  const results = [];
  for (const [lang, expected] of Object.entries(skippedWarnings)) {
    await waitForEditor(page, `${base}?lang=${lang}`, robotReady);
    await page.waitForSelector('#notice-mounts li');
    await page.click('#notice-pill');
    await page.click('#notice-mounts button');
    assert.equal(await page.$eval('#notice-mounts small', el => el.innerText), expected);
    await page.keyboard.press('Escape');
    await page.click('#subassemblybtn');
    await page.waitForSelector('.subasm-packages h3', { visible: true });
    const warning = await page.$eval('.subasm-packages [role="status"]', el => el.textContent);
    if (process.env.PACKAGE_WARNING_SCREENSHOT_DIR) {
      await page.screenshot({
        path: `${process.env.PACKAGE_WARNING_SCREENSHOT_DIR}/package-warning-${lang}.png`,
      });
    }
    console.log(`${lang}: ${warning}`);
    if (!warning.includes(expected) || (lang !== 'en' && warning.includes(skippedWarnings.en))) {
      results.push(lang);
    }
  }
  assert.deepEqual(results, [], 'languages with incorrect localized CAD-source skip warning');

  await waitForEditor(page, `${base}?lang=en`, robotReady);
  await page.click('#subassemblybtn');
  await page.waitForSelector(form);
  assert.equal(await page.$eval(field('package'), el => el.value), modulePackage);
  assert.equal(await page.$eval(field('prefix'), el => el.value), 'arm_');
  console.log('PASS: installed module and explicit prefix persist after reopening');
  await page.select(field('package'), '');
  assert.equal(await save(), null);
  await page.waitForFunction(() => document.querySelector('#notice-mounts').hidden);
  assert.deepEqual(errors, []);
  console.log('PASS: clearing the package removes the mapping and rebuilds');
} finally {
  await browser.close();
}
