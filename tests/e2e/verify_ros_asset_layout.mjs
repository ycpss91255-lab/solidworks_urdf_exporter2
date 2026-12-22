import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const base = process.argv[2] ?? 'http://localhost:8090';
const screenshot = process.argv[3];
const warningScreenshot = process.argv[4];
const resetShots = process.argv[5];
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1500, height: 950 },
});
try {
  const client = await browser.target().createCDPSession();
  await client.send('Browser.setDownloadBehavior', { behavior: 'deny' });
  const page = await browser.newPage();
  page.on('dialog', dialog => dialog.accept());
  if (!screenshot?.endsWith('/before.png')) {
    const widths = {};
    for (const lang of ['en', 'ja', 'zh-TW', 'zh-CN']) {
      await page.goto(base + '/?lang=' + lang, { waitUntil: 'domcontentloaded' });
      await page.waitForFunction(lang =>
        document.documentElement.lang === lang
        && document.querySelector('urdf-manipulator')?.robot, {}, lang);
      await page.waitForSelector('#exprospkgdir', { visible: true });
      widths[lang] = await page.$eval('#exprospkgdir', input =>
        input.getBoundingClientRect().width);
    }
    console.log('ROS 2 destination widths at 1500x950 (px)', widths);
    for (const [lang, width] of Object.entries(widths)) {
      assert.ok(width >= 180, `${lang} ROS 2 destination width ${width}px must be at least 180px`);
    }
  }
  // The placeholder is set before geometry and the sidebar finish loading.
  // Wait for the live editor before clicking controls that can still move.
  await waitForEditor(page, base + '/?lang=en', () =>
    window.sw2robot?.dump().links && !window.sw2robot.dump().coverPresent
    && document.querySelector('#masschip')?.offsetWidth > 0
    && [...document.querySelectorAll('#log .ok')]
      .some(line => line.textContent.includes('all meshes loaded')));
  const panel = await page.waitForSelector('#exportbox', { visible: true });
  if (screenshot?.endsWith('/before.png')) {
    await panel.screenshot({ path: screenshot });
  } else {
    await page.waitForSelector('#exprospkgdir', { visible: true });
    await page.waitForFunction(() =>
      document.querySelector('#exppkg').placeholder === 'fingertip_description');
    assert.equal(await page.$eval('#expcolconignore', input => input.checked), false);
    await page.type('#exprospkgdir', '.');
    await page.click('#expcolconignore');
    const [rejected] = await Promise.all([
      page.waitForResponse(r => r.url().includes('/api/export/zip/start?')),
      page.click('#expros2 button'),
    ]);
    const invalidLayout = new URL(rejected.url()).searchParams;
    assert.equal(invalidLayout.get('ros_pkg_dir'), '.');
    assert.equal(invalidLayout.get('colcon_ignore'), '1');
    assert.equal(rejected.status(), 400);
    assert.equal((await rejected.json()).code, 'ros_package_layout');
    await page.waitForFunction(() => [...document.querySelectorAll('#log .wrn')]
      .some(line => line.textContent.includes('COLCON_IGNORE')));
    if (warningScreenshot) {
      const warningVisible = await page.$eval('#log', log => {
        const line = [...log.querySelectorAll('.wrn')]
          .find(entry => entry.textContent.includes('COLCON_IGNORE'));
        line.scrollIntoView({ block: 'center' });
        const warning = line.getBoundingClientRect();
        const panel = log.getBoundingClientRect();
        return warning.top >= Math.max(0, panel.top)
          && warning.bottom <= Math.min(window.innerHeight, panel.bottom);
      });
      assert.equal(warningVisible, true, 'COLCON_IGNORE warning must be visible in the log');
      await page.screenshot({ path: warningScreenshot });
    }
    assert.equal(await (await fetch(base + '/api/info')).json().then(info => info.colcon_ignore),
      false);
    await page.$eval('#exprospkgdir', input => { input.value = ''; });
    await page.type('#exprospkgdir', '../ROS packages');
    await page.type('#exppkg', 'typed_pkg');
    const name = await page.waitForSelector('.joint .jname.renamable', { visible: true });
    await name.click({ clickCount: 2 });
    await page.waitForSelector('.joint .jname[contenteditable="true"]');
    await page.keyboard.type('renamed_for_asset_export');
    await page.keyboard.press('Enter');
    await page.waitForFunction(() => [...document.querySelectorAll('.joint .jname')]
      .some(node => node.textContent === 'renamed_for_asset_export'));
    assert.deepEqual(await page.evaluate(() => ({
      pkg: document.querySelector('#exppkg').value,
      destination: document.querySelector('#exprospkgdir').value,
      ignore: document.querySelector('#expcolconignore').checked,
    })), { pkg: 'typed_pkg', destination: '../ROS packages', ignore: true });
    await Promise.all([
      page.waitForResponse(r => r.url().endsWith('/api/export/zip/download') && r.ok()),
      page.click('#expros2 button'),
    ]);
    await page.reload({ waitUntil: 'domcontentloaded' });
    await page.waitForFunction(() =>
      document.querySelector('#exprospkgdir').value.replaceAll('\\', '/') === '../ROS packages'
      && document.querySelector('#expcolconignore').checked);
    assert.equal((await (await fetch(base + '/api/info')).json()).colcon_ignore, true);
    if (screenshot) {
      const reloadedPanel = await page.$('#exportbox');
      await reloadedPanel.screenshot({ path: screenshot });
    }
    const exportAgain = async () => {
      const [start] = await Promise.all([
        page.waitForRequest(r => r.url().includes('/api/export/zip/start?')),
        page.waitForResponse(r => r.url().endsWith('/api/export/zip/download') && r.ok()),
        page.click('#expros2 button'),
      ]);
      return new URL(start.url()).searchParams;
    };
    await page.type('#exppkg', 'typed_pkg');
    await page.click('#expdescriptiononly');
    await page.click('#expcolconignore');
    const descriptionOnly = await exportAgain();
    assert.equal(descriptionOnly.get('description_only'), '1');
    assert.equal(descriptionOnly.get('ros_pkg_dir').replaceAll('\\', '/'), '../ROS packages');
    assert.equal(descriptionOnly.get('colcon_ignore'), '0');
    // The editor refreshes marker ownership after the download response.
    await page.waitForFunction(async () => {
      const { packageState } = await import('/state.js');
      return packageState.currentInfo?.colcon_ignore_owned === false;
    });
    assert.equal((await (await fetch(base + '/api/info')).json()).colcon_ignore, false);
    await page.click('#expdescriptiononly');
    if (resetShots) {
      await (await page.$('#exportbox')).screenshot({ path: resetShots + '/ros-destination-before.png' });
    }
    const [reset] = await Promise.all([
      page.waitForResponse(r => r.url().endsWith('/api/reset_overrides')),
      page.click('#reset-ros-destination'),
    ]);
    assert.ok(reset.ok());
    await page.waitForFunction(() => document.querySelector('#exprospkgdir').value === '');
    assert.equal((await (await fetch(base + '/api/info')).json()).ros_pkg_dir, '');
    if (resetShots) {
      await (await page.$('#exportbox')).screenshot({ path: resetShots + '/ros-destination-after.png' });
    }
    const zipOnly = await exportAgain();
    assert.equal(zipOnly.has('ros_pkg_dir'), false);
    assert.equal(zipOnly.has('colcon_ignore'), false);
    console.log('PASS ROS 2 destination and COLCON_IGNORE survive editor reload and ZIP-only resets');
  }
} finally {
  await browser.close();
}
