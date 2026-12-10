import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const screenshot = process.argv[3];
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1600, height: 1000 },
});
try {
  const page = await browser.newPage();
  page.on('dialog', dialog => dialog.accept());
  await page.goto(base + '/?lang=en', { waitUntil: 'domcontentloaded' });
  const panel = await page.waitForSelector('#exportbox', { visible: true });
  if (screenshot?.endsWith('/before.png')) {
    await panel.screenshot({ path: screenshot });
  } else {
    await page.waitForSelector('#exprospkgdir', { visible: true });
    await page.waitForFunction(() =>
      document.querySelector('#exppkg').placeholder === 'fingertip_description');
    await page.type('#exprospkgdir', '../ROS packages');
    await page.click('#expcolconignore');
    await Promise.all([
      page.waitForResponse(r => r.url().endsWith('/api/export/zip/download') && r.ok()),
      page.click('#expros2 button'),
    ]);
    await page.reload({ waitUntil: 'domcontentloaded' });
    await page.waitForFunction(() =>
      document.querySelector('#exprospkgdir').value.replaceAll('\\', '/') === '../ROS packages'
      && document.querySelector('#expcolconignore').checked);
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
    await page.$eval('#exprospkgdir', input => { input.value = ''; });
    assert.equal((await exportAgain()).get('ros_pkg_dir'), '');
    const zipOnly = await exportAgain();
    assert.equal(zipOnly.has('ros_pkg_dir'), false);
    assert.equal(zipOnly.has('colcon_ignore'), false);
    console.log('PASS ROS 2 destination and COLCON_IGNORE survive editor reload and ZIP-only resets');
  }
} finally {
  await browser.close();
}
