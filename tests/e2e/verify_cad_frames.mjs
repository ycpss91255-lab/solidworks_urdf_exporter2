import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const [url, screenshot] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: ['--no-sandbox', ...(process.env.CHROME_ARGS ?? '').split(',').filter(Boolean)],
});
try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  await page.goto(url + '?lang=en', { waitUntil: 'networkidle2' });
  await page.waitForFunction(() => {
    const robot = document.querySelector('urdf-viewer')?.robot;
    return Object.keys(robot?.links ?? {}).some(name => /inspectionmount/i.test(name))
      && document.querySelector('#loadbackdrop').style.display === 'none';
  });
  const labels = () => page.$$eval('.cad-marker-label', nodes =>
    nodes.filter(node => node.getClientRects().length).map(node => node.textContent));
  assert.deepEqual(await labels(), [], 'CAD markers start hidden');
  await page.click('#tf');
  await page.evaluate(() => new Promise(resolve =>
    requestAnimationFrame(() => requestAnimationFrame(resolve))));
  await page.screenshot({ path: screenshot });
  const visible = await labels();
  assert.ok(visible.includes('InspectionMount') && visible.includes('HingeGuide'),
    'TF view shows the CAD frame and reference axis labels: ' + JSON.stringify(visible));
  assert.ok(await page.$eval('#joints', node => node.innerText.includes('HingeGuide')),
    'joint row identifies the CAD reference axis');
  await page.click('#tf');
  assert.deepEqual(await labels(), [], 'TF toggle hides CAD markers');
  console.log('PASS: CAD frame, reference axis, joint provenance, and TF toggle');
} finally {
  await browser.close();
}
