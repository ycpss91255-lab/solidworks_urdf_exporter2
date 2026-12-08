import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const [url, phase] = process.argv.slice(2);
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: process.env.CHROME_ARGS.split(','),
  defaultViewport: { width: 1280, height: 900 },
});
try {
  const page = await browser.newPage();
  await page.goto(url, { waitUntil: 'networkidle2' });
  const selector = phase === 'before' ? '#root-up-axis' : '#root-frame-mapping';
  await page.waitForFunction(sel => document.querySelector(sel)?.textContent.trim(), {}, selector);
  const mapping = await page.$eval(selector, node => node.textContent);
  assert.match(mapping, phase === 'before' ? /up_axis: y/ : /URDF X = CAD \+X, Y = CAD \+Y, Z = CAD \+Z/);
  await (await page.$('#rootbox')).screenshot({ path: `/slot/artifacts/root-${phase}.png` });
  console.log(mapping);
} finally {
  await browser.close();
}
