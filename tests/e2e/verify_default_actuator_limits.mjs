// Run against the official fingertip example built with its joint config.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
try {
  const page = await browser.newPage();
  await page.goto(base + '?lang=en', { waitUntil: 'domcontentloaded' });
  const panel = '#default-actuator-diagnostics';
  await page.waitForSelector(panel, { visible: true });
  assert.equal(await page.$eval(panel + ' li', row => row.textContent),
    'fingertip_front_2__fingertip_back_1: effort=10, velocity=3.14');
  console.log('PASS  editor shows the joint and both placeholder values');
} finally {
  await browser.close();
}
