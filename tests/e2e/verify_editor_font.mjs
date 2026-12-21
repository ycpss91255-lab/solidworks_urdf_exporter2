import assert from 'node:assert/strict';
import { join } from 'node:path';
import puppeteer from 'puppeteer-core';

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
const url = new URL(process.argv[2] ?? 'http://localhost:8090');
url.searchParams.set('lang', 'en');
const failures = [];

try {
  const page = await browser.newPage();
  const bodySize = () => page.evaluate(() => getComputedStyle(document.body).fontSize);
  await page.goto(url.href, { waitUntil: 'domcontentloaded' });
  assert.equal(await bodySize(), '13px');
  await page.click('#textsize');
  assert.equal(await bodySize(), '14px');
  await page.reload({ waitUntil: 'domcontentloaded' });
  assert.equal(await bodySize(), '14px');
  await page.click('#textsize');
  assert.equal(await bodySize(), '13px');
  url.searchParams.set('textsize', 'large');
  for (const viewport of [
    { width: 1366, height: 768 },
    { width: 1024, height: 768 },
  ]) {
    await page.setViewport(viewport);
    await page.goto(url.href, { waitUntil: 'domcontentloaded' });
    await page.waitForFunction(
      () => document.querySelector('#log')?.textContent.includes('camera fitted'),
      { timeout: 60000 },
    );

    for (const [lang, family] of [
      ['en', 'Segoe UI'],
      ['zh-TW', 'Microsoft JhengHei UI'],
      ['zh-CN', 'Microsoft YaHei UI'],
      ['ja', 'Yu Gothic UI'],
    ]) {
      await page.select('#langbar', lang);
      const result = await page.evaluate(() => {
        const panel = document.querySelector('#panel');
        const control = document.querySelector('#langbar');
        const jointNames = [...panel.querySelectorAll('.jname:has(~ .jtypesel)')]
          .filter(element => element.getClientRects().length > 0);
        return {
          lang: document.documentElement.lang,
          size: getComputedStyle(document.body).fontSize,
          family: getComputedStyle(panel).fontFamily,
          controlFamily: getComputedStyle(control).fontFamily,
          controlSize: parseFloat(getComputedStyle(control).fontSize),
          overflow: panel.scrollWidth - panel.clientWidth,
          jointNameWidths: jointNames.map(element => element.getBoundingClientRect().width),
          overflowingElements: [...panel.querySelectorAll('*')]
            .filter(element => element.getBoundingClientRect().right >
              panel.getBoundingClientRect().left + panel.clientWidth + panel.clientLeft + 1)
            .map(element => ({
              tag: element.tagName,
              id: element.id,
              classes: element.getAttribute('class'),
              parent: element.parentElement.id || element.parentElement.getAttribute('class'),
              label: element.getAttribute('data-i18n') || element.textContent.trim(),
            })),
        };
      });
      if (process.env.FONT_SCREENSHOT && viewport.width === 1366 && lang === 'zh-TW') {
        await page.screenshot({ path: process.env.FONT_SCREENSHOT });
      }
      if (process.env.FONT_SCREENSHOT_DIR && lang !== 'en') {
        await page.screenshot({
          path: join(process.env.FONT_SCREENSHOT_DIR, `${viewport.width}-${lang}.png`),
        });
      }
      try {
        assert.equal(result.lang, lang);
        assert.equal(result.size, '14px');
        assert.ok(result.family.includes(family), result.family);
        assert.equal(result.controlFamily, result.family);
        assert.ok(result.controlSize >= 12, 'language selector below 12px');
        assert.ok(result.overflow <= 1, 'panel scrolls horizontally');
        assert.ok(result.jointNameWidths.length > 0, 'no editable joint rows');
        assert.ok(result.jointNameWidths.every(width => width >= 24), 'joint name is squeezed out');
        console.log('PASS', viewport.width, lang, result);
      } catch (error) {
        failures.push(lang);
        console.error('FAIL', viewport.width, lang, result, error.message);
      }
    }
  }
} finally {
  await browser.close();
}

assert.deepEqual(failures, []);
