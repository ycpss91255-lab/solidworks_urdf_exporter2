import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';
import { waitForEditor } from './wait-for-editor.mjs';

const [base, mode = 'after', screenshotDir] = process.argv.slice(2);
const warnings = {
  en: /differs from the latest child export/,
  ja: /最新のエクスポートと異なります/,
  'zh-TW': /與子組合件的最新匯出不同/,
  'zh-CN': /与子装配体的最新导出不同/,
};
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: {width: 1600, height: 1000},
});
try {
  const page = await browser.newPage();
  for (const [lang, warning] of Object.entries(warnings)) {
    await waitForEditor(page, `${base}?lang=${lang}`,
      () => !!document.querySelector('urdf-manipulator')?.robot);
    await page.click('#subassemblybtn');
    const form = '.subasm-packages form';
    await page.waitForSelector(form, {visible: true});
    assert.equal(await page.$eval(`${form} [name="package"]`, el => el.value),
      'jefy_child_description');
    const status = await page.$eval('.subasm-packages [role="status"]', el => el.textContent);
    if (mode === 'before') {
      assert.doesNotMatch(status, warning);
    } else {
      assert.match(status, warning);
      if (lang !== 'en') assert.doesNotMatch(status, warnings.en);
    }
    if (screenshotDir) {
      await page.screenshot({path: `${screenshotDir}/stale-child-${mode}-${lang}.png`});
    }
    console.log(`PASS ${lang} (${mode}): ${status}`);
  }
} finally {
  await browser.close();
}
