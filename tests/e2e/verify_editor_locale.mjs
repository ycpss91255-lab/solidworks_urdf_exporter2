import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
try {
  const url = new URL(process.argv[2]);
  for (const [locale, lang, font] of [
    ['zh-HK', 'zh-TW', 'Microsoft JhengHei UI'],
    ['zh-MO', 'zh-TW', 'Microsoft JhengHei UI'],
    ['zh-Hant-HK', 'zh-TW', 'Microsoft JhengHei UI'],
    ['zh-SG', 'zh-CN', 'Microsoft YaHei UI'],
  ]) {
    const context = await browser.createBrowserContext();
    const page = await context.newPage();
    await page.setViewport({ width: 1366, height: 768 });
    await page.evaluateOnNewDocument(() => {
      Object.defineProperty(navigator, 'languages', { get: () => ['en-US'] });
    });
    url.searchParams.set('lang', locale);
    await page.goto(url.href, { waitUntil: 'domcontentloaded' });
    await page.waitForFunction(() => {
      const fitted = window.t?.('fit.ok');
      return fitted && document.querySelector('#log')?.textContent.includes(fitted);
    }, { timeout: 60000 });
    const actual = await page.evaluate(() => ({
      lang: document.documentElement.lang,
      font: getComputedStyle(document.querySelector('#panel')).fontFamily,
      saved: localStorage.getItem('sw2robot.lang'),
    }));
    if (locale === 'zh-HK' && process.argv[3]) {
      await page.screenshot({ path: process.argv[3] });
    }
    assert.equal(actual.lang, lang, `${locale} selected ${actual.lang} (${actual.font})`);
    assert.ok(actual.font.includes(font), actual.font);
    assert.equal(actual.saved, lang);
    console.log('PASS', locale, actual);
    if (locale === 'zh-HK') {
      const languages = [
        ['en', 'English'], ['ja', '日本語'], ['zh-TW', '繁體中文'], ['zh-CN', '简体中文'],
      ];
      for (const [code, name] of languages) {
        await page.select('#langbar', code);
        const state = await page.$eval('#langbar', bar => ({
          options: Array.from(bar.options, o => [o.value, o.label]),
          selected: bar.selectedOptions[0].label,
          lang: document.documentElement.lang,
          saved: localStorage.getItem('sw2robot.lang'),
          query: new URL(location.href).searchParams.get('lang'),
        }));
        if (code === 'en' && process.env.LANGUAGE_SCREENSHOT) {
          await page.screenshot({ path: process.env.LANGUAGE_SCREENSHOT });
        }
        assert.deepEqual(state, { options: languages, selected: name, lang: code,
          saved: code, query: locale });
        console.log('PASS language menu', code, name);
      }
    }
    await context.close();
  }
} finally {
  await browser.close();
}
