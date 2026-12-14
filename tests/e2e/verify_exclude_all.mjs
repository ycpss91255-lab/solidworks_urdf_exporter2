// Run against a disposable copy of examples/fingertip.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const messages = {
  en: 'exclude failed: cannot delete every link',
  ja: '除外に失敗: すべてのリンクを削除することはできません',
  'zh-TW': '排除失敗：無法刪除所有連結',
  'zh-CN': '排除失败：无法删除所有链接',
};
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1500, height: 950 },
});
try {
  const page = await browser.newPage();
  const actual = {};
  for (const lang of Object.keys(messages)) {
    await page.goto(base + '?lang=' + lang);
    await page.waitForSelector('button.mkroot');
    const pending = page.waitForResponse(r => r.url().endsWith('/api/set_exclude'));
    const message = await page.evaluate(async () => {
      const { setExclude } = await import('./bulk-edit.js');
      await setExclude({
        names: ['screwlock_male_hard_jointbase_v4_1', 'fingertip_back_1', 'fingertip_front_2'],
        on: true,
      }, 'fingertip');
      return document.getElementById('status').textContent;
    });
    const response = await pending;
    assert.equal(response.status(), 400);
    actual[lang] = { message, code: (await response.json()).code };
    console.log(lang, actual[lang]);
    if (process.env.SCREENSHOT_DIR) {
      await page.screenshot({ path: `${process.env.SCREENSHOT_DIR}/exclude-${lang}.png` });
    }
  }
  for (const [lang, expected] of Object.entries(messages)) {
    assert.equal(actual[lang].message, '❌ ' + expected, lang);
    assert.equal(actual[lang].code, 'all_links_excluded', lang);
  }
} finally {
  await browser.close();
}
