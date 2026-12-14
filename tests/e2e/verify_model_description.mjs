// Run against a fresh copy of examples/fingertip.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const screenshotPrefix = process.argv[3];
const expected = {
  en: ['Model description only (URDF/xacro, keep meshes)', 'Reuse existing meshes'],
  ja: ['モデル記述のみ更新（URDF/xacro、メッシュを保持）', '既存のメッシュを再利用'],
  'zh-TW': ['僅更新模型描述（URDF/xacro，保留網格）', '重複使用現有網格'],
  'zh-CN': ['仅更新模型描述（URDF/xacro，保留网格）', '重用现有网格'],
};

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1600, height: 1000 },
});
try {
  const page = await browser.newPage();
  const failures = [];
  for (const [lang, [label, tooltip]] of Object.entries(expected)) {
    await page.goto(`${base}/?lang=${lang}`, { waitUntil: 'domcontentloaded' });
    const panel = await page.waitForSelector('#exportbox', { visible: true });
    await page.waitForFunction(lang => document.documentElement.lang === lang, {}, lang);
    await page.waitForFunction(() =>
      document.querySelector('#exppkg').placeholder === 'fingertip_description');
    await page.evaluate(() => document.fonts.ready);
    if (screenshotPrefix && ['en', 'zh-TW'].includes(lang)) {
      await panel.screenshot({ path: `${screenshotPrefix}-${lang}.png` });
    }
    const actual = await page.$eval('#expdescriptiononly', checkbox => {
      const label = checkbox.closest('label');
      return { label: label.textContent.trim(), tooltip: label.title };
    });
    try {
      assert.equal(actual.label, label);
      assert.ok(actual.tooltip.includes(tooltip), actual.tooltip);
      assert.ok(actual.tooltip.includes('URDF/xacro'), actual.tooltip);
      console.log(`PASS ${lang} model description label and tooltip`);
    } catch (error) {
      failures.push(`${lang}: ${error.message}`);
    }
  }
  assert.equal(failures.length, 0, failures.join('\n'));
} finally {
  await browser.close();
}
