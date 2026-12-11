// Run against a fresh copy of examples/jefy.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
  defaultViewport: { width: 1650, height: 1050 },
});
const types = ['fixed', 'revolute', 'continuous', 'prismatic', 'planar', 'floating'];
const modes = ['auto', 'expand', 'no_expand'];
const massOnlyLabels = { en: 'mass-only', ja: '質量のみ', 'zh-TW': '僅質量', 'zh-CN': '仅质量' };
const translations = {
  en: [types, modes],
  ja: [['固定', '回転', '連続回転', '直動', '平面', '浮動'], ['自動', '展開', '展開しない']],
  'zh-TW': [['固定', '旋轉', '連續旋轉', '滑動', '平面', '浮動'], ['自動', '展開', '不展開']],
  'zh-CN': [['固定', '旋转', '连续旋转', '滑动', '平面', '浮动'], ['自动', '展开', '不展开']],
};

try {
  const page = await browser.newPage();
  const failures = [];
  for (const [lang, [jointLabels, modeLabels]] of Object.entries(translations)) {
    await page.goto(`${base}/?lang=${lang}`, { waitUntil: 'domcontentloaded' });
    await page.waitForSelector('.jtypesel', { timeout: 60000 });
    const options = selector => page.$eval(selector, select =>
      Object.fromEntries([...select.options].map(o => [o.value, o.textContent])));
    const row = await options('.jtypesel');
    const bulk = await options('#bulktype');
    if (process.argv[3] && lang === 'zh-TW') {
      const select = await page.$('.jtypesel');
      // Show the rendered option without dispatching a joint-type edit.
      const previous = await select.evaluate(element => {
        const value = element.value;
        element.value = 'mass_only';
        return value;
      });
      await select.screenshot({ path: `${process.argv[3]}-mass-only.png` });
      await select.evaluate((element, value) => { element.value = value; }, previous);
      await page.screenshot({ path: `${process.argv[3]}-joints.png` });
    }
    await page.click('#subassemblybtn');
    await page.waitForSelector('.subasm-mode');
    const mode = await options('.subasm-mode');
    if (process.argv[3] && lang === 'zh-TW') {
      await page.screenshot({ path: `${process.argv[3]}-modes.png` });
    }
    const autoLabels = await page.evaluate(() =>
      ['parentAuto', 'driverJointAuto', 'cycleBreakAuto'].map(key => window.t('subasm.' + key)));
    const labels = (values, translated) => Object.fromEntries(values.map((value, i) =>
      [value, lang === 'en' ? value : `${translated[i]} (${value})`]));
    const expectedTypes = { ...labels(types, jointLabels), mass_only: massOnlyLabels[lang] };
    const expectedModes = labels(modes, modeLabels);
    for (const [name, actual, expected] of [
      ['joint row', row, expectedTypes], ['bulk', bulk, expectedTypes],
      ['mode', mode, expectedModes], ['automatic choices', autoLabels, Array(3).fill(expectedModes.auto)],
    ]) {
      try {
        assert.deepEqual(actual, expected);
        console.log(`PASS ${lang} ${name}`);
      } catch {
        failures.push(`${lang} ${name}: got ${JSON.stringify(actual)}, expected ${JSON.stringify(expected)}`);
      }
    }
  }
  assert.equal(failures.length, 0, failures.join('\n'));
} finally {
  await browser.close();
}
