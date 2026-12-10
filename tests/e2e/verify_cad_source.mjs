// Run against a server opened on examples/fingertip via the editor E2E toolkit.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { resolve, join } from 'node:path';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const screenshot = process.argv[3];
const clearedScreenshot = process.argv[4];
const temp = mkdtempSync(join(tmpdir(), 'cad-source-'));
const work = join(temp, 'fingertip');
const part = join(temp, 'finger.SLDPRT');
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH,
  args: (process.env.CHROME_ARGS ?? '').split(',').filter(Boolean),
});
try {
  execFileSync('python', ['-c', `
import sys
from pathlib import Path
from shutil import copytree
from sw2robot.exporter.cad_source import make_manifest, save_manifest
from sw2robot.exporter.export import build

fixture, work, part = map(Path, sys.argv[1:])
copytree(fixture, work)
root = part.with_name("fingertip.SLDASM")
root.write_bytes(b"CAD")
part.write_bytes(b"CAD")
build(work, check_geometry=False)
save_manifest(work, make_manifest(
    work, root, "Default", [(part, "Machined")], "34.0", "0.1",
))
`, resolve('../../examples/fingertip'), work, part]);
  const page = await browser.newPage();
  await page.setViewport({ width: 1500, height: 900 });
  await page.evaluateOnNewDocument(() => localStorage.setItem('sw2robot.lang', 'en'));
  await page.goto(base, { waitUntil: 'domcontentloaded' });
  const response = await fetch(base + '/api/open?path=' + encodeURIComponent(work));
  assert.equal(response.status, 200);
  const info = await response.json();
  assert.equal(info.cad_source.status, 'unchanged');
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => document.getElementById('viewer')?.robot
    && document.querySelector('#cad-source-status span')?.textContent === 'CAD source: unchanged');

  writeFileSync(part, 'CaD');
  const api = await (await fetch(base + '/api/cad_source')).json();
  assert.deepEqual(api.changes, [
    { path: 'finger.SLDPRT', status: 'changed', configurations: ['Machined'] },
  ]);
  // Refresh the report while retaining the package-open info, just as a rebuild does.
  const observed = await page.evaluate(async () => {
    const { refreshCadSource } = await import('/cad-source.js');
    const { loadRobot } = await import('/load.js');
    const { packageState } = await import('/state.js');
    const panel = document.getElementById('cad-source-status');
    await refreshCadSource();
    const changed = panel.querySelector('li')?.textContent;
    window.setLang('zh-TW');
    const localized = panel.querySelector('span').textContent;
    const localizedFile = panel.querySelector('li')?.textContent;
    window.setLang('en');
    loadRobot(packageState.currentInfo, { keepPose: false });
    return { changed, localized, localizedFile, normal: panel.querySelector('span').textContent };
  });
  assert.deepEqual(observed, {
    changed: 'finger.SLDPRT (Machined) \u2014 changed',
    localized: 'CAD \u4f86\u6e90\uff1a\u5df2\u8b8a\u66f4',
    localizedFile: 'finger.SLDPRT (Machined) \u2014 \u5df2\u8b8a\u66f4',
    normal: 'CAD source: changed',
  });
  await page.waitForFunction(() => document.getElementById('viewer')?.robot);
  if (screenshot) {
    await page.evaluate(() => window.setLang('zh-TW'));
    await page.screenshot({ path: screenshot });
  }
  console.log('PASS  CAD change stays visible across language switches and return to the normal robot');
  await page.evaluate(() => window.setLang('en'));
  await page.click('#clearview');
  const cleared = await page.evaluate(async () => {
    const { packageState } = await import('/state.js');
    const panel = document.getElementById('cad-source-status');
    const clearedBeforeTranslation = panel.hidden && !panel.textContent.trim();
    // Export completion requests another report even after the viewer is cleared.
    const { refreshCadSource } = await import('/cad-source.js');
    await refreshCadSource();
    const clearedAfterExportRefresh = panel.hidden && !panel.textContent.trim();
    window.setLang('zh-TW');
    return {
      robotCleared: !document.getElementById('viewer').robot,
      packageCleared: packageState.currentInfo === null,
      clearedBeforeTranslation,
      clearedAfterExportRefresh,
      clearedAfterTranslation: panel.hidden && !panel.textContent.trim(),
    };
  });
  assert.deepEqual(cleared, {
    robotCleared: true,
    packageCleared: true,
    clearedBeforeTranslation: true,
    clearedAfterExportRefresh: true,
    clearedAfterTranslation: true,
  });
  if (clearedScreenshot) await page.screenshot({ path: clearedScreenshot });
  console.log('PASS  a late export refresh and a language switch leave the cleared CAD report hidden');
} finally {
  await browser.close();
  rmSync(temp, { recursive: true, force: true });
}
