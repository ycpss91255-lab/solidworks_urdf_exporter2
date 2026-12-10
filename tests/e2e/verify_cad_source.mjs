// Run against a server opened on examples/fingertip via the editor E2E toolkit.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { resolve, join } from 'node:path';
import puppeteer from 'puppeteer-core';

const base = process.argv[2] ?? 'http://localhost:8090';
const screenshot = process.argv[3];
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
  // Change only one byte and then open the new package through the editor.
  writeFileSync(part, 'CaD');
  const response = await fetch(base + '/api/open?path=' + encodeURIComponent(work));
  assert.equal(response.status, 200);
  const info = await response.json();
  const api = await (await fetch(base + '/api/cad_source')).json();
  assert.deepEqual(info.cad_source, api);
  assert.deepEqual(api.changes, [
    { path: 'finger.SLDPRT', status: 'changed', configurations: ['Machined'] },
  ]);
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => {
    const panel = document.getElementById('cad-source-status');
    return panel && !panel.hidden && panel.textContent.includes('finger.SLDPRT (Machined)')
      && panel.querySelectorAll('li').length === 1;
  });
  await page.waitForFunction(() => document.getElementById('viewer')?.robot);
  if (screenshot) await page.screenshot({ path: screenshot });
  console.log('PASS  package open, API and editor show exactly one changed file and its configuration');
} finally {
  await browser.close();
  rmSync(temp, { recursive: true, force: true });
}
