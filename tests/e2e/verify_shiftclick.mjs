// Verify that real Shift-clicks on three distinct links share one bulk selection.
import assert from 'node:assert/strict';
import puppeteer from 'puppeteer-core';

const url = process.argv[2] ?? 'http://localhost:8090';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH
    ?? 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless: true,
  args: (process.env.CHROME_ARGS ?? '--disable-gpu').split(',').map(s => s.trim()).filter(Boolean),
});

try {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 });
  await page.waitForFunction(() =>
    document.getElementById('viewer')?.robot
    && document.getElementById('loadbackdrop')?.style.display === 'none'
    && document.getElementById('bulkbar')
    && window.sw2robot?.boxSelected, { timeout: 60000 });

  const probes = await page.evaluate(async () => {
    const { THREE } = await import('/three-setup.js');
    const { pickAxis } = await import('/camera-reroot.js');
    // The geometry-loaded handler fits the camera in the next frame.
    await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
    const viewer = document.getElementById('viewer');
    const { robot, camera } = viewer;
    const rect = viewer.getBoundingClientRect();
    robot.updateMatrixWorld(true);
    camera.updateMatrixWorld(true);
    const ray = new THREE.Raycaster();
    const points = new Map();
    // A link's projected center can land in empty space or on another link.
    // Scan the rendered view for distinct frontmost link surfaces instead.
    for (let y = Math.ceil(rect.top) + 4; y < rect.bottom && points.size < 3; y += 4) {
      for (let x = Math.ceil(rect.left) + 4; x < rect.right && points.size < 3; x += 4) {
        if (document.elementFromPoint(x, y) !== viewer.renderer.domElement
            || pickAxis({ clientX: x, clientY: y })) continue;
        ray.setFromCamera({
          x: 2 * (x - rect.left) / rect.width - 1,
          y: 1 - 2 * (y - rect.top) / rect.height,
        }, camera);
        const hit = ray.intersectObject(robot, true)
          .find(({ object }) => object.isMesh && !object.userData.sw2robotMarker);
        let link = hit?.object;
        while (link && !link.isURDFLink) link = link.parent;
        if (link && !points.has(link.name)) points.set(link.name, { name: link.name, x, y });
      }
    }
    return [...points.values()];
  });
  assert.equal(probes.length, 3, `Expected three distinct visible links: ${JSON.stringify(probes)}`);

  const selected = () => page.evaluate(() => window.sw2robot.boxSelected());
  const bulkbarShown = () => page.evaluate(() =>
    getComputedStyle(document.getElementById('bulkbar')).display !== 'none');
  const expected = [];
  await page.keyboard.down('Shift');
  for (const { name, x, y } of probes) {
    await page.mouse.click(x, y);
    expected.push(name);
    assert.deepEqual((await selected()).sort(), [...expected].sort(), `Shift-click on ${name}`);
    assert.equal(await bulkbarShown(), true, `Bulk bar after Shift-click on ${name}`);
    console.log(`PASS: Shift-click on ${name} leaves ${expected.length} links selected`);
  }

  const last = probes.at(-1);
  await page.mouse.click(last.x, last.y);
  expected.pop();
  assert.deepEqual((await selected()).sort(), expected.sort(), 'Shift-click toggles off only the clicked link');
  assert.equal(await bulkbarShown(), true);
  await page.keyboard.up('Shift');
  assert.deepEqual(errors, [], 'No page errors during Shift-click selection');
  console.log('PASS: Shift-click toggles off one link and preserves the bulk selection');
} finally {
  await browser.close();
}
