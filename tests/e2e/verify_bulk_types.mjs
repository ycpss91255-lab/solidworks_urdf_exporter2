// Verify optimistic bulk joint-type updates and persistence on the quadruped.
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import puppeteer from 'puppeteer-core';

const [url = 'http://localhost:8090', configPath] = process.argv.slice(2);
if (!configPath) {
  throw new Error('Usage: node verify_bulk_types.mjs <editor-url> <joints.yaml>');
}

function readConfig() {
  return JSON.parse(execFileSync('python', [
    '-c', 'import json, sys, yaml; print(json.dumps(yaml.safe_load(sys.stdin.buffer)))',
  ], { input: readFileSync(configPath), encoding: 'utf8' }));
}

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH
    ?? 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless: true,
  args: process.env.CHROME_ARGS?.split(',') ?? ['--disable-gpu'],
});

let failures = 0;
function check(label, ok, details = '') {
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${label}${details ? ' -- ' + details : ''}`);
  if (!ok) failures += 1;
}

try {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60_000 });
  await page.waitForFunction(() => {
    const robot = document.querySelector('#viewer').robot;
    return robot && [...document.querySelectorAll('.joint .jtypesel')]
      .filter(select => select.value !== 'fixed').length >= 3;
  }, { timeout: 60_000 });

  const waitForSave = () => page.waitForResponse(response =>
    new URL(response.url()).pathname === '/api/set_types'
    && response.request().method() === 'POST', { timeout: 60_000 });

  async function checkSave(label, pending, expectedCount) {
    const response = await pending;
    const result = await response.json();
    const request = JSON.parse(await response.request().fetchPostData());
    const requested = request.changes.map(change => change.name);
    const applied = result.applied ?? [];
    check(`${label}: server saved the complete batch`,
      response.ok() && requested.length === expectedCount
      && applied.length === expectedCount && !(result.missed?.length)
      && requested.every(name => applied.includes(name)),
      JSON.stringify({ status: response.status(), ...result }));
    await page.evaluate(async () => {
      const { typePersistChain } = await import('/joint-type.js');
      await typePersistChain;
    });
  }

  const sidebarSave = waitForSave();
  const sidebar = await page.evaluate(() => {
    const viewer = document.querySelector('#viewer');
    const robot = viewer.robot;
    const movable = () => Object.values(robot.joints)
      .filter(joint => joint.jointType !== 'fixed' && !joint.mimicJoint).length;
    const before = movable();
    const targets = [];
    for (const row of document.querySelectorAll('.joint')) {
      const select = row.querySelector('.jtypesel');
      const pick = row.querySelector('.pick');
      if (!select || select.value === 'fixed' || !pick) continue;
      pick.checked = true;
      targets.push(row.querySelector('.jname').textContent.trim());
      if (targets.length === 3) break;
    }
    document.querySelector('#bulktype').value = 'fixed';
    document.querySelector('#bulkset').click();
    return { targets, before, after: movable(), same: viewer.robot === robot };
  });
  check('sidebar: all three selected joints flip synchronously',
    sidebar.targets.length === 3 && sidebar.after === sidebar.before - 3);
  check('sidebar: robot object is unchanged', sidebar.same);
  await checkSave('sidebar', sidebarSave, 3);

  const saved = readConfig();
  const children = new Map(saved.joints.map(joint => [joint.child, joint.type]));
  const stableNames = new Map(Object.entries(saved.link_names ?? {})
    .map(([child, display]) => [display, child]));
  const selectedChildren = sidebar.targets.map(display => stableNames.get(display) ?? display);
  check('sidebar: exactly the selected joints are fixed in joints.yaml',
    selectedChildren.length === 3 && selectedChildren.every(child => children.get(child) === 'fixed')
    && [...children.values()].filter(type => type === 'fixed').length === 3,
    selectedChildren.join(', '));

  const boxSave = waitForSave();
  const box = await page.evaluate(() => {
    const viewer = document.querySelector('#viewer');
    const robot = viewer.robot;
    window.sw2robot.boxSelect();
    window.sw2robot.bulkType('fixed');
    const movable = Object.values(robot.joints)
      .filter(joint => joint.jointType !== 'fixed' && !joint.mimicJoint).length;
    return { movable, same: viewer.robot === robot };
  });
  check('box-select: remaining joints flip synchronously', box.movable === 0);
  check('box-select: robot object is unchanged', box.same);
  await checkSave('box-select', boxSave, sidebar.after);

  const finalJoints = new Map(readConfig().joints.map(joint => [joint.child, joint.type]));
  check('box-select: all fixture joints are fixed in joints.yaml',
    finalJoints.size === sidebar.before
    && [...children.keys()].every(child => finalJoints.get(child) === 'fixed'));
  check('no page errors during bulk type changes', errors.length === 0, errors.join(' | '));
} finally {
  await browser.close();
}

console.log(failures ? `${failures} FAILED` : 'ALL PASSED');
process.exitCode = failures ? 1 : 0;
