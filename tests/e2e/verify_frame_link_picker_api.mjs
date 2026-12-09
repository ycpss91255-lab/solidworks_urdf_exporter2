// Uses the same temporary fingertip package as verify_frame_link_picker.mjs.
import assert from 'node:assert/strict';

const url = process.argv[2];
const endpoint = url + '/api/frame_links';
const selection = ['MountA', 'MountB'];
const get = async () => {
  const response = await fetch(endpoint);
  assert.equal(response.status, 200, 'the frame links JSON endpoint is available');
  return response.json();
};
const post = names => fetch(endpoint, {
  method: 'POST',
  headers: { 'Content-Type': 'application/json' },
  body: JSON.stringify({ names }),
});
const frames = async () => {
  const info = await (await fetch(url + '/api/info')).json();
  const urdf = await (await fetch(new URL(info.urdf, url))).text();
  return [...urdf.matchAll(/<!-- sw2robot-cad-frame: (.*?) -->/g)]
    .map(match => JSON.parse(match[1])).sort();
};

if (process.argv.includes('--required')) {
  assert.deepEqual((await get()).required, ['MountC']);
  assert.equal((await post(selection)).status, 400);
  assert.deepEqual(await frames(), ['MountC']);
  assert.equal((await post([...selection, 'MountC'])).status, 200);
  assert.deepEqual(await frames(), [...selection, 'MountC']);
  assert.equal((await post(['MountC'])).status, 200);
  console.log('PASS: the API protects a CAD frame referenced by a sensor');
  process.exit(0);
}

assert.deepEqual((await get()).names, []);
for (const invalid of ['all', ['Unknown'], ['MountA', 'MountA']]) {
  assert.equal((await post(invalid)).status, 400);
}
assert.equal((await post(selection)).status, 200);
assert.deepEqual((await get()).names, selection);
assert.deepEqual(await frames(), selection);
assert.equal((await post([])).status, 200);
assert.deepEqual(await frames(), []);
console.log('PASS: frame links JSON API validates, saves and rebuilds the selection');
