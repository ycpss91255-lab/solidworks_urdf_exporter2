import assert from 'node:assert/strict';
import {EventEmitter} from 'node:events';
import {test} from 'node:test';
import {waitForEditor} from './wait-for-editor.mjs';

const url = 'http://localhost:8090/?lang=en';
const ready = () => true;

test('preserves the navigation and readiness options', async () => {
  const page = new EventEmitter();
  const calls = [];
  page.goto = (...args) => calls.push(args);
  page.waitForFunction = (...args) => calls.push(args);
  const navigation = {waitUntil: 'domcontentloaded'};
  await waitForEditor(page, url, ready, {navigation, args: ['travel']});
  assert.deepEqual(calls, [[url, navigation], [ready, {timeout: 60000}, 'travel']]);
  for (const event of ['requestfailed', 'response', 'pageerror']) {
    assert.equal(page.listenerCount(event), 0);
  }
});

for (const [registered, robot, stage] of [
  [false, false, 'custom element registration'],
  [true, false, 'robot loading'],
  [true, true, 'joint slider'],
]) {
  test(`reports ${stage} with browser evidence`, async () => {
    const page = new EventEmitter();
    const timeout = new Error('Waiting failed: 60000ms exceeded');
    timeout.name = 'TimeoutError';
    page.goto = () => {
      page.emit('requestfailed', {
        url: () => 'https://unpkg.com/example.js',
        failure: () => ({errorText: 'net::ERR_CONNECTION_RESET'}),
      });
      page.emit('response', {url: () => 'http://localhost/model.urdf?v=1', status: () => 503});
      page.emit('pageerror', new Error('Module import failed'));
    };
    page.waitForFunction = () => { throw timeout; };
    page.evaluate = () => ({registered, robot});
    await assert.rejects(waitForEditor(page, url, ready, {stage: 'joint slider'}), error => {
      assert.equal(error.cause, timeout);
      for (const evidence of [stage, 'net::ERR_CONNECTION_RESET', 'model.urdf?v=1',
        '503', 'Module import failed']) {
        assert.ok(error.message.includes(evidence), error.message);
      }
      return true;
    });
    for (const event of ['requestfailed', 'response', 'pageerror']) {
      assert.equal(page.listenerCount(event), 0);
    }
  });
}
