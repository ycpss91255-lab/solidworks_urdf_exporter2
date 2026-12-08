import {TimeoutError} from 'puppeteer-core';

async function editorState(page) {
  let timer;
  try {
    return await Promise.race([
      page.evaluate(() => {
        const viewer = document.querySelector('urdf-manipulator');
        return {
          document: document.readyState,
          registered: !!customElements.get('urdf-manipulator'),
          robot: !!viewer?.robot,
          urdf: viewer?.getAttribute('urdf') ?? null,
        };
      }),
      new Promise(resolve => {
        timer = setTimeout(() => resolve({unavailable: 'page evaluation timed out'}), 2000);
      }),
    ]);
  } catch (error) {
    return {unavailable: error.message};
  } finally {
    clearTimeout(timer);
  }
}

export async function waitForEditor(page, url, predicate, {
  navigation = {waitUntil: 'domcontentloaded'},
  args = [],
  stage = 'readiness predicate',
} = {}) {
  const evidence = {failedRequests: [], editorResponses: [], httpErrors: [], pageErrors: []};
  const record = (entries, entry) => {
    if (entries.length === 12) entries.shift();
    entries.push(entry);
  };
  const listeners = {
    requestfailed: request => record(evidence.failedRequests, {
      url: request.url(), error: request.failure()?.errorText,
    }),
    response: response => {
      const {pathname} = new URL(response.url());
      const entry = {url: response.url(), status: response.status()};
      if (pathname === '/api/info' || pathname.endsWith('.urdf')) {
        record(evidence.editorResponses, entry);
      } else if (entry.status >= 400) {
        record(evidence.httpErrors, entry);
      }
    },
    pageerror: error => record(evidence.pageErrors, error.message),
  };
  for (const [event, listener] of Object.entries(listeners)) page.on(event, listener);

  let navigated = false;
  try {
    await page.goto(url, navigation);
    navigated = true;
    await page.waitForFunction(predicate, {timeout: 60000}, ...args);
  } catch (error) {
    if (!(error instanceof TimeoutError)) throw error;
    const state = await editorState(page);
    let stalled = 'navigation';
    if (navigated) {
      stalled = state.unavailable ? 'unknown stage' : stage;
      if (state.registered === false) stalled = 'custom element registration';
      else if (state.robot === false) stalled = 'robot loading';
    }
    throw new Error(`Editor readiness timed out at ${stalled}. ${JSON.stringify({state, ...evidence})}`,
      {cause: error});
  } finally {
    for (const [event, listener] of Object.entries(listeners)) page.off(event, listener);
  }
}
