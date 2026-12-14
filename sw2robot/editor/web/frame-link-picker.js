import { viewer } from './dom.js';
import { makeTriad } from './frames.js';
import { loadRobot } from './load.js';
import { resetOverrides } from './reset-overrides.js';
import { packageState } from './state.js';
import { THREE } from './three-setup.js';

const picker = document.getElementById('frame-link-picker');
const search = document.getElementById('frame-link-search');
const rows = document.getElementById('frame-link-rows');
const apply = document.getElementById('frame-link-apply');
const reset = document.getElementById('frame-link-reset');
const status = document.getElementById('frame-link-status');
const none = document.getElementById('frame-link-none');
const all = document.getElementById('frame-link-all');
let data = null;
let selected = new Set();
let resetRow = false;
let busy = false;
let marker = null;
let previewButton = null;
let generation = 0;

function clearPreview() {
  if (!marker) return;
  marker.removeFromParent();
  marker.traverse(node => {
    node.geometry?.dispose();
    node.material?.dispose();
  });
  marker = null;
  previewButton?.setAttribute('aria-pressed', 'false');
  previewButton = null;
  viewer.redraw();
}

function highlight(frame, button) {
  const wasActive = previewButton === button;
  clearPreview();
  const parent = viewer.robot?.links[frame.parent];
  if (!parent || wasActive) return;
  marker = makeTriad(0.035, 0.001);
  marker.position.fromArray(frame.xyz);
  marker.quaternion.setFromEuler(new THREE.Euler(...frame.rpy, 'ZYX'));
  parent.add(marker);
  previewButton = button;
  button.setAttribute('aria-pressed', 'true');
  viewer.redraw();
}

function render() {
  clearPreview();
  rows.replaceChildren();
  apply.disabled = none.disabled = all.disabled = busy || !data?.frames.length;
  reset.disabled = busy || !data;
  search.setAttribute('aria-label', t('frameLinks.search'));
  if (!data) return;
  const required = new Set(data.required);
  const defaults = new Set(data.default_names);
  const filter = search.value.trim().toLocaleLowerCase();
  let previous = null;
  let group;
  for (const frame of data.frames) {
    if (![frame.instance, frame.name].some(text => text.toLocaleLowerCase().includes(filter))) {
      continue;
    }
    if (previous !== frame.instance) {
      group = document.createElement('fieldset');
      const legend = document.createElement('legend');
      legend.textContent = frame.instance;
      group.append(legend);
      rows.append(group);
      previous = frame.instance;
    }
    const row = document.createElement('div');
    row.dataset.frameName = frame.name;
    const label = document.createElement('label');
    const box = document.createElement('input');
    box.type = 'checkbox';
    box.checked = selected.has(frame.name);
    box.disabled = busy || required.has(frame.name);
    box.addEventListener('change', () => {
      if (box.checked) selected.add(frame.name);
      else selected.delete(frame.name);
      for (const other of rows.querySelectorAll('input')) {
        other.checked = selected.has(other.closest('[data-frame-name]').dataset.frameName);
      }
    });
    label.append(box, frame.name);
    if (required.has(frame.name)) label.append(` (${t('frameLinks.required')})`);
    const preview = document.createElement('button');
    preview.textContent = t('frameLinks.highlight');
    preview.setAttribute('aria-pressed', 'false');
    preview.addEventListener('click', () => highlight(frame, preview));
    const resetItem = document.createElement('button');
    resetItem.className = 'frame-link-row-reset';
    resetItem.textContent = t('common.resetDefault');
    resetItem.disabled = busy || required.has(frame.name);
    resetItem.addEventListener('click', () => {
      resetRow = true;
      if (defaults.has(frame.name)) selected.add(frame.name);
      else selected.delete(frame.name);
      render();
    });
    row.append(label, preview, resetItem);
    group.append(row);
  }
}

export function translateFrameLinkPicker() {
  if (!picker.open) return;
  render();
  if (status.dataset.message) status.textContent = t(status.dataset.message);
}

function showStatus(message = '', error = '') {
  status.dataset.message = message;
  status.textContent = message ? t(message) : error;
}

async function request(options) {
  const response = await fetch('/api/frame_links', options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || response.statusText);
  return result;
}

export function resetFrameLinkPicker(info) {
  generation++;
  picker.hidden = info?.mode !== 'cad';
  picker.open = false;
  search.value = '';
  showStatus();
  data = null;
  busy = false;
  render();
}

picker.addEventListener('toggle', async () => {
  clearPreview();
  if (!picker.open || picker.hidden || busy) return;
  const stamp = ++generation;
  data = null;
  render();
  showStatus('frameLinks.loading');
  try {
    const result = await request();
    if (stamp !== generation || !picker.open) return;
    data = result;
    resetRow = false;
    selected = new Set([...data.names, ...data.required]);
    showStatus(data.frames.length ? '' : 'frameLinks.empty');
    render();
  } catch (error) {
    if (stamp === generation) showStatus('', error.message);
  }
});

viewer.addEventListener('urdf-change', clearPreview);
viewer.addEventListener('urdf-processed', clearPreview);
search.addEventListener('input', render);
none.addEventListener('click', () => {
  resetRow = false;
  selected = new Set(data.required);
  render();
});
all.addEventListener('click', () => {
  resetRow = false;
  selected = new Set(data.frames.map(frame => frame.name));
  render();
});

async function save(resetToDefault) {
  const stamp = generation;
  busy = true;
  showStatus('frameLinks.rebuilding');
  render();
  try {
    resetToDefault ||= resetRow && data.default_names.length === selected.size
      && data.default_names.every(name => selected.has(name));
    if (resetToDefault) await resetOverrides('frame_links');
    const result = await request(resetToDefault ? undefined : {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ names: [...selected] }),
    });
    if (stamp !== generation) return;
    data = result;
    resetRow = false;
    selected = new Set([...data.names, ...data.required]);
    showStatus('frameLinks.saved');
    loadRobot(packageState.currentInfo, { keepPose: true });
  } catch (error) {
    if (stamp === generation) showStatus('', error.message);
  } finally {
    if (stamp === generation) {
      busy = false;
      render();
    }
  }
}
apply.addEventListener('click', () => save(false));
reset.addEventListener('click', () => {
  if (confirm(t('reset.confirm', { scope: t('reset.frameLinks') }))) save(true);
});
