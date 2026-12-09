import { viewer } from './dom.js';
import { loadRobot } from './load.js';
import { refreshHistory } from './root-frame.js';
import { packageState } from './state.js';
import { dockPanelBelowViews } from './subassembly-choices.js';

const endpoint = '/api/cad_motion';
const button = document.getElementById('cadmotionbtn');
const controls = {
  solving: ['rigid', 'flexible'],
  lock_rotation: ['true', 'false'],
};
const valueLabel = {
  rigid: 'rigid', flexible: 'flexible', true: 'locked', false: 'free',
};

function element(tag, label) {
  const node = document.createElement(tag);
  if (label) { node.textContent = t(label); }
  return node;
}

async function request(edit) {
  const response = await fetch(endpoint, edit && {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(edit),
  });
  const data = await response.json();
  if (!response.ok) { throw new Error(data.error ?? response.status); }
  return data;
}

function addControl(container, fieldset, kind, row, info, error) {
  const label = element('label');
  label.className = 'cadmotion-row';
  const name = element('span');
  name.textContent = kind === 'solving' ? row.key
    : [row.instance, row.a + ' ↔ ' + row.b + ' (' + row.ordinal + ')']
      .filter(Boolean).join(' / ');
  const input = element('select');
  input.dataset.kind = kind;
  input.setAttribute('aria-label', t('cadMotion.' + kind) + ' · ' + name.textContent);
  input.add(new Option(t('cadMotion.fromCad'), ''));
  for (const value of controls[kind]) {
    input.add(new Option(t('cadMotion.' + valueLabel[value]), value));
  }
  const source = element('small');
  const show = current => {
    input.dataset.source = current.source;
    input.value = current.source === 'override' ? String(current.effective) : '';
    const effective = valueLabel[current.effective] ?? 'unknown';
    source.textContent = t('cadMotion.' + current.source) + ' · ' + t('cadMotion.' + effective);
  };
  show(row);
  input.addEventListener('change', async () => {
    const selected = input.value;
    const value = selected === '' ? null : kind === 'solving' ? selected : selected === 'true';
    fieldset.disabled = true;
    error.textContent = '';
    try {
      row = await request({ kind, key: row.key, value });
      if (packageState.currentInfo === info) {
        loadRobot(info, { keepPose: true });
        refreshHistory();
      }
    } catch (failure) {
      error.textContent = failure.message;
    } finally {
      show(row);
      fieldset.disabled = false;
    }
  });
  label.append(name, input, source);
  container.append(label);
}

export async function openCadMotion() {
  const info = packageState.currentInfo;
  if (info?.mode !== 'cad') { return; }
  document.getElementById('cadmotionpanel')?.remove();
  const panel = element('div');
  panel.id = 'cadmotionpanel';
  const card = element('div');
  card.className = 'card';
  const close = element('button', 'common.close');
  close.addEventListener('click', () => panel.remove());
  const fieldset = element('fieldset');
  const error = element('p');
  error.setAttribute('role', 'alert');
  card.append(element('h3', 'cadMotion.title'), fieldset, error, close);
  panel.append(card);
  viewer.parentElement.append(panel);
  dockPanelBelowViews(panel);
  try {
    const rows = await request();
    if (packageState.currentInfo !== info) { panel.remove(); return; }
    for (const kind of Object.keys(controls)) {
      const section = element('details');
      section.open = true;
      section.append(element('summary', 'cadMotion.' + kind));
      for (const row of rows[kind]) {
        addControl(section, fieldset, kind, row, info, error);
      }
      if (!rows[kind].length) { section.append(element('p', 'cadMotion.empty')); }
      fieldset.append(section);
    }
  } catch (failure) {
    error.textContent = failure.message;
  }
}

button.addEventListener('click', openCadMotion);
