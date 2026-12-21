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

function refreshPackage(info) {
  if (packageState.currentInfo === info) {
    loadRobot(info, { keepPose: true });
    refreshHistory();
  }
}

function addStaleNotice(container, overrides) {
  container.querySelector('.cadmotion-stale')?.remove();
  const list = element('ul');
  for (const kind of Object.keys(controls)) {
    for (const [key, value] of Object.entries(overrides?.[kind] ?? {})) {
      const item = element('li');
      const setting = element('code');
      setting.textContent = key;
      item.append(t('cadMotion.' + kind) + ' · ', setting,
        ' · ' + t('cadMotion.' + valueLabel[value]));
      list.append(item);
    }
  }
  if (!list.childElementCount) { return; }
  const notice = element('div');
  notice.className = 'cadmotion-stale';
  notice.setAttribute('role', 'status');
  notice.append(element('strong', 'cadMotion.staleTitle'), list,
    element('p', 'cadMotion.staleHelp'));
  container.prepend(notice);
}

function addControl(container, fieldset, kind, row, info, error) {
  const topLevel = kind === 'solving' && row.key === '';
  const label = element('label');
  label.className = 'cadmotion-row';
  const name = element('span');
  name.textContent = kind === 'solving' ? (topLevel ? t('cadMotion.topLevel') : row.key)
    : [row.instance, row.a + ' ↔ ' + row.b + ' (' + row.ordinal + ')']
      .filter(Boolean).join(' / ');
  const input = element('select');
  input.dataset.kind = kind;
  if (topLevel) { input.dataset.topLevel = ''; }
  input.setAttribute('aria-label', t('cadMotion.' + kind) + ' · ' + name.textContent);
  const fallback = row.honor_cad === false ? 'cadMotion.default' : 'cadMotion.fromCad';
  input.add(new Option(t(topLevel ? 'cadMotion.normal' : fallback), ''));
  for (const value of topLevel ? ['rigid'] : controls[kind]) {
    input.add(new Option(t('cadMotion.' + valueLabel[value]), value));
  }
  const source = element('small');
  const show = current => {
    row = current;
    input.dataset.source = current.source;
    const normal = topLevel && current.effective !== 'rigid';
    input.value = current.source === 'override' && !normal ? String(current.effective) : '';
    const effective = valueLabel[current.effective] ?? 'unknown';
    const labelKey = current.source === 'cad' && current.honor_cad === false
      ? 'default' : current.source;
    source.textContent = normal
      ? t('cadMotion.normal')
      : t('cadMotion.' + labelKey) + ' · ' + t('cadMotion.' + effective);
  };
  show(row);
  input.addEventListener('change', async () => {
    const selected = input.value;
    const value = selected === '' ? null : kind === 'solving' ? selected : selected === 'true';
    fieldset.disabled = true;
    error.textContent = '';
    try {
      row = await request({ kind, key: row.key, value });
      refreshPackage(info);
    } catch (failure) {
      error.textContent = failure.message;
    } finally {
      show(row);
      fieldset.disabled = false;
    }
  });
  label.append(name, input, source);
  container.append(label);
  return show;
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
    addStaleNotice(fieldset, rows.stale_overrides);
    const showTopLevel = addControl(fieldset, fieldset, 'solving', rows.top_level, info, error);
    for (const kind of Object.keys(controls)) {
      const section = element('details');
      section.open = true;
      section.append(element('summary', 'cadMotion.' + kind));
      const controlsByKey = new Map();
      function addSectionAction(action, label) {
        const button = element('button', label);
        button.type = 'button';
        button.dataset.action = action;
        button.addEventListener('click', async () => {
          if (action.startsWith('reset_')
              && !confirm(t('reset.confirm', { scope: t(label) }))) return;
          fieldset.disabled = true;
          error.textContent = '';
          try {
            const updated = await request({ action });
            for (const row of updated[kind]) { controlsByKey.get(row.key)?.(row); }
            if (kind === 'solving') { showTopLevel(updated.top_level); }
            addStaleNotice(fieldset, updated.stale_overrides);
            refreshPackage(info);
          } catch (failure) {
            error.textContent = failure.message;
          } finally {
            fieldset.disabled = false;
          }
        });
        section.append(button);
      }
      if (kind === 'lock_rotation' && rows[kind].length) {
        addSectionAction('lock_all_concentric', 'cadMotion.lockAll');
      }
      addSectionAction('reset_' + kind,
        kind === 'solving' ? 'reset.solving' : 'reset.lockRotation');
      for (const row of rows[kind]) {
        controlsByKey.set(row.key, addControl(section, fieldset, kind, row, info, error));
      }
      if (!rows[kind].length) { section.append(element('p', 'cadMotion.empty')); }
      fieldset.append(section);
    }
  } catch (failure) {
    error.textContent = failure.message;
  }
}

button.addEventListener('click', openCadMotion);
