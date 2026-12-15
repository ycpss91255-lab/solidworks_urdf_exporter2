import { openMassList } from './mass-editor.js';
import { rows } from './joint-rows.js';
import { selectLink } from './link-info.js';

const pill = document.getElementById('notice-pill');
const popover = document.getElementById('notices');
const cad = document.getElementById('notice-cad');
const mass = document.getElementById('notice-mass');
const checks = document.getElementById('notice-checks');
const hidden = document.getElementById('hidden-export-diagnostics');
const limits = document.getElementById('default-actuator-diagnostics');

function setOpen(open) {
  popover.hidden = !open;
  pill.setAttribute('aria-expanded', String(open));
}

pill.addEventListener('click', () => setOpen(popover.hidden));
document.addEventListener('click', event => {
  if (!popover.hidden && !pill.contains(event.target) && !popover.contains(event.target)) {
    setOpen(false);
  }
}, true);
document.addEventListener('keydown', event => {
  if (event.key !== 'Escape' || popover.hidden) return;
  event.stopPropagation();
  setOpen(false);
  pill.focus();
}, true);

function updateCounts() {
  const labels = [t('notice.title')];
  for (const [index, group] of [...popover.children].entries()) {
    let count = 0;
    for (const type of group.querySelectorAll(':scope > div:not([hidden])')) {
      count += type.matches('.notice-row') ? 1 : type.querySelectorAll('.notice-row').length;
    }
    const badge = pill.children[index];
    group.hidden = badge.hidden = !count;
    badge.dataset.count = String(count);
    badge.querySelector('b').textContent = count;
    if (count) labels.push(group.querySelector('strong').textContent + ' ' + count);
  }
  pill.title = labels[0];
  pill.setAttribute('aria-label', labels.join(', '));
  popover.setAttribute('aria-label', labels[0]);
  pill.hidden = labels.length === 1;
  if (pill.hidden) setOpen(false);
}

const cadButton = cad.querySelector('button');
cadButton.setAttribute('aria-controls', 'cad-source-status');
cadButton.setAttribute('aria-expanded', 'false');
cadButton.addEventListener('click', () => {
  cadButton.setAttribute('aria-expanded', String(cadButton.getAttribute('aria-expanded') !== 'true'));
});

export function showCadNotice(status, label) {
  cad.hidden = !label || status === 'unchanged';
  cad.querySelector('span').textContent = label;
  const error = ['invalid_manifest', 'source_unavailable', 'package_unavailable'].includes(status);
  const heading = document.querySelector(error ? '#notice-error strong' : '#notice-warning strong');
  if (heading.nextElementSibling !== cad) heading.after(cad);
  updateCounts();
}

mass.querySelector('button').addEventListener('click', () => {
  setOpen(false);
  openMassList();
});

export function showMassNotice(count) {
  mass.hidden = !count;
  mass.querySelector('span').textContent = count ? t('mass.needReview', {n: count}) : '';
  updateCounts();
}

function entry(label, detail, action) {
  const item = document.createElement('li');
  const row = document.createElement('div');
  row.className = 'notice-row';
  const text = document.createElement('span');
  text.textContent = label;
  const button = document.createElement('button');
  button.dataset.i18n = 'notice.go';
  button.textContent = t('notice.go');
  const more = document.createElement('small');
  more.hidden = true;
  more.textContent = detail;
  if (action) more.dataset.i18n = 'notice.unavailable';
  else button.setAttribute('aria-expanded', 'false');
  button.addEventListener('click', () => {
    if (action?.()) return;
    more.hidden = !more.hidden;
    button.setAttribute('aria-expanded', String(!more.hidden));
  });
  row.append(text, button);
  item.append(row, more);
  return item;
}

function replaceRows(panel, items) {
  panel.querySelector('ul').replaceChildren(...items);
  panel.hidden = !items.length;
}

const array = value => Array.isArray(value) ? value : [];
const named = value => typeof value === 'string' && value.trim();

export function showExportDiagnostics(data) {
  replaceRows(hidden, array(data?.dropped_hidden_components)
    .filter(part => named(part?.name))
    .map(({name, subassembly_path: path}) => entry(name, path ? path + '/' + name : name)));
  const joints = [];
  for (const item of array(data?.default_actuator_limits)) {
    if (!named(item?.joint)) continue;
    const values = Object.entries(item.limits ?? {})
      .filter(([key, value]) => ['effort', 'velocity'].includes(key) && Number.isFinite(value))
      .map(([key, value]) => key + '=' + value);
    if (!values.length) continue;
    const joint = item.joint;
    joints.push(entry(joint + ': ' + values.join(', '), t('notice.unavailable'), () => {
      const child = rows.get(joint)?.child;
      if (!child) return false;
      setOpen(false);
      selectLink(child);
      return true;
    }));
  }
  replaceRows(limits, joints);
  updateCounts();
}

export function showMountChecks(instances) {
  const items = [];
  for (const instance of array(instances)) {
    if (!named(instance?.name) || instance.mount?.cad_source_check_skipped !== true) continue;
    const key = 'subasm.packageCadSourceSkipped';
    const item = entry(instance.name, t(key));
    item.querySelector('small').dataset.i18n = key;
    items.push(item);
  }
  replaceRows(document.getElementById('notice-mounts'), items);
  updateCounts();
}

// An edit, clear, new package or subsequent export invalidates late progress.
let exportGeneration = 0;

export function resetExportChecks() {
  const generation = ++exportGeneration;
  replaceRows(checks, []);
  updateCounts();
  return messages => {
    if (generation === exportGeneration) showExportChecks(messages);
  };
}

function showExportChecks(messages) {
  const items = [];
  for (const check of array(messages)) {
    if (!named(check?.message) || !['skipped', 'missing'].includes(check.kind)) continue;
    const key = 'notice.' + check.kind;
    const item = entry(t(key), check.message);
    item.querySelector('span').dataset.i18n = key;
    items.push(item);
  }
  replaceRows(checks, items);
  updateCounts();
}
