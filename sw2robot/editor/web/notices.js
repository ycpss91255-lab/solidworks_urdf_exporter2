import { openMassList } from './mass-editor.js';
import { ownLinkBox } from './axis-markers.js';
import { setOpen as openGroup, setTreeViewMode } from './cad-tree.js';
import { setViewDir } from './camera-reroot.js';
import { viewer } from './dom.js';
import { isSingleDof } from './joint-types.js';
import { jointLinkOf } from './joint-rows.js';
import { packageState, treeState } from './state.js';
import { THREE } from './three-setup.js';
import { selectLink } from './link-info.js';

const pill = document.getElementById('notice-pill');
const popover = document.getElementById('notices');
const cad = document.getElementById('notice-cad');
const mass = document.getElementById('notice-mass');
const checks = document.getElementById('notice-checks');
const hidden = document.getElementById('hidden-export-diagnostics');
const limits = document.getElementById('default-actuator-diagnostics');

function setOpen(open) {
  if (open) refreshLimitLabels();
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

function entry(label, detail, action, hint) {
  const item = document.createElement('li');
  const row = document.createElement('div');
  row.className = 'notice-row';
  const text = document.createElement('span');
  text.textContent = label;
  const button = document.createElement('button');
  button.dataset.i18n = action ? 'notice.go' : 'notice.details';
  button.textContent = t(button.dataset.i18n);
  if (hint) {
    const advice = document.createElement('span');
    advice.dataset.i18n = hint;
    advice.textContent = t(hint);
    text.append(' — ', advice);
  }
  const more = document.createElement('small');
  more.hidden = true;
  more.textContent = detail;
  button.setAttribute('aria-expanded', 'false');
  button.addEventListener('click', () => {
    if (action) {
      const reason = action();
      if (!reason) { setOpen(false); return; }
      more.dataset.i18n = reason;
      more.textContent = t(reason);
      more.hidden = false;
    } else more.hidden = !more.hidden;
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

function navigate(link, part = null) {
  const robot = viewer.robot;
  if (!robot?.links[link] || treeState.robotViewMode === 'collapsed_preview') {
    return 'notice.noParent';
  }
  robot.updateMatrixWorld(true);
  const box = ownLinkBox(robot.links[link], new THREE.Box3());
  if (box.isEmpty()) box.expandByPoint(robot.links[link].getWorldPosition(new THREE.Vector3()));
  if (![...box.min, ...box.max].every(Number.isFinite)) return 'notice.noParent';
  if (treeState.playMode) document.getElementById('playmode').click();
  packageState.omittedPart = part;
  if (part?.parent) {
    const path = part.parent.split('/');
    for (let i = 1; i <= path.length; i++) openGroup(path.slice(0, i).join('/'), true);
  }
  setTreeViewMode(part ? 'cad' : 'expanded');
  const filter = document.getElementById('jfilter');
  filter.value = '';
  filter.dispatchEvent(new Event('input'));
  selectLink(link);
  const target = document.querySelector(part ? '#joints .notice-omitted' : '.jp-physics');
  if (!part && target) target.open = true;
  target?.scrollIntoView({block: 'nearest'});
  const { camera, controls } = viewer;
  setViewDir(camera.position.clone().sub(controls.target), camera.up, box);
}

function goPart(name, parent, path) {
  const matches = packageState.hiddenPaths.filter(p => p === path);
  if (!matches.length) return 'notice.partMissing';
  if (matches.length > 1) return 'notice.duplicate';
  const robot = viewer.robot;
  if (!robot) return 'notice.noParent';
  // A top-level omission belongs to the root. For an expanded assembly,
  // take only the unique link whose kinematic parent is outside that instance.
  const paths = link => packageState.compMeta[link]?.cad_path?.join('/');
  const links = Object.keys(robot.links);
  if (links.some(link => paths(link) === path)) return 'notice.partMissing';
  const exact = links.filter(link => parent && paths(link) === parent);
  const members = new Set(links.filter(link => !parent || paths(link)?.startsWith(parent + '/')));
  const roots = exact.length ? exact : [...members].filter(link =>
    !members.has(jointLinkOf(robot.links[link].parent, 'parent')));
  if (roots.length !== 1) return 'notice.noParent';
  return navigate(roots[0], {name, parent});
}

let refreshLimitLabels = () => {};
viewer.addEventListener('urdf-processed', () => refreshLimitLabels());

export function showExportDiagnostics(data) {
  const parts = array(data?.dropped_hidden_components).filter(p => named(p?.name));
  const pathOf = p => named(p.subassembly_path) ? p.subassembly_path + '/' + p.name : p.name;
  replaceRows(hidden, parts.map(part => {
    const path = pathOf(part);
    return entry(path, '', () => {
      if (parts.filter(p => pathOf(p) === path).length > 1) return 'notice.duplicate';
      if (typeof part.subassembly_path !== 'string' || part.name.includes('/')) return 'notice.partMissing';
      return goPart(part.name, part.subassembly_path, path);
    }, 'notice.hiddenFix');
  }));
  const joints = [];
  const labels = [];
  const defaults = array(data?.default_actuator_limits);
  for (const item of defaults) {
    if (!named(item?.joint)) continue;
    const values = Object.entries(item.limits ?? {})
      .filter(([key, value]) => ['effort', 'velocity'].includes(key) && Number.isFinite(value));
    if (!values.length) continue;
    const joint = item.joint;
    const row = entry(joint, '', () => {
      if (defaults.filter(d => d?.joint === joint).length > 1) return 'notice.duplicate';
      const j = viewer.robot?.joints[joint];
      const child = jointLinkOf(j, 'child');
      if (!child || j.name !== joint || viewer.robot.links[child]?.parent !== j) return 'notice.unavailable';
      const siblings = j.urdfNode.parentNode.children;
      if ([...siblings].filter(el => el.tagName === 'joint' && el.getAttribute('name') === joint).length > 1) {
        return 'notice.duplicate';
      }
      if (j.mimicJoint || !isSingleDof(j.jointType)) {
        return 'notice.noFields';
      }
      return navigate(child);
    }, 'notice.limitFix');
    labels.push(() => {
      const type = viewer.robot?.joints[joint]?.jointType;
      const units = type === 'prismatic' ? {effort: ' N', velocity: ' m/s'}
        : {effort: ' N·m', velocity: ' rad/s'};
      const fields = values.map(([k, v]) => k + ' ' + v + (type ? units[k] : ''));
      row.querySelector('span').firstChild.data = joint + ': ' + fields.join(', ');
    });
    joints.push(row);
  }
  refreshLimitLabels = () => labels.forEach(update => update());
  refreshLimitLabels();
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
