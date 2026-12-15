import { refreshMountChecks } from './subassembly-packages.js';
import { showCadNotice } from './notices.js';
import { packageState } from './state.js';

// An incomplete check takes precedence over known changes.
const statusSeverity = [
  'unchanged', 'changed', 'no_manifest', 'invalid_manifest', 'source_unavailable', 'package_unavailable',
];

let request = 0;
let currentReport = null;

export function showCadSource(report) {
  request++;
  currentReport = report;
  refreshMountChecks(report, true);
  translateCadSource(false);
}

function addRow(list, text) {
  const item = document.createElement('li');
  item.textContent = text;
  list.append(item);
  return item;
}

function statusText(status) {
  return t('cadSource.' + status);
}

function showFiles(list, changes) {
  const files = new Map();
  for (const file of changes) {
    const key = JSON.stringify([file.path, file.source_index]);
    if (!files.has(key)) {
      files.set(key, {
        label: file.label ?? file.path,
        configurations: new Set(), statuses: new Set(), instances: new Set(),
      });
    }
    const { configurations, statuses, instances } = files.get(key);
    for (const config of file.configurations ?? []) {
      if (config) configurations.add(config);
    }
    statuses.add(file.status);
    if (file.instance) instances.add(file.instance);
  }
  for (const { label, configurations, statuses, instances } of files.values()) {
    const path = instances.size ? `${label} [${[...instances].join(', ')}]` : label;
    const name = configurations.size ? `${path} (${[...configurations].join(', ')})` : path;
    addRow(list, `${name} — ${[...statuses].map(statusText).join(' / ')}`);
  }
}

export function translateCadSource(preserveDisclosure = true) {
  const report = currentReport;
  const panel = document.getElementById('cad-source-status');
  const mounts = Object.entries(report?.mounts ?? {});
  panel.hidden = !report || (report.status === 'no_manifest' && mounts.length === 0);
  const worstStatus = mounts.reduce((worst, [, result]) =>
    statusSeverity.indexOf(result.status) > statusSeverity.indexOf(worst) ? result.status : worst,
  report?.status);
  panel.querySelector('span').textContent = panel.hidden ? '' : t('cadSource.label', {
    status: statusText(worstStatus),
  });
  showCadNotice(worstStatus, panel.querySelector('span').textContent);
  const list = panel.querySelector('ul');
  const previousGroups = new Map(preserveDisclosure
    ? [...list.querySelectorAll('details')].map(details => [details.dataset.package, details.dataset])
    : []);
  list.replaceChildren();
  const parentChanges = report?.changes ?? [];
  const mountedPaths = new Set(mounts.flatMap(([, result]) =>
    (result.changes ?? []).flatMap(file => file.parent_paths ?? [])));
  showFiles(list, parentChanges.filter(file => !mountedPaths.has(file.path)));

  const packages = new Map();
  for (const [instance, result] of mounts) {
    if (!packages.has(result.package)) packages.set(result.package, []);
    packages.get(result.package).push([instance, result]);
  }
  for (const [name, instances] of packages) {
    const issues = new Set(instances.map(([, result]) => result.status));
    issues.delete('unchanged');
    const status = issues.size ? [...issues].map(statusText).join(' / ') : statusText('unchanged');
    const count = t('cadSource.instances', { count: instances.length });
    const details = document.createElement('details');
    details.dataset.package = name;
    details.dataset.unchanged = String(issues.size === 0);
    const previous = previousGroups.get(name);
    const newlyChanged = previous?.unchanged === 'true' && issues.size > 0;
    const userOpen = newlyChanged ? undefined : previous?.userOpen;
    if (userOpen !== undefined) details.dataset.userOpen = userOpen;
    details.open = userOpen === undefined ? issues.size > 0 : userOpen === 'true';
    const summary = document.createElement('summary');
    summary.textContent = `${name} (${count}) — ${status}`;
    summary.addEventListener('click', event => {
      event.preventDefault();
      details.open = !details.open;
      details.dataset.userOpen = String(details.open);
    });
    const children = document.createElement('ul');
    for (const [instance, result] of instances) {
      const searched = result.searched?.length
        ? ' — ' + t('cadSource.searched', { paths: result.searched.join(', ') })
        : '';
      addRow(children, `${instance} — ${statusText(result.status)}${searched}`);
    }
    const changes = instances.flatMap(([instance, result]) => (result.changes ?? []).flatMap(file => {
      const parentPath = file.parent_paths?.[0];
      const ambiguous = file.source_index !== undefined;
      const row = {
        ...file,
        label: ambiguous && parentPath ? parentPath : file.path,
        instance: ambiguous && !parentPath ? instance : null,
      };
      return [
        row,
        ...parentChanges.filter(parent => file.parent_paths?.includes(parent.path))
          .map(parent => ({ ...row, status: parent.status, configurations: parent.configurations })),
      ];
    }));
    const files = document.createElement('ul');
    showFiles(files, changes);
    details.append(summary, children);
    if (files.childElementCount) details.append(files);
    const row = addRow(list, '');
    row.className = 'cad-source-package';
    row.append(details);
  }
  list.hidden = !list.childElementCount;
}

export async function refreshCadSource() {
  const id = ++request;
  try {
    const response = await fetch('/api/cad_source?last=1');
    if (!response.ok) return;
    const report = await response.json();
    if (id === request && packageState.currentInfo) {
      packageState.currentInfo.cad_source = report;
      currentReport = report;
      refreshMountChecks(report);
      translateCadSource();
    }
  } catch {
    // A status refresh should leave the current display usable.
  }
}
