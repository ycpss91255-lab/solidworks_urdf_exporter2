import { packageState } from './state.js';

let request = 0;
let currentReport = null;

export function showCadSource(report) {
  request++;
  currentReport = report;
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
  for (const file of changes) {
    const configurations = file.configurations?.filter(Boolean).join(', ');
    const name = configurations ? `${file.path} (${configurations})` : file.path;
    addRow(list, `${name} — ${statusText(file.status)}`);
  }
}

export function translateCadSource(preserveDisclosure = true) {
  const report = currentReport;
  const panel = document.getElementById('cad-source-status');
  const mounts = Object.entries(report?.mounts ?? {});
  panel.hidden = !report || (report.status === 'no_manifest' && mounts.length === 0);
  panel.querySelector('span').textContent = panel.hidden ? '' : t('cadSource.label', {
    status: statusText(report.status),
  });
  const list = panel.querySelector('ul');
  const disclosure = new Map();
  if (preserveDisclosure) {
    for (const details of list.querySelectorAll('details')) {
      disclosure.set(details.dataset.package, details.open);
    }
  }
  list.replaceChildren();
  if (report) showFiles(list, report.changes);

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
    details.open = disclosure.get(name) ?? issues.size > 0;
    const summary = document.createElement('summary');
    summary.textContent = `${name} (${count}) — ${status}`;
    const children = document.createElement('ul');
    for (const [instance, result] of instances) {
      const searched = result.searched?.length
        ? ' ' + t('cadSource.searched', { paths: result.searched.join(', ') })
        : '';
      const row = addRow(children, `${instance} — ${statusText(result.status)}${searched}`);
      if (result.changes.length) {
        const files = document.createElement('ul');
        showFiles(files, result.changes);
        row.append(files);
      }
    }
    details.append(summary, children);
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
      showCadSource(report);
    }
  } catch {
    // A status refresh should leave the current display usable.
  }
}
