import { packageState } from './state.js';

let request = 0;
let currentReport = null;

export function showCadSource(report) {
  request++;
  currentReport = report;
  translateCadSource();
}

export function translateCadSource() {
  const report = currentReport;
  const panel = document.getElementById('cad-source-status');
  const mounts = Object.entries(report?.mounts ?? {});
  panel.hidden = !report || (report.status === 'no_manifest' && mounts.length === 0);
  panel.querySelector('span').textContent = panel.hidden ? '' : t('cadSource.label', {
    status: t('cadSource.' + report.status),
  });
  const list = panel.querySelector('ul');
  list.replaceChildren();
  const add = text => {
    const item = document.createElement('li');
    item.textContent = text;
    list.append(item);
  };
  const showFiles = (result, prefix = '') => {
    for (const file of result.changes) {
      const configurations = file.configurations?.filter(Boolean).join(', ');
      const name = configurations ? `${file.path} (${configurations})` : file.path;
      add(`${prefix}${name} \u2014 ${t('cadSource.' + file.status)}`);
    }
  };
  if (report) showFiles(report);
  for (const [instance, result] of mounts) {
    const label = `${instance} (${result.package})`;
    if (result.changes.length) showFiles(result, label + ' \u00b7 ');
    else {
      const detail = result.searched?.length
        ? ' ' + t('cadSource.searched', { paths: result.searched.join(', ') })
        : '';
      add(`${label} \u2014 ${t('cadSource.' + result.status)}${detail}`);
    }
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
