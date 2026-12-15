import { refreshCadSource } from './cad-source.js';
import { packageState } from './state.js';
import { showMountChecks } from './notices.js';
import { refreshHistory } from './root-frame.js';
import { htmlEsc, optionHtml } from './subassembly-choices.js';

const endpoint = '/api/subassembly_packages';

async function readResponse(response) {
  const data = await response.json();
  if (!response.ok) { throw new Error(data.error ?? response.status); }
  return data;
}

let mountRequest = 0;

export async function refreshMountChecks(report, reset = false) {
  const request = ++mountRequest;
  const hasMounts = Object.keys(report?.mounts ?? {}).length > 0;
  if (reset || !hasMounts) showMountChecks([]);
  if (!hasMounts) return;
  try {
    const data = await readResponse(await fetch(endpoint));
    if (request === mountRequest) showMountChecks(data.instances);
  } catch (error) {
    console.warn(t('subasm.packageError'), error.message);
  }
}

export async function addPackageMountEditor(section) {
  const showError = error => {
    section.querySelector('[role="status"]').textContent =
      `${t('subasm.packageError')}: ${error.message}`;
  };
  section.innerHTML = '<p role="status"></p>';
  try {
    const data = await readResponse(await fetch(endpoint));
    if (!data.instances.length) { return; }
    const first = data.instances.find(instance => instance.mount) ?? data.instances[0];
    renderEditor(data, first.name);
  } catch (error) {
    showError(error);
  }

  function renderEditor(data, name) {
    const instance = data.instances.find(instance => instance.name === name) ?? data.instances[0];
    if (!instance) { section.replaceChildren(); return; }
    const mount = instance.mount;
    const packages = [...data.installed];
    if (mount && !packages.includes(mount.package)) { packages.unshift(mount.package); }
    const instanceOptions = data.instances.map(({ name, mount }) =>
      optionHtml(name, mount ? `${name} · ${t('subasm.packageImported')}` : name,
        name, name === instance.name)).join('');
    const packageOptions = packages.map(pkg => optionHtml(
      pkg, pkg, pkg, pkg === mount?.package)).join('');
    const diagnostic = [mount?.diagnostic ? `${mount.diagnostic}.` : null,
      mount?.cad_source_check_skipped ? t('subasm.packageCadSourceSkipped') : null,
      mount?.installed_export_differs ? t('subasm.packageInstallDiffers') : null,
    ].filter(Boolean).join(' ');
    section.innerHTML = `
      <h3>${t('subasm.packageTitle')}</h3>
      <p>${t('subasm.packageHelp')}</p>
      <form class="subasm-package-form">
        <label>${t('subasm.thName')} <select name="instance">${instanceOptions}</select></label>
        <label>${t('subasm.packageLabel')} <select name="package">
          <option value="">${t('subasm.packageNone')}</option>${packageOptions}
        </select></label>
        <label><input type="checkbox" name="automatic" ${mount?.automatic_prefix === false ? '' : 'checked'}>
          ${t('subasm.packageAutoPrefix')}</label>
        <label>${t('subasm.packagePrefix')} <input name="prefix" type="text" size="12"
          pattern="[a-zA-Z0-9_]*" value="${htmlEsc(mount?.prefix ?? '')}"></label>
        <button type="submit">${t('subasm.packageApply')}</button>
      </form>
      <p role="status">${htmlEsc(diagnostic)}</p>`;
    const form = section.querySelector('form');
    const { instance: instanceSelect, package: packageSelect, automatic, prefix } = form.elements;
    const syncControls = () => {
      automatic.disabled = !packageSelect.value;
      prefix.disabled = !packageSelect.value || automatic.checked;
    };
    syncControls();
    instanceSelect.addEventListener('change', () => renderEditor(data, instanceSelect.value));
    packageSelect.addEventListener('change', syncControls);
    automatic.addEventListener('change', syncControls);
    form.addEventListener('submit', async event => {
      event.preventDefault();
      const owner = packageState.currentInfo;
      const body = { name: instance.name, package: packageSelect.value };
      if (body.package && !automatic.checked) { body.prefix = prefix.value; }
      for (const control of form.elements) { control.disabled = true; }
      try {
        const updated = await readResponse(await fetch(endpoint, {
          method: 'POST', headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(body),
        }));
        if (owner && owner === packageState.currentInfo) {
          mountRequest++;
          showMountChecks(updated.instances);
          if (updated.changed) {
            refreshHistory();
            refreshCadSource();
          }
        }
        renderEditor(updated, name);
      } catch (error) {
        for (const control of form.elements) { control.disabled = false; }
        syncControls();
        showError(error);
      }
    });
  }
}
