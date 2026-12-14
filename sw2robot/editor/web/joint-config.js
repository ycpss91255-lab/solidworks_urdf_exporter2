import { loadRobot } from './load.js';

const byId = id => document.getElementById(`joint-config-${id}`);
const button = byId('button');
const dialog = byId('dialog');
const scope = byId('scope');
const message = byId('message');
const yaml = byId('yaml');
const from = byId('from');
const to = byId('to');
const save = byId('save');
const reset = byId('reset');
const move = byId('move');
const endpoint = '/api/joint_config';
const drafts = new Map();
let data;

export function syncJointConfigButton(info) {
  button.hidden = info?.mode !== 'cad';
  byId('button-name').textContent = info?.configuration ? ` · ${info.configuration}` : '';
  if (dialog.open) dialog.close();
}

async function request(body) {
  const response = await fetch(endpoint, body && {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || response.statusText);
  return result;
}

function renderLayer() {
  yaml.value = drafts.get(scope.value) ?? data?.[`${scope.value}_yaml`] ?? '';
  reset.hidden = scope.value !== 'override';
  reset.disabled = !data?.sections.includes(data.configuration);
}

function render(result) {
  data = result;
  byId('name').textContent = result.configuration || '';
  byId('default').hidden = !!result.configuration;
  scope.options[1].disabled = !result.configuration;
  if (!result.configuration) scope.value = 'shared';
  byId('effective').textContent = result.effective_yaml;
  from.replaceChildren(...result.orphans.map(name => new Option(name, name)));
  to.replaceChildren(...result.configurations
    .filter(name => !result.sections.includes(name))
    .map(name => new Option(name, name)));
  byId('recovery').hidden = !result.orphans.length;
  renderLayer();
}

async function edit(body) {
  save.disabled = true;
  reset.disabled = true;
  move.disabled = true;
  scope.disabled = true;
  yaml.readOnly = true;
  delete message.dataset.i18n;
  message.textContent = '';
  try {
    const result = await request(body && { ...body, revision: data.revision });
    if (body) {
      drafts.delete(body.scope ?? (body.to === result.configuration ? 'override' : undefined));
      const info = await (await fetch('/api/info')).json();
      loadRobot(info, { keepPose: true });
      message.dataset.i18n = 'jointConfig.saved';
      message.textContent = window.t('jointConfig.saved');
    } else if (result.sections.includes(result.configuration)) {
      scope.value = 'override';
    }
    render(result);
  } catch (error) {
    message.textContent = error.message;
  } finally {
    save.disabled = !data;
    reset.disabled = !data?.sections.includes(data.configuration);
    move.disabled = !to.value;
    scope.disabled = !data;
    yaml.readOnly = !data;
  }
}

button.addEventListener('click', () => {
  data = null;
  drafts.clear();
  scope.value = 'shared';
  reset.hidden = true;
  yaml.value = '';
  byId('name').textContent = '';
  byId('default').hidden = true;
  byId('effective').textContent = '';
  byId('recovery').hidden = true;
  dialog.showModal();
  edit();
});
scope.addEventListener('change', renderLayer);
yaml.addEventListener('input', () => drafts.set(scope.value, yaml.value));
save.addEventListener('click', () => edit({
  configuration: data.configuration, scope: scope.value, yaml: yaml.value,
}));
move.addEventListener('click', () => edit({ from: from.value, to: to.value }));
reset.addEventListener('click', () => edit({
  configuration: data.configuration, scope: 'override', yaml: '',
}));
