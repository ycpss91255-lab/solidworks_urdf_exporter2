const controls = document.getElementById('ros2package');
const status = controls.querySelector('[role="status"]');
const regenerate = controls.querySelector('button');
const endpoint = '/api/ros2_package';
let requestId = 0;

function show(result) {
  controls.hidden = !result.enabled;
  status.textContent = result.up_to_date
    ? t('ros2Package.current') : t('ros2Package.stale');
}

export async function refreshRos2Package(info) {
  const id = ++requestId;
  regenerate.disabled = false;
  if (!info?.ros2_package?.enabled) {
    controls.hidden = true;
  }
  if (info?.mode !== 'cad') {
    return;
  }
  try {
    const response = await fetch(endpoint);
    if (!response.ok) { throw new Error(response.status); }
    const result = await response.json();
    if (id === requestId) { show(result); }
  } catch {
    if (id === requestId) { status.textContent = t('ros2Package.unknown'); }
  }
}

regenerate.addEventListener('click', async () => {
  const id = ++requestId;
  regenerate.disabled = true;
  status.textContent = t('ros2Package.regenerating');
  try {
    const response = await fetch(endpoint, { method: 'POST' });
    const result = await response.json();
    if (!response.ok) { throw new Error(result.error ?? response.status); }
    if (id === requestId) { show(result); }
  } catch (error) {
    if (id === requestId) {
      status.textContent = t('ros2Package.failed') + ' ' + error.message;
    }
  } finally {
    if (id === requestId) { regenerate.disabled = false; }
  }
});
