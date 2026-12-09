// Read optional build provenance carried in URDF comments.
export function cadMetadata(element, kind) {
  const prefix = 'sw2robot-' + kind + ': ';
  const values = [];
  for (const node of element?.childNodes ?? []) {
    if (node.nodeType !== Node.COMMENT_NODE) { continue; }
    const text = node.data.trim();
    if (!text.startsWith(prefix)) { continue; }
    try {
      values.push(JSON.parse(text.slice(prefix.length)));
    } catch {
      // Ignore malformed metadata in imported URDFs.
    }
  }
  return values;
}
