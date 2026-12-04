"""Refresh just the Flash table of the workpiece report while it is open locally."""
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

SNAPSHOT = '板端Flash回读状态.js'
SCRIPT = """<script>(() => {
  const report = __REPORT__, identity = __IDENTITY__;
  if (location.protocol !== 'file:' ||
      decodeURI(location.href.split(/[?#]/)[0]).toLowerCase() !== decodeURI(report).toLowerCase()) return;
  const table = document.querySelector('#board-flash tbody');
  let pending = false, last = '';
  window.updateWorkpieceFlash = (data) => {
    if (data.identity !== identity || !Array.isArray(data.rows) || data.rows.length !== table.rows.length) return;
    const current = JSON.stringify(data.rows);
    if (last === current) return;
    data.rows.forEach((row, i) => {
      const cells = table.rows[i].cells;
      row.forEach((value, j) => { if (cells[j].textContent !== value) cells[j].textContent = value; });
      cells[1].style.color = row[1].startsWith('✓') ? '#15803d' : row[1].startsWith('✗') ? '#dc2626' : '#64748b';
      cells[1].style.fontWeight = row[1].startsWith('✓') ? 'bold' : 'normal';
    });
    last = current;
  };
  const refresh = () => {
    if (document.hidden || pending) return;
    pending = true;
    const script = document.createElement('script');
    script.onload = script.onerror = () => { pending = false; script.remove(); };
    script.src = './板端Flash回读状态.js?t=' + Date.now();
    document.head.appendChild(script);
  };
  window.addEventListener('focus', refresh);
  document.addEventListener('visibilitychange', refresh);
  setInterval(refresh, 3000);
  refresh();
})();</script>"""


def atomic_bytes(path, data):
    temp = None
    try:
        with NamedTemporaryFile(dir=path.parent, prefix=path.name + '.', suffix='.tmp', delete=False) as stream:
            temp = Path(stream.name)
            stream.write(data)
        os.replace(temp, path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def live_script(report, info, rows):
    identity = json.dumps([info.get('serial'), info.get('simulated'), info.get('created'),
                           (info.get('recipe') or {}).get('motor_id')], ensure_ascii=True)
    payload = json.dumps(dict(identity=identity, rows=list(rows.values())), ensure_ascii=True)
    content = ('window.updateWorkpieceFlash && window.updateWorkpieceFlash(' + payload + ');').encode('ascii')
    path = report.with_name(SNAPSHOT)
    if not path.exists() or path.read_bytes() != content:
        atomic_bytes(path, content)
    return (SCRIPT.replace('__REPORT__', json.dumps(report.resolve().as_uri()))
            .replace('__IDENTITY__', json.dumps(identity).replace('<', r'\u003c')))
