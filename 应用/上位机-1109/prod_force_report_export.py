"""从保存的工件导出 HTML。在独立进程中运行时只写报告。"""
from __future__ import annotations

import argparse
from datetime import datetime
from html import escape
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from urllib.parse import quote

from prod_force_acceptance import REPORT_ANCHOR, force_acceptance_html, saved_force_assessment
from prod_recipes import safe_name
from prod_report import CURVE_VIEWER_META, FORCE_REPORT_META, REPORT_LAYOUT_META, SUMMARY_DIR, Workpiece

EXPORT_DIR = '实验1力学判定_离线报告'
_PAGE = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
         '<meta name="viewport" content="width=device-width,initial-scale=1"><title>{title}</title>'
         '<style>body{{font:16px/1.5 "Microsoft YaHei",sans-serif;color:#24344b;background:#f1f5f9;'
         'margin:32px auto;padding:0 16px;max-width:1200px}}main{{background:white;padding:20px 24px}}'
         'h1{{margin:0 0 8px;font-size:25px}}.scroll{{overflow-x:auto}}table{{border-collapse:collapse;'
         'width:100%;font-variant-numeric:tabular-nums}}td,th{{text-align:left;border-bottom:1px solid #dae1e6;'
         'padding:8px}}thead{{background:#f1f5f7}}a{{color:#126bb0}}.muted{{color:#54687b}}'
         '.pass{{color:#176044}}.fail{{color:#a0262c}}</style><main><h1>{title}</h1>')
_LABELS = {True: '合格', False: '不合格', None: '未判定'}


def current_report(path, record_file):
    """Check the small version header only when the operator asks to open a report."""
    try:
        if path.stat().st_mtime_ns < record_file.stat().st_mtime_ns:
            return False
        with path.open('rb') as handle:
            header = handle.read(2048)
            return all(marker.encode('ascii') in header for marker in (FORCE_REPORT_META, CURVE_VIEWER_META, REPORT_LAYOUT_META))
    except OSError:
        return False


def write_archived_force_report(root, entry, simulated):
    """An archived single experiment owns its own recipe and force pairs."""
    folder = Path(entry['folder']).resolve()
    if folder.parent != (Path(root)/SUMMARY_DIR/'历史').resolve():
        raise ValueError('找不到本轮归档的采集目录')
    recipe = entry['recipe']
    check = saved_force_assessment(folder, recipe, entry['result'])
    name = str(recipe['serial'])
    title = ('【模拟数据】' if simulated else '') + name + ' · 实验 1 归档报告'
    document = (_PAGE.format(title=escape(title)) + '<p>' + escape(str(recipe['motor_size']))
                + ' · Motor ' + escape(str(recipe['motor_id'])) + ' · ' + escape(folder.name) + '</p>'
                + force_acceptance_html(check) + '</main></html>')
    output = Path(root)/SUMMARY_DIR/'历史判定报告'/(folder.name+'.html')
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as staging:
        staged = Path(staging)/'报告.html'
        staged.write_text(document, encoding='utf-8')
        staged.replace(output)
    return output


def _record_folders(source):
    for directory, children, files in os.walk(source, followlinks=False):
        if '工件记录.json' in files:
            children.clear()
            yield Path(directory)
        else:
            children[:] = sorted(child for child in children if child not in (EXPORT_DIR, SUMMARY_DIR))


def _revision(file):
    stat = file.stat()
    return stat.st_mtime_ns, stat.st_size


def _render(session, revision, output):
    # A single-category retest may start while the operator is exporting history.
    with TemporaryDirectory(dir=output.parent) as staging:
        temp = Path(staging)/'报告.html'
        assessment = session.write_html(output=temp)
        if _revision(session.folder/'工件记录.json') != revision:
            raise ValueError('导出期间工件记录已更新，请重新打开本轮结果')
        temp.replace(output)
    return assessment


def export_one(source, output):
    revision = _revision(source/'工件记录.json')
    session = Workpiece.load(source, refresh=False)
    output.parent.mkdir(parents=True, exist_ok=True)
    _render(session, revision, output)
    return output


def _grade(value):
    css = 'pass' if value is True else 'fail' if value is False else 'muted'
    return f'<strong class="{css}">{_LABELS[value]}</strong>'


def _index_row(name, motor_id, path, check):
    link = quote(path.name)
    if check:
        link += '#' + REPORT_ANCHOR
    label = f'<a href="{link}">{escape(str(name))}</a>'
    model = escape(str((check or {}).get('model') or '—'))
    common = f'<th>{label}</th><td>{model} / {escape(str(motor_id))}</td>'
    rows = []
    for run in (check or {}).get('runs', []):
        friction, cogging = run['friction'], run['cogging']
        speed = run['requested_mm_s']
        count = f"{friction['exceed_count']}/{friction['valid_points']}" if friction['valid_points'] else '—'
        rows.append(f'<tr>{common}<td>{speed if speed is not None else "—"}</td><td>{count}</td>'
                    f'<td>{_grade(friction["passed"])}</td><td>{_grade(cogging["passed"])}</td>'
                    f'<td>{_grade(check["passed"])}</td></tr>')
    if not rows:
        reason = (check or {}).get('reason') or '缺少已完成的实验 1 测量'
        rows.append(f'<tr>{common}<td colspan="4">{escape(reason)}</td><td>未判定</td></tr>')
    return ''.join(rows)


def export_batch(source, output_root, simulated, *, records=None):
    folders = list(_record_folders(source) if records is None else records)
    if not folders:
        raise ValueError('所选目录内没有找到工件记录.json')
    destination = output_root / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    destination.mkdir(parents=True)
    rows, errors = [], []
    counts = {True: 0, False: 0, None: 0}
    for folder in folders:
        try:
            revision = _revision(folder/'工件记录.json')
            session = Workpiece.load(folder, refresh=False)
            if session.simulate != simulated:
                continue
            name = str(session.data['serial'])
            stem = safe_name(name)
            file = destination/(stem+'_重要数据参数.html')
            number = 1
            while file.exists():
                number += 1
                file = destination/(f'{stem}_{number}_重要数据参数.html')
            check = _render(session, revision, file)
            task = 'force' if session.layout == 1 and not (
                session.data['measurements'].get('hall', {}).get('result') or {}).get('force') else 'hall'
            rows.append(_index_row(name, session.recipe_for(task).get('motor_id', '—'), file, check))
            counts[(check or {}).get('passed')] += 1
        except (OSError, ValueError, TypeError, KeyError, IndexError, RuntimeError) as exc:
            errors.append(f'<li>{escape(str(folder.relative_to(source)))}　{escape(str(exc))}</li>')
    title = ('模拟记录' if simulated else '实测记录') + ' · 实验 1 力学判定汇总'
    parts = [_PAGE.format(title=title), f'<p>已导出 {len(rows)} 份。合格 {counts[True]} 份，'
             f'不合格 {counts[False]} 份，未判定 {counts[None]} 份。</p>']
    if rows:
        parts.extend(['<div class="scroll"><table><thead><tr><th>电机报告</th><th>型号 / ID</th>'
                      '<th>设定速度（mm/s）</th><th>摩擦力超限点 / 有效点</th><th>摩擦力</th>'
                      '<th>齿槽力</th><th>实验 1 力学判定</th></tr></thead><tbody>', *rows, '</tbody></table></div>'])
    elif not errors:
        parts.append('<p>该目录中没有与当前实测或模拟模式匹配的工件。</p>')
    if errors:
        parts.extend(['<h2>未能导出的记录</h2><ul>', *errors, '</ul>'])
    index = destination/'判定汇总.html'
    index.write_text('\n'.join([*parts, '</main></html>']), encoding='utf-8')
    return index


if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parent/'tools'))
    parser = argparse.ArgumentParser()
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--single', action='store_true')
    parser.add_argument('--simulate', action='store_true')
    args = parser.parse_args()
    try:
        exported = (export_one(args.source, args.output) if args.single
                    else export_batch(args.source, args.output, args.simulate))
        print(exported.resolve())
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(1)
