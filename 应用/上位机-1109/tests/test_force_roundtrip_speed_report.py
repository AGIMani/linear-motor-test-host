"""Raw round-trip speed reports retain measured values, gaps and provenance."""
import base64
import copy
import csv
import hashlib
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import xml.etree.ElementTree as ET

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import test_force_speed_comparison as comparison_fixture
from test_force_alignment import rows as acquired_rows
from test_standalone_report import References, payload
from prod_workflow import force_result
from prod_report import export_measurement, plot_result, save_json
from prod_force_speed_comparison import (RELATIVE_PNG, ROUNDTRIP_RELATIVE_PNG, ZERO_COLOR,
    collect_runs, roundtrip_line_series, export_comparison, report_image_matches, roundtrip_report_notes)


class RoundtripSpeedReportTests(unittest.TestCase):
    def setUp(self):
        self.fixture = comparison_fixture.ComparisonTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.work = self.fixture.work

    def write_raw(self, folder, data):
        with (folder/'原始数据/force_points.csv').open('w', encoding='utf-8-sig', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)

    def capture(self, speed=1., *, data=None, legacy_alignment=False):
        folder, recipe, result, job = self.fixture.capture(speed)
        data = copy.deepcopy(data if data is not None else acquired_rows(.6, sign=-1))
        # Force is already software-zeroed. Position intentionally differs from its trigger grid.
        for row in data:
            row['position_mm'] = row['target_stroke_mm'] + (.07 if row['direction']=='outbound' else -.04)
        self.write_raw(folder, data)
        config_path = folder/'原始数据/config.json'
        config = json.loads(config_path.read_text(encoding='utf-8'))
        config['bus'] = dict(force_zero=dict(offset_N=7.5, zeroed_at=12345.))
        save_json(config_path, config)
        result['force'] = force_result(data)
        if legacy_alignment:
            result['force']['raw_pairs'] = copy.deepcopy(result['force']['pairs'])
            result['force']['alignment'] = dict(status='applied', shift_mm=.6)
            for pair in result['force']['pairs']:
                pair['aligned_position_mm'] = 999.
                pair['forward_position_mm'] = 999.
                pair['forward_force_N'] = 999.
        save_json(folder/'结果.json', dict(result, recipe=recipe, simulated=True, task='hall'))
        self.work.complete(job)
        return folder, recipe, result, data

    def test_raw_csv_uses_actual_coordinates_and_zeroed_values_without_alignment(self):
        folder, recipe, result, data = self.capture(legacy_alignment=True)
        files = [folder/'结果.json', folder/'原始数据/force_points.csv', self.work.folder/'工件记录.json']
        before = {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
        runs = collect_runs(self.work.folder, recipe, True)
        self.assertEqual(runs[0]['alignment']['status'], 'applied')
        with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('raw display must not refit')):
            series = roundtrip_line_series(runs)
        for direction in ('outbound', 'return'):
            expected = [(r['position_mm'], r['force_N']) for r in data if r['direction']==direction]
            shown = [p for line in series if line['direction']==direction for p in line['points']]
            self.assertEqual(shown, expected)
            self.assertNotEqual(shown[0][0], next(r['target_stroke_mm'] for r in data if r['direction']==direction))
        self.assertEqual(runs[0]['force_zero']['offset_N'], 7.5)
        self.assertEqual(before, {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files})

    def test_invalid_missing_index_target_segment_and_position_gaps_break_only_that_leg(self):
        folder, recipe, _result, data = self.capture()
        for mode in ('invalid', 'removed', 'index', 'segment', 'target', 'position'):
            with self.subTest(mode=mode):
                changed = copy.deepcopy(data)
                if mode=='invalid':changed[10]['valid_pair'] = False
                elif mode=='removed':del changed[10]
                elif mode=='index':changed[10]['point_index'] += 500
                elif mode=='segment':
                    for row in changed[10:63]:row['capture_segment'] = 1
                elif mode=='target':changed[10]['target_stroke_mm'] += .12
                else:changed[10]['position_mm'] += 5.
                self.write_raw(folder, changed)
                lines = roundtrip_line_series(collect_runs(self.work.folder, recipe, True))
                outgoing = [line for line in lines if line['direction']=='outbound']
                returning = [line for line in lines if line['direction']=='return']
                self.assertGreaterEqual(len(outgoing), 2)
                self.assertEqual(len(returning), 1)
                self.assertEqual(sum(len(line['points']) for line in outgoing), 62 if mode in ('invalid','removed') else 63)
                self.assertEqual(len(returning[0]['points']), 63)

    def test_missing_csv_uses_only_explicit_raw_fields_as_unconnected_points(self):
        folder, recipe, result, _data = self.capture()
        (folder/'原始数据/force_points.csv').unlink()
        for pair in result['force']['pairs']:
            pair['forward_force_N'] = 987.
            pair['return_force_N'] = -987.
            pair['aligned_position_mm'] = 876.
        save_json(folder/'结果.json', dict(result, recipe=recipe, simulated=True))
        runs = collect_runs(self.work.folder, recipe, True)
        lines = roundtrip_line_series(runs)
        self.assertTrue(lines)
        self.assertIn('raw 字段', runs[0]['raw_force']['source'])
        self.assertIn('散点', runs[0]['raw_force']['note'])
        self.assertTrue(all(len(line['points']) == 1 for line in lines))
        self.assertTrue(all(abs(x)<100 and abs(y)<100 for line in lines for x,y in line['points']))
        self.assertEqual(len([line for line in lines if line['name']]), 2)

    def test_no_raw_data_invalidates_prior_image_and_explains_omitted_speed(self):
        folder, recipe, result, _ = self.capture()
        export_comparison(folder, recipe, result, True)
        target = self.work.folder/ROUNDTRIP_RELATIVE_PNG
        prior_png = target.read_bytes()
        # Same quantized speed replaces the previous capture, but has no original force fields.
        folder, recipe, result, _ = self.fixture.capture(1.01)
        export_measurement(folder, 'hall', result, recipe, True)
        svg = (folder/'测量曲线.svg').read_text(encoding='utf-8')
        self.assertIn('缺少有效的去回程实测力数据', svg)
        self.assertIn('1.01→1.02 mm/s · 齿槽力', svg)
        metadata = json.loads(target.with_suffix('.json').read_text(encoding='utf-8'))
        self.assertEqual(metadata['runs'], [])
        self.assertEqual(len(metadata['skipped']), 1)
        self.assertFalse(report_image_matches(self.work.folder, recipe, self.work.origin_for('hall'), True,
                                              relative_png=ROUNDTRIP_RELATIVE_PNG))
        self.assertTrue(roundtrip_report_notes(self.work.folder, recipe, self.work.origin_for('hall'), True))
        self.work.write_html()
        html = self.work.report_path().read_text(encoding='utf-8')
        self.assertIn('已省略该速度', html)
        self.assertNotIn(base64.b64encode(prior_png).decode(), html)
        self.assertIn('不同速度的齿槽力与摩擦力对比', html)

    def test_export_has_six_direction_labels_csv_provenance_and_embedded_html(self):
        for speed in (1., 2., 3.):
            folder, recipe, result, data = self.capture(speed)
        before = {str(p):hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in self.work.folder.rglob('force_points.csv')}
        positions = dict(direction=['outbound', 'return'], position_mm=[-.3, -.3])
        result['series'] = dict(positions, raw_mm=[-.32, -.33], corrected_mm=[-.31, -.30])
        result['hall_adc'] = dict(positions, sin_raw=[2000, 2010], cos_raw=[2090, 2080])
        # The worker exports before the UI marks the newest speed complete.
        self.work.data['measurements']['hall']['state'] = 'running'
        self.work.save()
        export_measurement(folder, 'hall', result, recipe, True)
        self.work.complete(SimpleNamespace(task='hall', result=result, state='completed', error=''))
        target = self.work.folder/ROUNDTRIP_RELATIVE_PNG
        self.assertGreater(target.stat().st_size, 10000)
        self.assertTrue((self.work.folder/RELATIVE_PNG).is_file())
        metadata = json.loads(target.with_suffix('.json').read_text(encoding='utf-8'))
        self.assertEqual(metadata['coordinate_mode'], 'measured_no_alignment')
        self.assertEqual(metadata['zero_line_N'], 0.)
        self.assertEqual(metadata['zero_line_color'], ZERO_COLOR)
        self.assertEqual(len(metadata['runs']), 3)
        self.assertEqual(metadata['skipped'], [])
        lines = roundtrip_line_series(metadata['runs'])
        self.assertEqual(len([line for line in lines if line['name']]), 6)
        for run in metadata['runs']:
            same = [line for line in lines if line['actual_speed_mm_s']==run['actual_mm_s']]
            self.assertEqual(len({line['color'] for line in same}), 1)
            self.assertEqual([bool(line['dash']) for line in same], [False, True])
        with target.with_suffix('.csv').open(encoding='utf-8-sig', newline='') as handle:
            table = list(csv.DictReader(handle))
        self.assertEqual(len(table), 3*126)
        self.assertEqual({r['方向'] for r in table}, {'去程', '回程'})
        self.assertEqual({float(r['力零偏N']) for r in table}, {7.5})
        self.assertEqual(float(table[0]['原始力N']), data[0]['force_N'])
        self.assertEqual(float(table[0]['实测位置mm']), data[0]['position_mm'])
        svg = (folder/'测量曲线.svg').read_text(encoding='utf-8')
        chart = ET.fromstring(svg, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
        for axis_id, directions in (('force-roundtrip-by-speed', ('去程力', '回程力')),
                                    ('force-components-by-speed', ('齿槽力', '摩擦力'))):
            axis = chart.find(f'.//*[@id="{axis_id}"]')
            self.assertIsNotNone(axis)
            # Matplotlib keeps labels as SVG comments when text is rendered as paths.
            labels = {node.text.strip() for node in axis.iter() if node.text and node.text.strip()}
            for speed in ('1→1.02 mm/s', '2→1.98 mm/s', '3 mm/s'):
                for direction in directions:
                    self.assertIn(speed+' · '+direction, labels)
            self.assertIn('0 N 基准线', labels)
        expected_order = ['去程拟合', '回程独立验证', 'force-roundtrip-by-speed',
                          'force-components-by-speed', '两路霍尔原始 ADC']
        offsets = [svg.index(name) for name in expected_order]
        self.assertEqual(offsets, sorted(offsets))
        html = self.work.report_path().read_text(encoding='utf-8')
        for text in ('不同速度的齿槽力与摩擦力对比', '不同速度的去程力与回程力对比',
                     '去回程力速度对比数据', '原始磁栅位置和本轮置零后的单次力值'):
            self.assertIn(text, html)
        refs = References(html)
        images = {image['alt']:payload(image['src']) for image in refs.images}
        for file in (folder/'测量曲线.png', target, self.work.folder/RELATIVE_PNG):
            self.assertNotIn(file.stem, images)
        self.assertTrue(images['霍尔位置误差（去程拟合与回程独立验证）'].startswith(b'\x89PNG'))
        embedded = json.loads(html.split('id="force-alignment-data">', 1)[1].split('</script>', 1)[0])
        for run in embedded['runs']:
            for direction in ('outbound', 'return'):
                native = [(point['x'], point['y']) for point in run['raw_roundtrip'][direction]]
                self.assertEqual(native, [(r['position_mm'], r['force_N']) for r in data
                                          if r['direction']==direction])
        downloads = {link['download']:link['href'] for link in refs.links}
        self.assertEqual(payload(downloads['测量曲线.png']), (folder/'测量曲线.png').read_bytes())
        for stem in (target, self.work.folder/RELATIVE_PNG):
            for file in (stem, stem.with_suffix('.csv')):
                self.assertEqual(payload(downloads[file.name]), file.read_bytes())
        self.assertEqual(before, {str(p):hashlib.sha256(p.read_bytes()).hexdigest()
                                 for p in self.work.folder.rglob('force_points.csv')})

    def test_regenerating_an_old_single_speed_overview_upgrades_its_force_axes_once(self):
        self.capture(1.)
        folder, _, result, _ = self.capture(3.)
        result.pop('acquisition_mode')
        result['force'].pop('acquisition_mode', None)
        plot_result(folder, 'hall', result, True)
        svg = folder/'测量曲线.svg'
        self.assertNotIn('force-roundtrip-by-speed', svg.read_text(encoding='utf-8'))
        original_result = (folder/'结果.json').read_bytes()
        self.work.write_html()
        chart = svg.read_text(encoding='utf-8')
        self.assertIn('1→1.02 mm/s · 去程力', chart)
        self.assertIn('3 mm/s · 摩擦力', chart)
        plot_files = [folder/'测量曲线.png', folder/'测量曲线.svg']
        before = [p.stat().st_mtime_ns for p in plot_files]
        with patch('prod_report.plot_result', wraps=plot_result) as render:
            self.work.write_html()
        self.assertTrue(all(call.kwargs.get('model_only') and call.args[0] is None for call in render.call_args_list))
        self.assertEqual([p.stat().st_mtime_ns for p in plot_files], before)
        self.assertEqual((folder/'结果.json').read_bytes(), original_result)


if __name__ == '__main__':
    unittest.main()
