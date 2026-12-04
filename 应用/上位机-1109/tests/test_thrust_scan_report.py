"""The 1203 report follows the recorded sweep plan and keeps legacy thrust data separate."""
import json
from pathlib import Path
import re
import sys
import tempfile
from types import SimpleNamespace
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_report import CATEGORY, SUMMARY_DIR, Workpiece, save_json
from prod_thrust_scan import SCHEMA
from prod_vector_scan import THRUST_ANGLES


class ThrustReportTests(unittest.TestCase):
    def test_four_angle_record_html_archive_and_read_only_export(self):
        recipe = dict(serial='four', profile='large', motor_id=3, motor_size='大电机', start_mm=0., end_mm=-19.)
        with tempfile.TemporaryDirectory() as temporary:
            wp = Workpiece(Path(temporary), recipe, simulate=True)
            legacy = wp.folder/CATEGORY['thrust']
            legacy.mkdir()
            (legacy/'old.txt').write_text('old position Kt')
            folder = wp.start('thrust_scan')
            self.assertNotEqual(folder, legacy)
            raw = folder/'自动往返原始数据'
            raw.mkdir()
            (raw/'points.csv').write_text(
                'command_deg,leg,position_mm,force_N,current_A\n30,forward,-6.2,7,1.6\n30,forward,-6.1,8,1.7\n',
                encoding='utf-8')
            point = dict(command_deg=30, position_mm=-6., pair_count=10, kt_N_per_A=4.,
                         forward_force_N=9., reverse_force_N=7., mean_force_N=8.,
                         forward_current_A=1.5, reverse_current_A=2.5, mean_current_A=2.)
            result = dict(measurement_schema=SCHEMA, quality_valid=True, simulated=True,
                          scan_config=dict(angles_deg=list(THRUST_ANGLES), motor_profile='large'),
                          angle_peaks=[point], selected_peak=point, peak_window_mm=[-14., -1.],
                          skipped_angles=[dict(command_deg=angle, pair_count=3, skip_reason='区间内无峰')
                                          for angle in THRUST_ANGLES if angle != 30])
            save_json(folder/'结果.json', result)
            wp.complete(SimpleNamespace(task='thrust_scan', result=result, state='completed', error=''))
            original = (folder/'结果.json').read_bytes()
            export = Path(temporary)/'export.html'
            Workpiece.load(wp.folder, refresh=False).write_html(output=export)
            html = export.read_text(encoding='utf-8')
            thrust_section = html.split('<h2>推力系数测量', 1)[1].split('</section>', 1)[0]
            self.assertNotIn('本项采集参数', thrust_section)
            self.assertNotIn('给定电角度为', thrust_section)
            self.assertNotIn('原始缺电流 0 点', thrust_section)
            for label in ('F平均 = (9 + 7) / 2 = 8 N',
                          'I平均 = (1.5 + 2.5) / 2 = 2 A', '4 N/A', '无峰角度为 0°、60°、90°',
                          '下载全部测力记录与采样状态', 'data-action="all-curves"'):
                self.assertTrue(label in html, label)
            plots = [json.loads(data)['panels'] for data in
                     re.findall(r'<script [^>]*type="application/json">(.*?)</script>', html) if '"panels":' in data]
            panels = next(plot for plot in plots if any('取峰区间内的力峰分布' in p['title'] for p in plot))
            self.assertEqual([p['title'].replace('【模拟数据】', '') for p in panels],
                             ['峰值平均力', '推力系数', '取峰区间内的力峰分布'])
            self.assertTrue(any(t['label'] == '30° 去程力' for plot in plots for p in plot for t in p['traces']))
            summary = json.loads((wp.folder/SUMMARY_DIR/'汇总.json').read_text(encoding='utf-8'))
            self.assertEqual(summary['measurements']['thrust_scan']['parameters']['selected_peak'], point)
            wp.start('thrust_scan')
            history = wp.folder/wp.data['measurement_history'][-1]['folder']
            self.assertEqual((history/'结果.json').read_bytes(), original)
            self.assertEqual((legacy/'old.txt').read_text(), 'old position Kt')

    def test_historical_ten_angle_plan_is_reported_without_reanalysis(self):
        angles = list(range(0, 91, 10))
        with tempfile.TemporaryDirectory() as temporary:
            recipe = dict(serial='legacy', profile='medium', motor_id=5, motor_size='中电机', start_mm=0., end_mm=-17.)
            wp = Workpiece(Path(temporary), recipe)
            folder = wp.start('thrust_scan')
            result = dict(measurement_schema=SCHEMA, quality_valid=False, angle_peaks=[], selected_peak=None,
                          scan_config=dict(motor_profile='medium', angles_deg=angles))
            save_json(folder/'结果.json', result)
            wp.complete(SimpleNamespace(task='thrust_scan', result=result, state='completed', error=''))
            before = (folder/'结果.json').read_bytes()
            restored = Workpiece.load(wp.folder)
            self.assertEqual(before, (folder/'结果.json').read_bytes())
            self.assertIn('记录角度 '+'、'.join(f'{angle}°' for angle in angles),
                          restored.report_path().read_text(encoding='utf-8'))
