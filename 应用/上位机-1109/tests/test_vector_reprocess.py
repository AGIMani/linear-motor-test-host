"""Integration of baseline replacement, raw replay and publication in a workpiece."""
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_report import Workpiece, save_json
from prod_vector_analysis import analyze_vector_scan
from prod_vector_reprocess import CORRECTED_CSV, MARKER, pending_vector_result, refresh_vector_compensation
from test_vector_analysis import fixture
from test_vector_compensation import aligned_fixture


def finish(task, result):
    return SimpleNamespace(task=task, state='completed', error='', result=result)


class VectorReprocessTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        # Only skip image rendering and HTML assembly; physics, files, receipts and task hooks are real.
        self.enterContext(patch.object(Workpiece, 'write_html'))
        self.enterContext(patch('prod_vector_analysis._export_plots', side_effect=self.save_plot_placeholder))
        self.recipe = dict(serial='vector_refresh', profile='large', motor_id=3, motor_size='大电机',
                           start_mm=0., end_mm=13.)
        self.session = Workpiece(tmp.name, self.recipe)
        self.vector = self.session.start('elec_alignment')
        raw = self.vector/'自动往返原始数据'
        raw.mkdir()
        cfg, rows = fixture()
        cfg.update(start_mm=0., end_mm=13., speed_mm_s=1., actual_speed_mm_s=1.02)
        self.setup = dict(recipe=self.recipe, simulated=False, force_zero=dict(offset_N=0.))
        save_json(self.vector/'测试配置.json', self.setup)
        save_json(raw/'config.json', dict(config=cfg))
        complete = list(range(1,17))
        save_json(raw/'result.json', dict(state='completed', complete_scans=complete,
                                          stop_confirmed=True, shutdown_confirmed=True))
        with (raw/'points.csv').open('w', encoding='utf-8-sig', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        self.raw = raw
        self.raw_hashes = self.hashes(raw)
        self.session.complete(finish('elec_alignment', pending_vector_result(analyze_vector_scan(rows, cfg, complete))))

    @staticmethod
    def hashes(folder):
        return {p.name:sha256(p.read_bytes()).hexdigest() for p in folder.iterdir() if p.is_file()}

    @staticmethod
    def save_plot_placeholder(folder, result, simulated, rows):
        for name in ('扫描力曲线','电角度标定_磁栅','电角度拟合残差','位置推力系数'):
            for ext in ('.png','.svg'):
                (folder/(name+ext)).write_bytes(result['force_compensation']['state'].encode())

    def complete_hall(self, folder, cog):
        save_json(folder/'测试配置.json', self.setup)
        save_json(folder/'原始数据/config.json', dict(simulated=False, config=dict(
            start_mm=0., end_mm=13., speed_mm_s=1., actual_speed_mm_s=1.02, step_mm=.25,
            acquisition_mode='continuous_position_trigger', scale_reference_mm=15000., coordinate_sign=1)))
        save_json(folder/'原始数据/result.json', dict(state='completed'))
        pairs = [dict(target_stroke_mm=i/4, status='已配对', cogging_force_N=cog, friction_force_N=.8)
                 for i in range(1,52)]
        result = dict(force=aligned_fixture(pairs))
        save_json(folder/'结果.json', result)
        self.session.complete(finish('hall', result))

    def current(self):
        return self.session.data['measurements']['elec_alignment']['result']

    def test_remeasure_discards_old_baseline_and_restore_reuses_matching_generation(self):
        self.assertEqual(self.current()['force_compensation']['state'], 'pending')
        self.complete_hall(self.session.start('hall'), 8.)
        first = self.current()
        self.assertEqual(first['force_compensation']['state'], 'applied')
        self.assertEqual(len(first['thrust_points']), 8)
        for point in first['thrust_points']:
            self.assertAlmostEqual(point['kt_N_per_A'], 6.5, delta=.002)

        new_hall = self.session.start('hall')
        pending = self.current()
        self.assertEqual(pending['force_compensation']['state'], 'pending')
        self.assertEqual(pending['thrust_points'], [])
        self.assertFalse((self.vector/CORRECTED_CSV).exists())
        self.complete_hall(new_hall, 9.)
        final = self.current()
        self.assertNotEqual(final['force_compensation']['source_sha256'], first['force_compensation']['source_sha256'])
        self.assertAlmostEqual(final['force_preview'][0]['net_force_N'], first['force_preview'][0]['net_force_N']-1.)
        self.assertEqual(self.hashes(self.raw), self.raw_hashes)
        on_disk = json.loads((self.vector/'结果.json').read_text(encoding='utf-8'))
        self.assertEqual(on_disk['force_compensation'], final['force_compensation'])
        with patch('prod_vector_reprocess._publish', side_effect=AssertionError('unexpected republication')):
            restored = Workpiece.load(self.session.folder)
            self.assertEqual(restored.data['measurements']['elec_alignment']['result']['thrust_points'],
                             final['thrust_points'])

    def test_failed_publish_rolls_back_then_retries_from_same_raw_data(self):
        self.complete_hall(self.session.start('hall'), 8.)
        previous = self.current()
        before = self.hashes(self.vector)
        # Replace the baseline in this session, then inject one failure at the durable index.
        pairs = self.session.data['measurements']['hall']['result']['force']['pairs']
        for pair in pairs:
            pair['cogging_force_N'] += 1.
        real_replace = os.replace
        def fail_index(src, dst):
            if Path(src).name == '结果.json' and Path(dst) == self.vector/'结果.json':
                raise PermissionError('fixture: index locked once')
            return real_replace(src, dst)
        with patch('prod_vector_reprocess.os.replace', side_effect=fail_index):
            with self.assertRaises(PermissionError):
                refresh_vector_compensation(self.session)
        self.assertIs(self.current(), previous)
        after = self.hashes(self.vector)
        self.assertIn(MARKER, after)
        del after[MARKER]
        self.assertEqual(after, before)
        recovered = refresh_vector_compensation(self.session)
        self.assertNotEqual(recovered['force_compensation']['source_sha256'],
                            previous['force_compensation']['source_sha256'])
        self.assertFalse((self.vector/MARKER).exists())
        self.assertEqual(self.hashes(self.raw), self.raw_hashes)


if __name__ == '__main__':
    unittest.main()
