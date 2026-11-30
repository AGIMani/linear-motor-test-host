"""Audit artifacts keep measured pairs separate from automatic horizontal alignment."""
import copy
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_report import (force_alignment_caption, write_force_alignment, plot_result,
                         important_parameters)


def example_force(status='applied'):
    raw, aligned = [], []
    for index in range(1, 40):
        x = index*.3
        forward = 4*math.sin(x)+2
        backward = 4*math.sin(x-.4)-2
        pair = dict(cycle=1, target_stroke_mm=x, forward_position_mm=x,
                    return_position_mm=x, forward_force_N=forward, return_force_N=backward,
                    cogging_force_N=(forward+backward)/2, friction_force_N=(forward-backward)/2,
                    status='已配对', note='original', forward_raw_force_N=forward,
                    return_raw_force_N=backward)
        raw.append(pair)
        f = 4*math.sin(x-.2)+2
        r = 4*math.sin(x-.2)-2
        aligned.append(dict(pair, forward_force_N=f, return_force_N=r,
                            cogging_force_N=(f+r)/2, friction_force_N=(f-r)/2, note='aligned'))
    return dict(raw_pairs=raw, pairs=[] if status == 'unreliable' else aligned,
                alignment=dict(status=status, algorithm='symmetric_position_alignment_v1',
                    shift_mm=.4, outbound_shift_mm=.2, return_shift_mm=-.2,
                    reason='形状不足' if status == 'unreliable' else '', confidence=.98))


class AlignmentReportTests(unittest.TestCase):
    def test_caption_uses_both_signed_shifts_and_explains_failed_alignment(self):
        text = force_alignment_caption(example_force())
        self.assertIn('去程 +0.200 mm', text)
        self.assertIn('回程 -0.200 mm', text)
        self.assertIn('无需平移', force_alignment_caption(example_force('no_shift')))
        self.assertIn('未通过：形状不足', force_alignment_caption(example_force('unreliable')))

    def test_export_retains_raw_values_and_full_metadata_without_changing_input(self):
        force = example_force()
        original = copy.deepcopy(force)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            write_force_alignment(folder, force, simulated=True)
            raw = list(csv.DictReader(io.StringIO((folder/'齿槽力_摩擦力_未对齐.csv').read_text(encoding='utf-8-sig'))))
            aligned = list(csv.DictReader(io.StringIO((folder/'齿槽力_摩擦力_对齐后.csv').read_text(encoding='utf-8-sig'))))
            self.assertAlmostEqual(float(raw[0]['去程力N']), force['raw_pairs'][0]['forward_force_N'], places=8)
            self.assertAlmostEqual(float(aligned[0]['去程力N']), force['pairs'][0]['forward_force_N'], places=8)
            self.assertNotEqual(raw[0]['去程力N'], aligned[0]['去程力N'])
            self.assertEqual(json.loads((folder/'力曲线水平对齐.json').read_text(encoding='utf-8')), force['alignment'])
            svg = (folder/'去回程力_水平对齐对比.svg').read_text(encoding='utf-8')
            for text in ('模拟数据', '水平对齐前', '水平对齐后', '去程 +0.200', '回程 -0.200', '0 N 基准线'):
                self.assertIn(text, svg)
            self.assertGreater((folder/'去回程力_水平对齐对比.png').stat().st_size, 20000)
        self.assertEqual(force, original)

    def test_unreliable_alignment_exports_raw_diagnostics_with_empty_aligned_table(self):
        force = example_force('unreliable')
        force['pairs'] = copy.deepcopy(force['raw_pairs'])  # Unshifted reference values are not an aligned result.
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            write_force_alignment(folder, force)
            aligned = list(csv.DictReader(io.StringIO((folder/'齿槽力_摩擦力_对齐后.csv').read_text(encoding='utf-8-sig'))))
            self.assertEqual(aligned, [])
            svg = (folder/'去回程力_水平对齐对比.svg').read_text(encoding='utf-8')
            self.assertIn('未得到可靠对齐结果', svg)
            self.assertIn('形状不足', svg)

    def test_main_hall_plot_and_summary_include_alignment_without_altering_hall(self):
        force = example_force()
        result = dict(force=force, series=dict(direction=['outbound','return'],
            position_mm=[0.,0.], raw_mm=[.01,.02], corrected_mm=[.001,.002]))
        original = copy.deepcopy(result)
        with tempfile.TemporaryDirectory() as directory:
            plot_result(Path(directory), 'hall', result, simulated=True)
            svg = (Path(directory)/'测量曲线.svg').read_text(encoding='utf-8')
            self.assertIn('原始去程力', svg)
            self.assertIn('去程力（对齐后）', svg)
            self.assertIn('去程 +0.200', svg)
        self.assertEqual(result, original)
        self.assertEqual(important_parameters('hall', result)['force_alignment'], force['alignment'])

    def test_application_result_text_explains_final_calculation(self):
        from prod_app import ProductionApp
        result = dict(force=example_force(), summary='测量完成')
        text = ProductionApp.result_text(SimpleNamespace(), 'hall', result)
        self.assertIn('已自动水平对齐', text)
        self.assertIn('去程 +0.200', text)
        self.assertIn('回程 -0.200', text)
        self.assertIn('共同位置', text)


if __name__ == '__main__':
    unittest.main()
