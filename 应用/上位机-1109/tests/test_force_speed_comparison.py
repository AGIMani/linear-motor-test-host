"""Historical force overlays, traceability, gap handling and exported graphics."""
import copy
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import tkinter as tk
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_config import DEFAULTS
from prod_recipes import make_recipe
from prod_report import Workpiece, save_json
from prod_dynamic_speed import resolve_speed
from prod_force_speed_comparison import (MODE, RELATIVE_PNG, ZERO_COLOR, collect_runs,
    line_series, export_comparison, report_image_matches, saved_plot_model, speed_palettes)
from prod_chart import Chart


class ComparisonTests(unittest.TestCase):
    def test_palette_follows_requested_speed_across_single_and_partial_runs(self):
        expected = {
            .5: ('#7942AD', '#7942AD', '#A37713'),
            1.: ('#007F97', '#007F97', '#B94C77'),
            3.: ('#A37713', '#374B91', '#A45335'),
        }
        for speeds in ([3.], [1., .5], [2., 3., .5, 1.]):
            palettes = speed_palettes(speeds)
            self.assertEqual(len({p.force for p in palettes.values()}), len(speeds))
            for speed in set(speeds).intersection(expected):
                self.assertEqual(palettes[speed], expected[speed])

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.config = copy.deepcopy(DEFAULTS)
        self.recipe = make_recipe(self.config, 'large', 3, '多速度仿真验证', -19.)
        self.work = Workpiece(directory.name, self.recipe, simulate=True)
        self.work.set_origin(1535.539, 1)

    def capture(self, speed, *, offset=0., state='completed', mode=MODE, pending=False):
        recipe = copy.deepcopy(self.recipe)
        recipe['settings']['dynamic_force_speed_mm_s'] = speed
        self.work.select_recipe(recipe)
        folder = self.work.start('hall')
        actual = resolve_speed(speed, self.config['bench']['mechanics'])['actual_mm_s']
        save_json(folder/'原始数据/config.json', dict(simulated=True, config=dict(
            acquisition_mode=mode, speed_mm_s=speed, actual_speed_mm_s=actual)))
        pairs = [dict(status='已配对', target_stroke_mm=round(-.3*i, 9),
                      cogging_force_N=math.sin(i*.3)*(.9+.04*speed)+offset,
                      friction_force_N=.6+.15*speed+.05*math.cos(i*.2)) for i in range(1, 64)]
        result = dict(quality_valid=True, acquisition_mode=mode, force=dict(pairs=pairs),
                      summary='仿真对比图验证')
        save_json(folder/'结果.json', dict(result, recipe=recipe, simulated=True, task='hall'))
        job = NS(task='hall', state=state, error='', result=result)
        if not pending:
            self.work.complete(job)
        return folder, recipe, result, job

    def test_archives_keep_different_speeds_and_latest_actual_speed_replaces(self):
        self.capture(1., offset=0.)
        self.capture(2.)
        _, recipe, result, _ = self.capture(1.01, offset=5.)
        runs = collect_runs(self.work.folder, recipe, True)
        self.assertEqual([r['actual_mm_s'] for r in runs], [1.02, 1.98])
        self.assertEqual(runs[0]['requested_mm_s'], 1.01)
        self.assertEqual(runs[0]['pairs'], result['force']['pairs'])
        self.assertEqual(len(self.work.data['measurement_history']), 2)
        before = {str(p):p.read_bytes() for p in self.work.folder.rglob('结果.json')}
        loaded = Workpiece.load(self.work.folder, refresh=False)
        self.assertEqual(collect_runs(loaded.folder, recipe, True, data=loaded.data), runs)
        self.assertEqual(before, {str(p):p.read_bytes() for p in self.work.folder.rglob('结果.json')})
        self.capture(3., state='failed')
        self.assertEqual([r['actual_mm_s'] for r in collect_runs(self.work.folder, recipe, True)], [1.02, 1.98])

    def test_zero_identity_mode_and_stationary_captures_do_not_mix(self):
        self.capture(1.)
        self.work.set_origin(1536.539, 1)
        _, recipe, _, _ = self.capture(2.)
        self.capture(3., mode='stationary')
        self.assertEqual([r['actual_mm_s'] for r in collect_runs(self.work.folder, recipe, True)], [1.98])
        for other in (dict(recipe, serial='另一工件'), dict(recipe, end_mm=-16.95),
                      dict(recipe, profile='medium'), dict(recipe, motor_id=2)):
            self.assertEqual(collect_runs(self.work.folder, other, True), [])
        self.assertEqual(collect_runs(self.work.folder, recipe, False), [])

    def test_one_bad_archive_does_not_hide_other_valid_results(self):
        self.capture(1.)
        self.capture(2.)
        _, recipe, _, _ = self.capture(3.)
        archive = self.work.data['measurement_history'][0]
        (self.work.folder/archive['folder']/'结果.json').write_text('{broken', encoding='utf8')
        data = copy.deepcopy(self.work.data)
        data['measurement_history'].insert(0, dict(task='hall', recipe=None))
        self.assertEqual([r['actual_mm_s'] for r in collect_runs(self.work.folder, recipe, True, data=data)], [1.98, 3.])

    def test_invalid_points_break_lines_without_fabricating_values(self):
        _, recipe, _, _ = self.capture(1.)
        run = collect_runs(self.work.folder, recipe, True)[0]
        run['pairs'] = run['pairs'][:3]
        run['pairs'][1].update(status='漏点', cogging_force_N=None, friction_force_N=None)
        series = line_series([run])
        self.assertEqual(len(series), 4)
        self.assertTrue(all(len(line['points']) == 1 for line in series))
        self.assertEqual(len([line for line in series if line['name']]), 2)
        self.assertEqual({line['color'] for line in series}, {series[0]['color']})
        self.assertEqual([bool(line['dash']) for line in series], [False, False, True, True])

    def test_downloadable_curve_keeps_all_measured_segments_and_the_gap(self):
        target = self.work.folder/RELATIVE_PNG
        pairs = [dict(status='已配对' if x != 2 else '缺失', target_stroke_mm=x,
                      cogging_force_N=x, friction_force_N=9-x) for x in range(5)]
        save_json(target.with_suffix('.json'), dict(recipe=self.recipe, simulated=True,
                  runs=[dict(requested_mm_s=1., actual_mm_s=1., pairs=pairs)]))
        traces = saved_plot_model(target)['panels'][0]['traces']
        self.assertEqual([t['label'] for t in traces], ['1 mm/s · 齿槽力', '1 mm/s · 摩擦力', '0 N 基准线'])
        self.assertEqual(traces[0]['points'], [[0, 0, False], [1, 1, True], [3, 3, False], [4, 4, True]])

    def test_export_includes_pending_result_red_zero_and_portable_report(self):
        self.capture(1.)
        self.capture(2.)
        folder, recipe, result, job = self.capture(3., pending=True)
        self.assertEqual(self.work.data['measurements']['hall']['state'], 'running')
        export_comparison(folder, recipe, result, True)
        target = self.work.folder/RELATIVE_PNG
        self.assertGreater(target.stat().st_size, 10000)
        data = json.loads(target.with_suffix('.json').read_text(encoding='utf8'))
        self.assertEqual([r['actual_mm_s'] for r in data['runs']], [1.02, 1.98, 3.])
        self.assertEqual(data['zero_line_N'], 0.)
        self.assertEqual(data['zero_line_color'], ZERO_COLOR)
        csv = target.with_suffix('.csv').read_text(encoding='utf-8-sig')
        self.assertEqual(len(csv.splitlines()), 1+3*63)
        self.work.complete(job)
        self.assertTrue(report_image_matches(self.work.folder, recipe, self.work.origin_for('hall'), True))
        self.assertFalse(report_image_matches(self.work.folder, recipe, dict(reference_mm=12., axis_sign=1), True))
        html = self.work.report_path().read_text(encoding='utf8')
        self.assertIn('红线为 0 N', html)
        self.assertIn('data:image/png;base64,', html)
        if os.environ.get('FORCE_SPEED_COMPARISON_OUTPUT'):
            target_root = Path(os.environ['FORCE_SPEED_COMPARISON_OUTPUT'])
            target_root.mkdir(parents=True, exist_ok=True)
            shutil.copytree(self.work.folder, target_root/self.work.folder.name, dirs_exist_ok=True)

    def test_canvas_zero_is_visible_for_positive_and_negative_forces_and_legends_wrap(self):
        root = tk.Tk(); root.withdraw()
        self.addCleanup(root.destroy)
        chart = Chart(root, include_zero=True, zero_color=ZERO_COLOR, legend_wrap=True)
        for sign in (-1., 1.):
            with self.subTest(sign=sign), patch.object(chart, 'winfo_width', return_value=740), \
                 patch.object(chart, 'winfo_height', return_value=650):
                runs = [dict(requested_mm_s=s, actual_mm_s=s, pairs=[dict(status='已配对',
                        target_stroke_mm=-.3, cogging_force_N=sign*s, friction_force_N=sign*s*2)])
                        for s in range(1, 7)]
                chart.set_series(line_series(runs), title='不同速度对比')
                zero, = chart.find_withtag('zero_baseline')
                self.assertEqual(chart.itemcget(zero, 'fill'), ZERO_COLOR)
                x1, y1, x2, y2 = chart.coords(zero)
                self.assertEqual(y1, y2)
                plot_top = chart._legend_layout[-1][1]+18
                self.assertTrue(plot_top <= y1 <= 604)
                label, = chart.find_withtag('zero_baseline_label')
                self.assertGreaterEqual(chart.bbox(label)[1], plot_top)
                legends = chart.find_withtag('wrapped_legend')
                self.assertEqual(len(legends), 12)
                self.assertGreater(len({chart.coords(item)[1] for item in legends}), 1)
        default = Chart(root)
        self.assertFalse(default.include_zero)
        self.assertFalse(default.legend_wrap)


if __name__ == '__main__':
    unittest.main()
