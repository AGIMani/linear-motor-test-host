"""Offline live-plot checks; use synthetic data and isolated simulation widgets only."""
import copy
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
import numpy as np
from prod_calibration import prepare_points, read_csv
from prod_hall_preview import preview_point, restore_preview, live_preview

PROFILE = dict(sin_offset=2048., cos_offset=2048., sin_amplitude=500., cos_amplitude=480., angle_sign=1)


def sample_point(index, phase, direction='outbound', force=2.):
    frames = []
    for noise in (-.02, -.01, 0., .01, .02):
        phi = phase + noise
        frames.append(dict(point_index=index, sin_raw=2048+500*math.sin(phi),
                           cos_raw=2048+480*math.cos(phi), source_hall_angle_rad=phi,
                           source_hall_position_mm=50+10*phi, comparison_magnetic_mm=10*phase,
                           iq_meas=0., iq_ref=0., ia_counts=0., ib_counts=0.))
    x = 10*phase
    point = dict(point_index=index, cycle=1, direction=direction, target_mm=x,
                 magnetic_relative_mm=x, comparison_magnetic_mm=x, plot_scale_sign=1,
                 source_hall_position_mm=50+x, hall_count=5,
                 hall_sin_raw_mean=np.mean([r['sin_raw'] for r in frames]),
                 hall_cos_raw_mean=np.mean([r['cos_raw'] for r in frames]))
    force_row = dict(point_index=index, cycle=1, direction=direction,
                     target_stroke_mm=x, position_mm=x, force_N=force,
                     valid_pair=True, stationary=True)
    return point, frames, force_row


def row_at(index, phase, direction='outbound', force=2.):
    point, frames, force_row = sample_point(index, phase, direction, force)
    return preview_point(point, frames, PROFILE, force_row)


def points(series, name):
    return next((s['points'] for s in series if s['name'] == name), [])


class PreviewTests(unittest.TestCase):
    def test_first_point_is_visible_without_fabricating_fit_or_pair(self):
        result = live_preview([row_at(1, 0.)])
        self.assertEqual(points(result['hall_series'], '去程修正前'), [(0., 0.)])
        self.assertEqual(points(result['force_series'], '去程实测力'), [(0., 2.)])
        self.assertFalse(points(result['force_series'], '齿槽力'))
        self.assertFalse(points(result['hall_series'], '去程临时拟合'))

    def test_per_frame_basis_matches_final_analysis_and_does_not_mutate_input(self):
        point, frames, force = sample_point(1, .4)
        originals = copy.deepcopy((point, frames, force))
        row = preview_point(point, frames, PROFILE, force)
        matrix, *_ = prepare_points([point], frames, PROFILE)
        np.testing.assert_allclose(row['preview_basis'], matrix[0], rtol=0, atol=0)
        self.assertGreater(abs(row['preview_basis'][2]-math.sin(.8)), .0001)
        self.assertEqual((point, frames, force), originals)
        live_preview([row])
        self.assertEqual((point, frames, force), originals)

    def test_partial_fit_updates_and_return_never_changes_outbound_fit(self):
        outbound = [row_at(i+1, i*.13) for i in range(20)]
        before = live_preview(outbound)
        self.assertEqual(len(points(before['hall_series'], '去程临时拟合')), 20)
        back = row_at(21, 19*.13, 'return', force=-1.)
        # Return drift must remain visible; it must not get its own zero/fit.
        back['source_hall_position_mm'] += .08
        back['preview_basis'][1] += .08
        after = live_preview(outbound+[back])
        self.assertEqual(points(before['hall_series'], '去程临时拟合'), points(after['hall_series'], '去程临时拟合'))
        self.assertAlmostEqual(points(after['hall_series'], '回程修正前')[0][1], .08)
        self.assertAlmostEqual(points(after['hall_series'], '回程临时验证')[0][1], .08, places=5)
        self.assertEqual(points(after['force_series'], '齿槽力'), [(24.7, .5)])
        self.assertEqual(points(after['force_series'], '摩擦力'), [(24.7, 1.5)])

    def test_bad_force_and_position_mismatch_do_not_form_pairs(self):
        forward, backward = row_at(1, 0.), row_at(2, 0., 'return')
        backward['force']['valid_pair'] = 'False'
        self.assertEqual(live_preview([forward, backward])['paired_count'], 0)
        backward['force']['valid_pair'] = 'True'
        backward['force']['position_mm'] = .1
        self.assertEqual(live_preview([forward, backward])['paired_count'], 0)
        self.assertEqual(live_preview([forward, backward], position_tolerance_mm=.2)['paired_count'], 1)

    def test_rank_deficiency_and_bad_raw_frames_keep_raw_curves(self):
        result = live_preview([row_at(i, 0.) for i in range(1, 10)])
        self.assertFalse(points(result['hall_series'], '去程临时拟合'))
        self.assertIn('相位覆盖暂不足', result['message'])
        point, frames, force = sample_point(1, 0.)
        row = preview_point(point, frames, PROFILE, force, require_raw_frames=True)
        self.assertIn('preview_error', row)
        self.assertNotIn('preview_basis', row)
        self.assertEqual(len(points(live_preview([row])['hall_series'], '去程修正前')), 1)

    def test_resume_rebuilds_complete_prefix_and_deduplicates_delivery(self):
        bundle = [sample_point(i+1, .13*i) for i in range(12)]
        restored = restore_preview([b[0] for b in bundle], [s for b in bundle for s in b[1]],
                                   PROFILE, [b[2] for b in bundle])
        expected = live_preview(restored)
        self.assertEqual(expected, live_preview(restored+restored[-2:]))
        self.assertEqual(len(points(expected['hall_series'], '去程临时拟合')), 12)

    def test_real_capture_callback_retains_only_latest_window_and_commit_order(self):
        from prod_combined import CombinedCapture
        from bench_hall_steps import HallStepCapture
        run = object.__new__(CombinedCapture)
        run.force_rows = []; run.preview_samples = []; run.pending_force = None
        writes = []
        with patch.object(HallStepCapture, '_row', lambda _self, name, data, fields=None: writes.append(name)):
            run._row('point_hall_samples', {'point_index':1})
            run._row('point_hall_samples', {'point_index':2})
            run._row('point_hall_samples', {'point_index':2})
            run.pending_force = {'point_index':2}
            run._row('hall_step_points', {'point_index':2})
        self.assertEqual(writes[-2:], ['force_points', 'hall_step_points'])
        self.assertEqual(len(run.preview_samples), 2)
        self.assertTrue(all(r['point_index'] == 2 for r in run.preview_samples))

    def test_simulation_restores_force_basis_and_resumes_without_duplicate_points(self):
        from prod_config import load_config
        from prod_recipes import make_recipe
        from prod_workflow import SimMeasurements, Cancelled
        config, _ = load_config()
        recipe = make_recipe(config, 'medium', 2, 'preview_offline', -16.95)
        engine = SimMeasurements(config, delay=0)
        with tempfile.TemporaryDirectory(prefix='hall_preview_sim_') as temp:
            events = []
            job = NS(recipe=recipe, folder=Path(temp), resume=False, task='hall', cancel=threading.Event(),
                     check=lambda:None, status=lambda *a:None)
            def emit(kind, value):
                events.append(value['row'])
                if len(events) == 12:
                    job.cancel.set()
                    raise Cancelled('offline checkpoint')
            job.emit = emit
            with self.assertRaises(Cancelled):
                engine._hall(job)
            self.assertEqual(len(events), 12)
            self.assertTrue(all('preview_basis' in r and 'force' in r for r in events))
            stored = read_csv(job.folder/'原始数据/hall_step_points.csv')
            self.assertNotIn('preview_basis', stored[0])
            self.assertNotIn('force', stored[0])
            original = (job.folder/'原始数据/hall_step_points.csv').read_bytes()
            events.clear(); job.cancel.clear(); job.resume = True
            job.emit = lambda kind, value: events.append(value['row'])
            result = engine._hall(job)
            stored = read_csv(job.folder/'原始数据/hall_step_points.csv')
            self.assertEqual(len(events), len(stored))
            self.assertEqual([r['point_index'] for r in events],list(range(1,len(stored)+1)))
            self.assertTrue(all('preview_basis' in r and 'force' in r for r in events))
            self.assertTrue(result['hall_fitted'])
            self.assertEqual((job.folder/'原始数据/previous_capture/segment_1/hall_step_points.csv').read_bytes(), original)
            self.assertFalse(job.retryable)


class UITests(unittest.TestCase):
    def test_live_tabs_redraw_batched_and_final_result_is_not_overwritten(self):
        root = APP.parents[1]
        with tempfile.TemporaryDirectory(prefix='hall_preview_ui_') as temp:
            os.environ['MPLCONFIGDIR'] = str(Path(temp)/'matplotlib')
            os.environ['TCL_LIBRARY'] = str(root/'runtime/tcl/tcl8.6')
            os.environ['TK_LIBRARY'] = str(root/'runtime/tcl/tk8.6')
            from prod_app import ProductionApp
            app = ProductionApp(simulate=True, results=Path(temp)/'results')
            try:
                app.geometry('1360x900+5000+5000')
                for timer in app.tk.call('after', 'info'):
                    app.after_cancel(timer)
                app._sequence_poll_ota = lambda:None
                app._refresh_devices = lambda:None
                app._sync_alignment_controls = lambda:None
                app.job = NS(task='hall', recipe={'settings':{'dynamic_force_speed_mm_s':1.}}, is_alive=lambda:True)
                generation = app._measurement_view_generation
                calls = []
                draw = app.draw_live_hall
                app.draw_live_hall = lambda rows: (calls.append(len(rows)), draw(rows))
                rows = [row_at(i+1, .13*i) for i in range(20)]
                for row in rows:
                    app.events.put(('measurement_view', (generation, 'point', dict(task='hall', row=row))))
                app._poll_impl()
                self.assertEqual(calls, [20])
                # A new point inside the 250 ms window is retained; the next
                # empty queue tick after the deadline draws the latest data.
                mark = app._hall_preview_last_draw
                app.events.put(('measurement_view', (generation, 'point', dict(task='hall', row=rows[-1]))))
                with patch('prod_app.time.monotonic', return_value=mark+.1):
                    app._poll_impl()
                self.assertEqual(calls, [20])
                with patch('prod_app.time.monotonic', return_value=mark+.3):
                    app._poll_impl()
                self.assertEqual(calls, [20, 21])
                calls[:] = [20]
                view = app.views['hall']
                self.assertTrue(points(view['chart'].series, '去程临时拟合'))
                self.assertTrue(any(s.get('points') and s['name'].endswith('去程实测力')
                                    for s in view['force_chart'].series))
                # Map each real Chart in turn; hidden-tab data must paint on Configure.
                notebook = view['chart'].master.master
                app.show_page('hall')
                for chart in (view['force_chart'], view['chart'], view['adc_chart']):
                    notebook.select(chart.master)
                    app.update()
                    self.assertGreater(chart.winfo_width(), 120)
                    self.assertGreater(len(chart.find_all()), 10)
                app.events.put(('measurement_view', (generation-1, 'point', dict(task='hall', row=rows[0]))))
                app._poll_impl()
                self.assertEqual(calls, [20])
                def finish(_job):
                    app.job = None
                    app.draw_result('hall', dict(series=dict(direction=['outbound'], position_mm=[0.],
                        raw_mm=[0.], corrected_mm=[0.]), force={'pairs':[]}))
                    view['result'].set('已完成')
                app._finish = finish
                app.events.put(('measurement_view', (generation, 'point', dict(task='hall', row=rows[-1]))))
                app.events.put(('finished', app.job))
                app._poll_impl()
                self.assertEqual(calls, [20])
                self.assertEqual(view['result'].get(), '已完成')
                self.assertEqual(view['chart'].chart_title, '霍尔位置误差')
                self.assertTrue(view['force_chart'].chart_title.startswith('齿槽力与摩擦力'))
                self.assertNotIn('实时预览', view['force_chart'].chart_title)
            finally:
                app.job = None
                app.destroy()


if __name__ == '__main__':
    unittest.main()
