"""Verify D-axis labels, relative ruler geometry and creation of portable result plots."""
from pathlib import Path
import sys
import tempfile
import unittest
import warnings

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from matplotlib.backend_bases import ResizeEvent
from matplotlib.backends.backend_agg import FigureCanvasAgg
from prod_vector_angle_plot import angle_plot_data, make_angle_figure, save_angle_plot


class AnglePlotTests(unittest.TestCase):
    def setUp(self):
        self.rows = [
            dict(position_mm=-1., absolute_position_mm=101., theta_e_wrapped_deg=-90.6,
                 command_deg=0., leg='forward'),
            dict(position_mm=-2., absolute_position_mm=102., theta_e_wrapped_deg=-46.4,
                 command_deg=45., leg='reverse')]
        self.cfg = dict(scale_zero_absolute_mm=100., scale_coordinate_sign=-1, force_q_sign=1, peak_sign=1)
        self.model = dict(slope_deg_per_mm=45., x_reference_mm=101., intercept_at_reference_deg=270.,
                          electrical_period_mm=8., rmse_deg=.5)
        self.result = dict(fit=dict(valid=False, reason='残差超限', diagnostic_fit=self.model),
                           peaks=self.rows, scan_config=self.cfg, angle_plot_context=dict(
                               motor_size='中电机',serial='M01',captured_at='2026-11-20T15:23:00'))

    def test_labels_follow_measured_wrapped_D_angle_and_relative_fit_changes_sign(self):
        data = angle_plot_data(self.result)
        self.assertTrue(data['diagnostic'])
        self.assertFalse(data['fit_valid'])
        self.assertEqual(data['line'], [(-2.,315.),(-1.,270.)])
        self.assertEqual([p['label'] for p in data['points']], ['269.4°','313.6°'])
        self.assertAlmostEqual(data['points'][0]['y'], 269.4)
        self.assertAlmostEqual(data['points'][1]['y'], 313.6)
        self.assertEqual([p['leg'] for p in data['points']], ['forward', 'reverse'])

    def test_valid_fit_keeps_cycle_but_failed_unwrap_has_no_line(self):
        detailed = [dict(p, theta_e_unwrapped_deg=p['theta_e_wrapped_deg']+360) for p in self.rows]
        valid = dict(self.result, fit=dict(self.model, valid=True, points_detail=detailed))
        data = angle_plot_data(valid)
        self.assertTrue(data['fit_valid'])
        self.assertFalse(data['diagnostic'])
        self.assertTrue(data['unwrapped'])
        self.assertEqual(data['points'][0]['y'], detailed[0]['theta_e_unwrapped_deg'])
        data = angle_plot_data(dict(self.result, fit=dict(valid=False, reason='周期未知')))
        self.assertFalse(data['unwrapped'])
        self.assertFalse(data['line'])
        self.assertEqual(data['points'][0]['y'], self.rows[0]['theta_e_wrapped_deg']%360)

    def test_small_live_canvas_and_export_keep_chinese_and_real_source_context(self):
        with warnings.catch_warnings(record=True) as issues:
            fig = make_angle_figure(self.result)
            canvas = FigureCanvasAgg(fig)
            fig.set_size_inches(7, 4.6)
            ResizeEvent('resize_event', canvas)._process()
            canvas.draw()
            renderer = canvas.get_renderer()
            self.assertIn('中电机', fig.texts[0].get_text())
            self.assertIn('2026年11月20日 15:23', fig.texts[1].get_text())
            self.assertIn('FOC A/α 轴为 0°（DRV1）', fig.texts[1].get_text())
            for artist in fig.texts:
                self.assertLessEqual(artist.get_window_extent(renderer).xmax, fig.bbox.xmax+1)
            with tempfile.TemporaryDirectory() as tmp:
                save_angle_plot(tmp, self.result)
                self.assertTrue((Path(tmp)/'电角度标定_磁栅.png').read_bytes().startswith(b'\x89PNG'))
                self.assertIn('<svg', (Path(tmp)/'电角度标定_磁栅.svg').read_text(encoding='utf-8'))
        self.assertFalse(any('Glyph' in str(w.message) for w in issues))


if __name__ == '__main__':
    unittest.main()
