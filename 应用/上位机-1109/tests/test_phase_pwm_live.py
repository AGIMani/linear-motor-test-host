"""Exercise live PWM/current plots via real Tk events and the simulated worker."""
import copy
import json
import os
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
os.environ.setdefault('TCL_LIBRARY', str(APP.parents[1]/'runtime/tcl/tcl8.6'))
os.environ.setdefault('TK_LIBRARY', str(APP.parents[1]/'runtime/tcl/tk8.6'))

from prod_phase_hall import SimPhaseHallJob, phase_hall_defaults, PHASE_CURRENT_LIMIT_A
from prod_phase_pwm_report import analyze_pwm_current, current_equation
import test_sequence_power_consent as ui_fixture


class LivePwmTests(unittest.TestCase):
    def setUp(self):
        self.fixture = ui_fixture.SequencePowerConsentTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.app = self.fixture.app
        self.panel = self.app.views['phase_hall']['pwm_current']
        cfg, meta = phase_hall_defaults('large', node=3)
        self.generator = SimPhaseHallJob(cfg, self.app.results_root/'unused',
                                         lambda *args: None, profile_meta=meta)

    def row(self, phase, pwm, position_index=1):
        point = dict(target_ccr=pwm, measured_A=.001*pwm if phase == 'A' else .002*pwm+.03,
                     leg='increase', scan_segment='positive_out', scan_segment_end=False,
                     scan_endpoint_reason='', current_pwm_saturated=False)
        return self.generator._scan_row(point, phase, position_index, -3.*(position_index-1), 1)

    def poll_at(self, at):
        with patch('prod_app.time.monotonic', return_value=at):
            self.app._poll_impl()
        self.fixture.cancel_timers()

    def test_live_batch_last_point_and_new_workpiece(self):
        app = self.app
        emit = app._measurement_emitter('phase_hall')
        app.phase_last_draw_at = 100.
        emit('phase_point', self.row('A', 0))
        self.poll_at(100.1)
        self.assertFalse(self.panel.charts['A'].series)
        # Redraw even when the next poll has no new points (e.g. a 20 s wait).
        self.poll_at(100.3)
        self.assertEqual(len(self.panel.charts['A'].series[0]['points']), 1)
        self.assertEqual(len(self.panel.charts['A'].series), 2)
        self.assertIn('等待第二个不同档位', self.panel.captions['A'].get())
        self.assertFalse(self.panel.charts['B'].series)
        emit('phase_point', self.row('A', 700))
        emit('phase_point', self.row('B', -700))
        emit('phase_point', self.row('B', 700))
        self.poll_at(100.4)
        self.assertEqual(len(self.panel.charts['A'].series), 2)
        self.poll_at(100.6)
        for phase in ('A', 'B'):
            self.assertEqual(len(self.panel.charts[phase].series), 3)
            self.assertIn('R² = 1.0000', self.panel.captions[phase].get())
        emit('phase_point', self.row('A', -700, position_index=2))
        self.poll_at(100.9)
        self.assertEqual(len(self.panel.charts['A'].series[0]['points']), 3)
        self.assertEqual(len(self.panel.charts['B'].series[0]['points']), 2)
        # Old queued events must not repaint a newly selected workpiece.
        emit('phase_point', self.row('B', 1400))
        app.serial.set('SIM-EMPTY-PWM')
        self.poll_at(101.2)
        self.assertFalse(app.phase_rows)
        for phase in ('A', 'B'):
            self.assertFalse(self.panel.charts[phase].series)
            self.assertEqual(self.panel.captions[phase].get(), '')
        self.fixture.errors.assert_not_called()

    def test_historical_register_banks_are_read_with_the_recorded_mapping(self):
        from prod_phase_checkpoint import recorded_a_driver

        rows = [self.row(phase, value) for phase in ('A', 'B') for value in (-700, 700)]
        old = []
        for row in rows:
            sample = dict(row)
            sample.pop('phase_a_driver')
            for a, b in [('ccr_pa0', 'ccr_pa22'), ('ccr_pa1', 'ccr_pa25')]:
                sample[a], sample[b] = row[b], row[a]
            old.append(sample)
        self.assertEqual(recorded_a_driver(old), 'DRV2')
        self.assertEqual(analyze_pwm_current(old), analyze_pwm_current(rows))
        self.assertEqual(recorded_a_driver(old + rows), 'mixed')

    def test_rejects_unconfirmed_nonintegral_and_invalid_current(self):
        valid = [self.row('A', -700), self.row('A', 700),
                 self.row('B', -700), self.row('B', 700)]
        invalid = [dict(valid[1], ccr_confirmed=False), dict(valid[1], target_ccr=-700),
                   dict(valid[1], sample_count=0), dict(valid[1], ia_A=float('nan')),
                   dict(valid[1], ccr_pa0=4199.2), dict(valid[1], ccr_pa1=-1),
                   dict(valid[1], sample_count=1.5), dict(valid[1], ia_A=float('inf'))]
        points, fits = analyze_pwm_current(valid+invalid)
        self.assertEqual([x for x, _ in points['A']], [-700, 700])
        self.assertAlmostEqual(points['A'][0][1], -.7)
        self.assertAlmostEqual(points['A'][1][1], .7)
        self.assertAlmostEqual(fits['A']['slope_A_per_CCR'], .001)
        self.assertAlmostEqual(fits['B']['slope_A_per_CCR'], .002)
        self.assertAlmostEqual(fits['B']['intercept_A'], .03)
        # Checkpoint reloads can serialize integral CCR fields as decimal strings.
        restored = [{k: (str(float(v)) if k.startswith('ccr_pa') or k in ('target_ccr', 'sample_count')
                          else str(v)) for k, v in row.items()} for row in valid]
        self.assertEqual(analyze_pwm_current(restored), (points, fits))
        self.panel.set_rows(valid+invalid)
        for phase in ('A', 'B'):
            self.assertEqual(self.panel.charts[phase].series[0]['points'], points[phase])
        self.panel.set_rows([dict(valid[1], ia_A=.5), dict(valid[0], ia_A=.5)])
        self.assertIn('R² = —', self.panel.captions['A'].get())

    def test_actual_simulation_live_fits_match_saved_report_and_reload(self):
        app = self.app
        snapshots = []
        original = self.panel.set_rows
        def observe(rows):
            original(rows)
            if app.phase_job is not None and app.phase_job.state == 'running':
                snapshots.append({phase: len(chart.series[0]['points']) if chart.series else 0
                                  for phase, chart in self.panel.charts.items()})
        with patch.object(self.panel, 'set_rows', side_effect=observe):
            self.assertFalse(app.sequence_power.get())
            app.sequence_remeasure_buttons['phase_hall'].invoke()
            self.assertTrue(app.sequence_power.get())
            self.fixture.finish()
        self.assertTrue(any(s['A'] >= 2 and s['B'] == 0 for s in snapshots), snapshots)
        self.assertTrue(any(s['A'] >= 26 and s['B'] >= 2 for s in snapshots), snapshots)
        record = app.session.data['measurements']['phase_hall']
        self.assertEqual(record['state'], 'completed')
        report_dir = app.session.report_path().parent
        fits = json.loads((report_dir/'汇总.json').read_text(encoding='utf-8'))[
            'measurements']['phase_hall']['parameters']['pwm_current_fits']
        _, current_fits = analyze_pwm_current(app.phase_rows)
        self.assertEqual(fits, current_fits)
        positions = len(app.phase_meta['positions_mm'])
        profile = app.recipe()['profile']
        for phase in ('A', 'B'):
            fit = fits[phase]
            self.assertEqual(fit['points'], 26*positions)
            self.assertEqual(fit['pwm_levels'], 13)
            expected_slope = PHASE_CURRENT_LIMIT_A[profile]*.85*(1. if phase == 'A' else .94)/4199
            self.assertAlmostEqual(fit['slope_A_per_CCR'], expected_slope)
            self.assertIn(current_equation(fit), self.panel.captions[phase].get())
            series = self.panel.charts[phase].series
            self.assertEqual(len(series[0]['points']), fit['points'])
            for pwm, current in series[-1]['points']:
                self.assertAlmostEqual(current, expected_slope*pwm)
        expected_series = {phase: copy.deepcopy(chart.series) for phase, chart in self.panel.charts.items()}
        # Restoring completed or partial records uses the same full sample set.
        entry = dict(folder=app.session.folder/record['folder'], result=record['result'],
                     recipe=app.session.recipe_for('phase_hall'), archived=False, completed=True)
        app.phase_rows = []
        app.clear_charts(app.views['phase_hall'])
        app._display_saved_result('phase_hall', entry)
        self.assertTrue(entry['completed'], entry.get('error'))
        for phase in ('A', 'B'):
            self.assertEqual(self.panel.charts[phase].series, expected_series[phase])
        entry['completed'] = False
        app._display_saved_result('phase_hall', entry)
        for phase in ('A', 'B'):
            self.assertEqual(self.panel.charts[phase].series, expected_series[phase])
        print(f'\nPWM live simulation: {positions} positions, A/B each {26*positions} valid points; report matches.', flush=True)

    def test_layout_below_hall_panels_at_both_window_sizes(self):
        app = self.app
        app.show_page('phase_hall')
        app.geometry('1360x900+5000+5000')
        app.deiconify()
        app.phase_rows = [self.row(phase, pwm) for phase in ('A', 'B') for pwm in (-4199, 0, 4199)]
        app.draw_phase_hall()
        for size in ('1360x900', '1100x740'):
            app.geometry(size+'+5000+5000')
            app.update_idletasks()
            self.fixture.cancel_timers()
            old = app.views['phase_hall']['phase_canvas']
            self.assertGreater(self.panel.winfo_y(), old.winfo_y()+old.winfo_height())
            for phase, chart in self.panel.charts.items():
                self.assertGreater(chart.winfo_width(), 280)
                text = [chart.itemcget(item, 'text') for item in chart.find_all() if chart.type(item) == 'text']
                self.assertIn(f'{phase} 相', text)
                self.assertIn('实测相电流 / A', text)
                self.assertIn('PWM 回读差值 ΔCCR（计数）', text)
                self.assertTrue(any(chart.type(item) == 'oval' for item in chart.find_all()))
            app.sequence_canvas.yview_moveto(1)
            app.update_idletasks()
            self.assertAlmostEqual(app.sequence_canvas.yview()[1], 1.)


if __name__ == '__main__':
    unittest.main()
