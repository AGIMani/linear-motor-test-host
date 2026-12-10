"""Regression cases for an ambiguous scalar Hall position and independent two-channel validation."""
import csv
import math
from pathlib import Path
import tempfile
import unittest

from prod_calibration import PositionNodeError
from prod_hall_adc_path import fit_path, position_from_adc, valid_path, verified_result
from prod_position_lut import TAG, alignment_prefix_table, make_result


class AdcPathTests(unittest.TestCase):
    def make_capture(self, root, sign=1, return_offset=0, ambiguous=False, end_slope=1.5):
        rows = []
        for leg in ('outbound', 'return'):
            for j in range(401):
                u = j/200 if leg == 'outbound' else (400-j)/200
                raw = u if u <= 1.4 else 1.4-(u-1.4)*end_slope
                signal = raw if ambiguous else u
                rows.append(dict(direction=leg, raw_mm=sign*raw, truth_mm=sign*u,
                                 sin_raw=1500+200*signal+(return_offset if leg == 'return' else 0),
                                 cos_raw=2100+30*math.sin(signal), t=len(rows)*.01, seq=len(rows)+1))
        with (root/'position_lut_samples.csv').open('w', encoding='utf8', newline='') as out:
            writer=csv.DictWriter(out,fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        return dict(simulated=True, config=dict(position_datum=TAG+1, position_zero_rad=.2,
                    can_motor_id=5, start_mm=0., end_mm=sign*2.))

    def test_fine_node_fold_rejects_both_whole_stroke_and_prefix_even_with_adc(self):
        from prod_position_lut import measured_pairs
        for sign in (-1, 1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as name:
                folder = Path(name)
                meta = self.make_capture(folder, sign, end_slope=.4)
                # A true reversal at the measured center must also reject the end-fold/prefix path.
                path = folder/'position_lut_samples.csv'
                with path.open(encoding='utf-8', newline='') as stream:
                    rows = list(csv.DictReader(stream))
                for row in rows:
                    x = float(row['raw_mm'])
                    if row['direction'] == 'outbound' and .35 < sign*x < .45:
                        row['truth_mm'] = x - sign*.2
                with path.open('w', encoding='utf-8', newline='') as stream:
                    writer = csv.DictWriter(stream, fieldnames=rows[0])
                    writer.writeheader()
                    writer.writerows(rows)
                with self.assertRaisesRegex(PositionNodeError, '节点回折') as failed:
                    make_result(folder, meta, {}, dict(passive_current_limit_counts=30))
                pairs = measured_pairs(folder, meta['config'], 30, simulated=True)
                with self.assertRaises(PositionNodeError) as prefix:
                    alignment_prefix_table(pairs, meta['config'], .1)
                self.assertEqual(str(prefix.exception), str(failed.exception))

    def test_fold_uses_outbound_adc_only_in_both_directions_of_travel(self):
        for sign in (1, -1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as name:
                folder=Path(name)
                settings=dict(passive_current_limit_counts=30)
                result=make_result(folder,self.make_capture(folder,sign),{},settings)
                self.assertNotIn('position_lut',result)
                self.assertTrue(valid_path(result['host_adc_path']))
                self.assertLess(result['metrics']['return_validation']['after']['rmse_mm'],.1)
                altered=make_result(folder,self.make_capture(folder,sign,return_offset=3),{},settings)
                self.assertEqual(altered['host_adc_path'],result['host_adc_path'])
                self.assertGreater(altered['metrics']['return_validation']['after']['rmse_mm'],
                                   result['metrics']['return_validation']['after']['rmse_mm'])
                with self.assertRaisesRegex(ValueError,'回程验证超限'):
                    make_result(folder,self.make_capture(folder,sign,return_offset=80),{},settings)
                with self.assertRaisesRegex(ValueError,'回程验证超限'):
                    make_result(folder,self.make_capture(folder,sign,return_offset=3),{},
                                dict(settings,hall_validation_rmse_mm=.002))

    def test_ambiguous_end_is_excluded_for_every_motor_size(self):
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            for sign in (-1, 1):
                meta = self.make_capture(folder, sign, ambiguous=True)
                for size, node in (('大电机', 3), ('中电机', 2), ('小电机', 2)):
                    with self.subTest(sign=sign, size=size):
                        meta['config'].update(can_motor_id=node, motor_size=size)
                        result = make_result(folder, meta, {'motor_size': size}, dict(passive_current_limit_counts=30))
                        table = result['position_lut']
                        scope = table['alignment_range']
                        self.assertEqual(scope['requested_stroke_mm'], [0., sign*2.])
                        stop = scope['stroke_mm'][1]
                        self.assertTrue(0 < sign*stop < 1.4)
                        self.assertLessEqual(max(map(abs, result['series']['position_mm'])), abs(stop))
                        self.assertGreater(scope['return_points'], 0)
                        self.assertTrue(all(n > 0 for n in table['outbound_counts']))

    def test_only_medium_reports_both_return_errors_above_the_old_limits(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            meta = self.make_capture(folder, return_offset=80)
            for node in (2, 5):
                meta['config'].update(can_motor_id=node, motor_size='中电机')
                for explicit in ({}, dict(hall_validation_rmse_mm=.001, hall_validation_max_mm=.002)):
                    settings = dict(passive_current_limit_counts=30, **explicit)
                    with self.subTest(node=node, settings=settings):
                        result = make_result(folder, meta, {}, settings)
                        self.assertEqual(result['profile']['motor_size'], '中电机')
                        self.assertFalse(result['limits_configured'])
                        error = result['metrics']['return_validation']['after']
                        self.assertGreater(error['rmse_mm'], .1)
                        self.assertGreater(error['max_abs_mm'], .3)
                        result['comparison_frame'] = {'datum': TAG+1}
                        self.assertTrue(verified_result(result))
                        result['recipe'] = dict(profile='medium', motor_id=node, settings=settings)
                        self.assertTrue(verified_result(result))
                        result['recipe']['profile'] = 'small'
                        self.assertFalse(verified_result(result))
                        result['recipe']['profile'] = 'medium'
                        error['rmse_mm'] += .01
                        self.assertFalse(verified_result(result))
            for size, node in (('小电机', 2), ('大电机', 3)):
                meta['config'].update(can_motor_id=node, motor_size=size)
                with self.subTest(size=size), self.assertRaisesRegex(ValueError, '回程验证超限'):
                    make_result(folder, meta, {'motor_size':size}, dict(passive_current_limit_counts=30))

    def test_each_size_detects_a_fold_on_the_return_leg_alone(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            meta = self.make_capture(folder)
            path = folder/'position_lut_samples.csv'
            with path.open(newline='', encoding='utf8') as src:
                rows = list(csv.DictReader(src))
            for row in rows:
                if row['direction'] == 'outbound':
                    row['raw_mm'] = row['truth_mm']
            with path.open('w', newline='', encoding='utf8') as dst:
                writer = csv.DictWriter(dst, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
            for size, node in (('大电机', 3), ('中电机', 5), ('小电机', 1)):
                with self.subTest(size=size):
                    meta['config'].update(motor_size=size, can_motor_id=node)
                    result = make_result(folder, meta, {'motor_size':size}, dict(passive_current_limit_counts=30))
                    table = result['alignment_position_lut']
                    self.assertLess(table['alignment_range']['stroke_mm'][1], 1.4)
                    self.assertIn('host_adc_path', result)

    def test_error_plot_uses_only_retained_points_for_both_curves_and_rmse(self):
        from matplotlib.figure import Figure
        from prod_report import _draw_hall_position_axes
        for sign in (-1, 1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as name:
                folder = Path(name)
                meta = self.make_capture(folder, sign, return_offset=3)
                result = make_result(folder, meta, {'motor_size':'小电机'}, dict(passive_current_limit_counts=30))
                s = result['series']
                start, end = result['alignment_position_lut']['alignment_range']['stroke_mm']
                lo, hi = sorted((start, end))
                axes = Figure().subplots(2, 1)
                _draw_hall_position_axes(axes, result, show_rmse=True)
                for axis, leg in zip(axes, ('outbound', 'return')):
                    rows = [i for i, x in enumerate(s['position_mm']) if s['direction'][i] == leg and lo <= x <= hi]
                    self.assertLess(len(rows), s['direction'].count(leg))
                    labels = {line.get_label():line for line in axis.lines}
                    errors = []
                    for label, column in (('修正前', 'raw_mm'), ('修正后', 'corrected_mm')):
                        xs = [s['position_mm'][i] for i in rows]
                        ys = [s[column][i]-s['position_mm'][i] for i in rows]
                        self.assertEqual(list(labels[label].get_xdata()), xs)
                        self.assertEqual(list(labels[label].get_ydata()), ys)
                        errors.append(math.sqrt(sum(v*v for v in ys)/len(ys)))
                    self.assertEqual(tuple(axis.get_xlim()), (lo, hi))
                    self.assertIn(f'RMSE {errors[0]:.4f} → {errors[1]:.4f} mm', axis.get_title())
                self.assertEqual(len(s['position_mm']), 802)

    def test_speed_overlays_share_the_reference_tables_retained_range(self):
        import json
        from prod_force_sweep import PASS, PLAN, SPEEDS, pass_folder
        from prod_hall_speed_errors import position_error_runs
        from prod_position_lut import hall_error_plot_data
        for ambiguous in (False, True):
            with self.subTest(ambiguous=ambiguous), tempfile.TemporaryDirectory() as name:
                base = Path(name)
                items = [dict(requested_mm_s=s, actual_mm_s=s) for s in SPEEDS]
                for item in items:
                    speed = item['requested_mm_s']
                    folder = pass_folder(base, speed)
                    raw = folder/'原始数据'
                    raw.mkdir(parents=True)
                    meta = self.make_capture(raw, sign=-1, return_offset=speed, ambiguous=ambiguous)
                    meta.update(origin=[100., 1], hall_position=dict(profile={'motor_size':'小电机'}))
                    meta['config'].update(motor_size='小电机', can_motor_id=1)
                    (raw/'config.json').write_text(json.dumps(meta), encoding='utf8')
                    model = {}
                    if speed == 1.:
                        model = make_result(raw, meta, meta['hall_position']['profile'], dict(passive_current_limit_counts=30))
                        reference = model
                    (folder/PASS).write_text(json.dumps(dict(run_id='fold', round_trip=item, result=model)), encoding='utf8')
                (base/PLAN).write_text(json.dumps(dict(run_id='fold', completed=items)), encoding='utf8')
                runs = position_error_runs(base, dict(reference, speed_sweep=dict(
                    run_id='fold', runs=items, hall_reference_speed_mm_s=1.)))
                expected, _ = hall_error_plot_data(reference)
                self.assertEqual(len(runs), len(items))
                for run in runs:
                    self.assertFalse(run['reason'], run['reason'])
                    series = run['series']
                    self.assertEqual(series['position_mm'], expected['position_mm'])
                    for leg, key in (('outbound','outbound'), ('return','return_validation')):
                        indices = [i for i, d in enumerate(series['direction']) if d == leg]
                        for stage, column in (('before','raw_mm'), ('after','corrected_mm')):
                            squared = [(series[column][i] - series['position_mm'][i])**2 for i in indices]
                            self.assertAlmostEqual(run['metrics'][key][stage]['rmse_mm'], math.sqrt(sum(squared)/len(squared)))

    def test_zero_knot_jitter_is_distinct_from_a_fold(self):
        def fit(sign, noisy_leg, first_bins):
            pairs = []
            for leg in ('outbound', 'return'):
                indices = range(21) if leg == 'outbound' else range(20, -1, -1)
                for index in indices:
                    x = index / 10
                    raw = max(0., min(x, 1.4) - .1) - max(0., x - 1.4) * .4
                    if leg == 'outbound':
                        raw = max(0., x - .1)  # Isolate departure jitter from a return-only end fold.
                    if index < 3:
                        raw = (first_bins if leg == noisy_leg else (0., .01, .1))[index]
                    pairs.append((leg, sign * raw, sign * x, len(pairs) * .01, len(pairs)))
            cfg = dict(start_mm=0., end_mm=sign * 2., position_zero_rad=.2, position_datum=TAG + 1)
            return alignment_prefix_table(pairs, cfg, .1)

        for sign in (-1, 1):
            for leg in ('outbound', 'return'):
                with self.subTest(sign=sign, leg=leg):
                    # Both first medians round to raw knot zero on the board.
                    table = fit(sign, leg, (-.0039, -.0062, .0993))
                    self.assertEqual(table['alignment_range']['stroke_mm'], [0., sign * 1.3])
                    self.assertEqual(table['codes'][0], 0)
                    self.assertTrue(all(table['outbound_counts']))
                    # These near-zero readings pass the 0.2 mm datum check but never leave the zero knot.
                    for evidence, outbound_error in (((-.0039, -.0062, .004), '单调板表区间'),
                                                     ((.045, -.04, .1), '单调板表区间'),
                                                     ((0., -.07, .1), '节点回折')):
                        expected = outbound_error if leg == 'outbound' else '单调板表区间'
                        with self.subTest(evidence=evidence), self.assertRaisesRegex(ValueError, expected):
                            fit(sign, leg, evidence)

    def test_projected_position_needs_only_the_two_adc_values(self):
        table=dict(version=1,step_mm=.1,datum=TAG+1,zero_rad=0.,node=5,
                   position_mm=[0.,.1,.2],adc=[[1500,1600],[1600,1610],[1700,1620]],
                   outbound_counts=[10,10,10])
        self.assertAlmostEqual(position_from_adc(table,[[1550,1605]])[0],.05)
        with self.assertRaises(ValueError):
            position_from_adc(table,[[float('nan'),1605]])

    def test_only_medium_resolves_a_quantized_tie_from_outbound_frames(self):
        # At 0.1 and 0.2 mm both component medians are identical, but the
        # measured distributions have different centers within the ADC count.
        pairs, adc = [], []
        for x, cos in [(0., [2000]*5), (.1, [2003, 2003, 2004, 2004, 2004]),
                       (.2, [2004, 2004, 2004, 2005, 2005]), (.3, [2008]*5)]:
            for reading in cos:
                pairs.append(('outbound', x, x, .01*len(pairs), len(pairs)))
                adc.append((1500, reading))
        config = dict(can_motor_id=2, position_datum=TAG+1, position_zero_rad=0., start_mm=0.)
        for size in ('小电机', '大电机', None):
            with self.subTest(size=size), self.assertRaises(ValueError):
                fit_path(pairs, adc, dict(config, motor_size=size))
        for size in ('小电机', '大电机', '中电机'):
            with self.subTest(retained=size):
                table = fit_path(pairs, adc, dict(config, motor_size=size), retained_prefix=True)
                self.assertTrue(valid_path(table))
                with self.assertRaises(ValueError):
                    fit_path(pairs, [(1500, 2000)]*len(adc), dict(config, motor_size=size), retained_prefix=True)
        medium = dict(config, motor_size='中电机')
        with self.assertRaises(ValueError):
            fit_path(pairs, adc, medium, motor_size='小电机')
        table = fit_path(pairs, adc, medium)
        self.assertTrue(valid_path(table))
        self.assertLess(table['adc'][1][1], table['adc'][2][1])
        self.assertEqual(table, fit_path(pairs+[('return', 10., 10., 1., 99)],
                                         adc+[(0, 0)], medium))
        with self.assertRaises(ValueError):
            fit_path(pairs[:5]+pairs[10:], adc[:5]+adc[10:], medium)
        with self.assertRaises(ValueError):
            fit_path(pairs, [(1500, 2000)]*len(adc), medium)

    def test_medium_zero_reference_uses_only_the_stationary_outbound_start(self):
        settings = dict(passive_current_limit_counts=30)
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            meta = self.make_capture(folder)
            meta['config']['motor_size'] = '中电机'
            path = folder/'position_lut_samples.csv'
            with path.open(encoding='utf-8', newline='') as src:
                rows = list(csv.DictReader(src))
            stationary = [dict(rows[0], sin_raw=1500 + i%4) for i in range(20)]
            rows = stationary + rows
            for i, row in enumerate(rows):
                row.update(t=i*.01, seq=i+1)

            def calculate():
                with path.open('w', encoding='utf-8', newline='') as dst:
                    writer = csv.DictWriter(dst, fieldnames=rows[0])
                    writer.writeheader()
                    writer.writerows(rows)
                return make_result(folder, meta, {'motor_size':'中电机'}, settings)

            result = calculate()
            table = result['host_adc_path']
            self.assertEqual(table['version'], 2)
            reference = table['outbound_zero']
            self.assertGreaterEqual(reference['frames'], len(stationary))
            self.assertNotEqual(reference['offset_mm'], 0.)
            self.assertAlmostEqual(sum(result['series']['corrected_mm'][:reference['frames']]) /
                                   reference['frames'], reference['scale_mm'])
            result.update(comparison_frame={'datum':TAG+1}, recipe={'profile':'medium', 'motor_id':5})
            self.assertTrue(verified_result(result))
            result['recipe']['profile'] = 'small'
            self.assertFalse(verified_result(result))
            result['recipe']['profile'] = 'medium'
            reference['frames'] += 1
            self.assertFalse(verified_result(result))
            reference['frames'] -= 1
            for row in rows:
                if row['direction'] == 'return':
                    row['sin_raw'] = float(row['sin_raw']) + 4
            self.assertEqual(calculate()['host_adc_path'], table)
            settings.update(hall_validation_rmse_mm=.001, hall_validation_max_mm=.001)
            measured = calculate()
            measured.update(comparison_frame={'datum': TAG+1},
                            recipe=dict(profile='medium', motor_id=5, settings=settings))
            self.assertGreater(measured['metrics']['return_validation']['after']['rmse_mm'], .001)
            self.assertTrue(verified_result(measured))

