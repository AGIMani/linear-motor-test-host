"""Folded scalar Hall positions retain their prefix and the full raw scan without a host lookup."""
import csv
import math
from pathlib import Path
import tempfile
import unittest

from prod_calibration import PositionNodeError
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

    @staticmethod
    def _write_scan(folder, sign, outbound, backward):
        rows = []
        for leg, points in (('outbound', outbound), ('return', reversed(backward))):
            for truth, raw in points:
                rows.append(dict(direction=leg, raw_mm=sign*raw, truth_mm=sign*truth,
                                 t=.01*len(rows), seq=len(rows)+1))
        with (folder/'position_lut_samples.csv').open('w', encoding='utf8', newline='') as out:
            writer = csv.DictWriter(out, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        return dict(simulated=True, config=dict(start_mm=0., end_mm=sign*2.,
                    position_datum=TAG+1, position_zero_rad=.2))

    def test_repairable_end_on_either_leg_keeps_all_knots_and_all_original_frames(self):
        from prod_position_lut import check_outbound_nodes, recorded_prefix_uses_medians
        from prod_board_position import caption
        straight = [(i/10, i/10) for i in range(21)]
        # A bad median at the last ruler bin. If outbound, two Hall bins also need repair.
        noisy = straight[:-1] + [(1.96, 1.82), (1.98, 1.82), (2., 2.)]
        for sign in (-1, 1):
            for leg in ('outbound', 'return'):
                with self.subTest(sign=sign, leg=leg), tempfile.TemporaryDirectory() as name:
                    folder = Path(name)
                    meta = self._write_scan(folder, sign, noisy if leg == 'outbound' else straight,
                                            straight if leg == 'outbound' else noisy)
                    for size in ('大电机', '中电机', '小电机'):
                        cfg = meta['config']
                        cfg['motor_size'] = size
                        logged = []
                        repaired = check_outbound_nodes(folder, cfg, 30, simulated=True, log=logged.append)
                        self.assertEqual(repaired, [sign*18, sign*19] if leg == 'outbound' else [])
                        args = folder, meta, {}, dict(passive_current_limit_counts=30)
                        result = make_result(*args)
                        table = result['position_lut']
                        self.assertEqual(table['count'], 21)
                        self.assertNotIn('alignment_range', table)
                        self.assertEqual(table['fine_offset_um'], [0]*21)
                        self.assertEqual(result['group10_review']['initial_fold_bin'], 19)
                        self.assertIsNone(result['group10_review']['fold_bin'])
                        self.assertIn('保留全行程', logged[0])
                        self.assertIn(logged[0], caption(result))
                        self.assertEqual(result['series']['raw_mm'].count(sign*1.82), 2)
                        self.assertEqual(len(result['series']['direction']), 44)
                        self.assertFalse(recorded_prefix_uses_medians(result))
                    old = make_result(*args, legacy_prefix=True)
                    self.assertTrue(recorded_prefix_uses_medians(old))
                    self.assertEqual(old['position_lut']['count'], 20)
                    self.assertNotIn('group10_review', old)

    def test_only_residual_turn_limits_the_common_prefix(self):
        from prod_position_lut import check_outbound_nodes
        straight = [(i/10, i/10) for i in range(21)]
        noisy = straight[:16] + [(1.57, 1.49), (1.59, 1.49), (1.6, 1.51), (1.7, 1.52),
                                 (1.8, 1.53), (1.9, 1.44), (2., 1.35)]
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            meta = self._write_scan(folder, -1, straight, noisy)
            logged = []
            check_outbound_nodes(folder, meta['config'], 30, simulated=True, log=logged.append)
            result = make_result(folder, meta, {}, dict(passive_current_limit_counts=30))
            review = result['group10_review']
            self.assertEqual((review['initial_fold_bin'], review['fold_bin']), (15, 18))
            self.assertEqual(logged, [review['note']])
            self.assertEqual(result['position_lut']['count'], 19)
            self.assertEqual(result['position_lut']['alignment_range']['stroke_mm'], [0., -1.7])
            self.assertIn('仍有回折', result['fit'])

    def test_small_reversal_confirmed_by_last_two_centers_is_not_an_interior_retry(self):
        from prod_position_lut import check_outbound_nodes
        straight = [(i/10, i/10) for i in range(21)]
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            meta = self._write_scan(folder, 1, straight, straight[:-1]+[(2., 1.88)])
            self.assertEqual(check_outbound_nodes(folder, meta['config'], 30, simulated=True), [])
            result = make_result(folder, meta, {}, dict(passive_current_limit_counts=30))
            self.assertEqual(result['group10_review']['fold_bin'], 19)
            self.assertEqual(result['position_lut']['count'], 20)

    def test_return_center_interpolation_requires_one_continuous_capture(self):
        from prod_position_lut import _group10_fold_bin
        for sign in (-1, 1):
            # The final center lies between the first two return frames.
            readings = [(2.02, 2.02), (1.99, 1.99), (1.98, 1.8), (1.97, 1.8), (1.96, 1.8)]
            readings.extend((i/10, i/10) for i in range(19, -1, -1))
            pairs = [('return', sign*y, sign*x, i*.01, i+1) for i,(x,y) in enumerate(readings)]
            self.assertIsNone(_group10_fold_bin(pairs, sign))
            self.assertEqual(_group10_fold_bin(pairs, sign, {1}), 19)
            for t, seq in ((0., 0), (.02, -1)):
                broken = pairs.copy()
                broken[0] = (*pairs[0][:3], t, seq)
                self.assertEqual(_group10_fold_bin(broken, sign), 19)

    def test_bad_interior_on_return_is_not_a_reason_to_discard_the_tail(self):
        from prod_position_lut import check_outbound_nodes
        straight = [(i/10, i/10) for i in range(21)]
        noisy = straight.copy()
        noisy[7] = (.7, .5)
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            for tail in (straight[18:], [(1.8, 1.8), (1.9, 1.7), (2., 1.6)]):
                meta = self._write_scan(folder, 1, straight, noisy[:18]+tail)
                with self.assertRaisesRegex(PositionNodeError, '中心法复查后，回程'):
                    check_outbound_nodes(folder, meta['config'], 30, simulated=True)
                with self.assertRaisesRegex(PositionNodeError, '中心法复查后，回程'):
                    make_result(folder, meta, {}, dict(passive_current_limit_counts=30))

    def test_end_fold_does_not_trigger_a_node_retry_or_pollute_earlier_knots(self):
        from prod_position_lut import _outbound_knots, check_outbound_nodes, measured_pairs
        for sign in (-1, 1):
            for first_leg in ('outbound', 'return'):
                with self.subTest(sign=sign, first_leg=first_leg), tempfile.TemporaryDirectory() as name:
                    folder = Path(name)
                    meta = self.make_capture(folder, sign)
                    path = folder/'position_lut_samples.csv'
                    with path.open(encoding='utf8', newline='') as stream:
                        rows = list(csv.DictReader(stream))
                    for row in rows:
                        if row['direction'] != 'outbound':
                            continue
                        u = sign * float(row['truth_mm'])
                        if u <= 1.4:
                            x = u + .001 if u else 0.
                        elif first_leg == 'outbound':
                            # The folded tail re-enters the 0.8 and 0.7 mm bins.
                            x = .8 if u <= 1.8 else .7
                        else:
                            # The return leg folds first. The outbound fault is beyond its peak.
                            x = 1.5 if u <= 1.6 else 1.7 if u <= 1.7 else 1.6 if u <= 1.8 else u
                        row['raw_mm'] = sign * x
                    if first_leg == 'return':
                        rows = rows[401:] + rows[:401]
                    with path.open('w', encoding='utf8', newline='') as stream:
                        writer = csv.DictWriter(stream, fieldnames=rows[0])
                        writer.writeheader()
                        writer.writerows(rows)
                    cfg = meta['config']
                    pairs = measured_pairs(folder, cfg, 30, simulated=True)
                    outbound = [i for i, p in enumerate(pairs) if p[0] == 'outbound']
                    with self.assertRaises(PositionNodeError):
                        _outbound_knots(pairs, outbound, sign)
                    self.assertEqual(check_outbound_nodes(folder, cfg, 30, simulated=True), [])
                    result = make_result(folder, meta, {}, dict(passive_current_limit_counts=30))
                    table = result['position_lut']
                    self.assertTrue(result['quality_valid'])
                    self.assertEqual(table['alignment_range']['requested_stroke_mm'], [0., sign*2.])
                    self.assertLess(abs(table['alignment_range']['stroke_mm'][1]), 1.4)
                    self.assertEqual(table['outbound_counts'][7:9], [20, 20])
                    self.assertEqual(table['count'], 15)
                    self.assertEqual(result['outbound_points'], 401)
                    self.assertEqual(result['return_points'], 401)
                    self.assertEqual(max(map(abs, result['series']['position_mm'])), 2.)

    def test_fine_node_fold_rejects_both_whole_stroke_and_prefix_even_with_adc(self):
        from prod_position_lut import check_outbound_nodes, measured_pairs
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
                with self.assertRaisesRegex(PositionNodeError, '节点回折'):
                    check_outbound_nodes(folder, meta['config'], 30, simulated=True)
                with self.assertRaisesRegex(PositionNodeError, '节点回折') as failed:
                    make_result(folder, meta, {}, dict(passive_current_limit_counts=30))
                pairs = measured_pairs(folder, meta['config'], 30, simulated=True)
                with self.assertRaises(PositionNodeError) as prefix:
                    alignment_prefix_table(pairs, meta['config'], .1)
                self.assertEqual(str(prefix.exception), str(failed.exception))

    def test_fold_does_not_use_adc_to_fabricate_a_feedback_curve(self):
        from prod_board_position import presentation
        for sign in (1,-1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as name:
                folder=Path(name)
                config=dict(passive_current_limit_counts=30)
                first=make_result(folder,self.make_capture(folder,sign),{},config)
                second=make_result(folder,self.make_capture(folder,sign,return_offset=80),{},config)
                self.assertNotIn('host_adc_path',first)
                self.assertEqual(first['position_lut'],second['position_lut'])
                series,metrics,real=presentation(first)
                self.assertFalse(real)
                self.assertFalse(metrics)
                self.assertFalse(any(series['fit_mask']))
                self.assertEqual(max(map(abs,series['position_mm'])),2.)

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
                        self.assertEqual(max(map(abs,result['series']['position_mm'])),2.)
                        self.assertGreater(scope['return_points'], 0)
                        self.assertTrue(all(n > 0 for n in table['outbound_counts']))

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
                    table = result['position_lut']
                    self.assertLess(table['alignment_range']['stroke_mm'][1], 1.4)
                    self.assertNotIn('host_adc_path', result)

    def test_error_plot_excludes_predictions_but_keeps_raw_end(self):
        from matplotlib.figure import Figure
        from prod_report import _draw_hall_position_axes
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            data=make_result(folder,self.make_capture(folder,sign=-1),{},dict(passive_current_limit_counts=30))
            axes=Figure().subplots(2,1)
            _draw_hall_position_axes(axes,data,show_rmse=True)
            for axis in axes:
                self.assertLessEqual(axis.get_xlim()[0], -2.)
                self.assertIn('尚无板端复测',axis.get_title())
                self.assertNotIn('RMSE',axis.get_title())
                self.assertNotIn('修正后',axis.get_legend_handles_labels()[1])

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
