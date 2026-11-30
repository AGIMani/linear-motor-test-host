"""Regression coverage for directional passive-force compensation on the ruler grid."""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_force_alignment import ALGORITHM, MODE
from prod_vector_compensation import analyze_compensated, load_force_baseline, read_vector_capture
from test_force_alignment import rows as shifted_rows, waveform
from test_vector_analysis import fixture


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False), encoding='utf-8')


def aligned_fixture(pairs):
    return dict(acquisition_mode=MODE, pairs=pairs,
                alignment=dict(algorithm=ALGORITHM, status='no_shift', reason='已在共同位置',
                               shift_mm=0., outbound_shift_mm=0., return_shift_mm=0.))


class VectorCompensationTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.hall = Path(temp.name)/'六参数数据'
        self.vector = Path(temp.name)/'电角度标定'
        self.hraw = self.hall/'原始数据'
        self.vraw = self.vector/'自动往返原始数据'
        self.vraw.mkdir(parents=True)
        self.hraw.mkdir(parents=True)
        self.recipe = dict(serial='KT-A', profile='large', motor_id=3)
        self.config, self.rows = fixture()
        self.config.update(start_mm=0., end_mm=13., speed_mm_s=1., actual_speed_mm_s=1.02)
        self.offset = {'offset_N': 2.25}
        setup = dict(recipe=self.recipe, force_zero=self.offset, simulated=False)
        for task in (self.hall, self.vector):
            save(task/'测试配置.json', setup)
        save(self.hraw/'result.json', {'state':'completed'})
        save(self.hraw/'config.json', dict(simulated=False, bus=dict(force_zero=self.offset), config=dict(
            start_mm=0., end_mm=13., speed_mm_s=1., actual_speed_mm_s=1.02, step_mm=.25,
            acquisition_mode='continuous_position_trigger', scale_reference_mm=15000., coordinate_sign=1)))
        save(self.vraw/'config.json', dict(config=self.config))
        self.completed = dict(state='completed', complete_scans=list(range(1,17)),
                              stop_confirmed=True, shutdown_confirmed=True)
        save(self.vraw/'result.json', self.completed)
        # Supply a measured common-position baseline containing a nonconstant even
        # and a nonconstant signed odd part. Raw vector forces use the same baseline.
        for r in self.rows:
            x = r['position_mm']
            s = 1 if r['leg']=='forward' else -1
            r['net_force_N'] += 3*x - s*.45*x
        with (self.vraw/'points.csv').open('w', encoding='utf-8-sig', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0]))
            w.writeheader()
            w.writerows(self.rows)
        self.pairs = [dict(target_stroke_mm=x/4, cogging_force_N=8.+3*x/4,
                           friction_force_N=.8-.45*x/4, status='已配对') for x in range(1,52)]
        self.result = dict(force=aligned_fixture(self.pairs))
        save(self.hall/'结果.json', self.result)

    def baseline(self, **changes):
        return load_force_baseline(self.hall, self.recipe, dict(self.config, **changes),
                                   simulated=False, force_zero=self.offset, hall_result=self.result)

    def test_raw_replay_reselects_eight_peaks_with_directional_compensation(self):
        result, corrected = analyze_compensated(self.vector, self.hall)
        info = result['force_compensation']
        self.assertEqual((info['state'], info['baseline_points'], info['valid_samples']),
                         ('applied', 51, len(corrected)))
        self.assertLess(len(corrected), len(self.rows))
        self.assertTrue(result['measurement_complete'], result['error'])
        for r in corrected:
            x, force = r['position_mm'], r['original_force_N']
            self.assertTrue(.25 <= x <= 12.75)
            direction = 1 if r['leg']=='forward' else -1
            self.assertAlmostEqual(r['net_force_N'], force - (8.+3*x) - direction*(.8-.45*x))
        for point in result['thrust_points']:
            self.assertAlmostEqual(point['kt_N_per_A'], 6.5, delta=.002)
            self.assertLess(point['opposite_force_N'], 0.)
        original, _, _ = read_vector_capture(self.vector)
        self.assertEqual(original[0]['net_force_N'], self.rows[0]['net_force_N'])

    def test_half_shift_replays_actual_measurements_instead_of_old_pairs(self):
        rows = shifted_rows(.6)
        with (self.hraw/'force_points.csv').open('w', encoding='utf-8', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        raw_config = json.loads((self.hraw/'config.json').read_text(encoding='utf-8'))
        raw_config['config']['step_mm'] = .3
        save(self.hraw/'config.json', raw_config)
        baseline = self.baseline()
        alignment = baseline.metadata['alignment']
        self.assertEqual(alignment['status'], 'applied')
        self.assertAlmostEqual(alignment['outbound_shift_mm'], .3, delta=.003)
        self.assertAlmostEqual(alignment['return_shift_mm'], -.3, delta=.003)
        cog, friction = baseline.at(4.5)
        self.assertAlmostEqual(cog, waveform(4.5), delta=.02)
        self.assertAlmostEqual(friction, 2., delta=.02)
        result, corrected = analyze_compensated(self.vector, self.hall)
        self.assertEqual(result['force_compensation']['alignment'], alignment)
        for leg, sign in (('forward', 1), ('reverse', -1)):
            sample = next(row for row in corrected if row['leg'] == leg)
            cog, friction = baseline.at(sample['position_mm'])
            self.assertAlmostEqual(sample['net_force_N'], sample['original_force_N']-cog-sign*friction)


    @staticmethod
    def write_rows(path, rows):
        with path.open('w', encoding='utf-8-sig', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def native_force_capture(self):
        config_file = self.hraw/'config.json'
        config = json.loads(config_file.read_text('utf-8'))
        config['config'].update(end_mm=19., step_mm=.3, pair_gap_s=.1)
        save(config_file, config)
        rows = shifted_rows(0)
        scale = []
        for row in rows:
            x = row['position_mm']
            outbound = row['direction'] == 'outbound'
            if not outbound:
                row['force_N'] = 2*math.sin(1.13*x+.5)-4.
            t = row['point_index']*.3
            row.update(force_mono_s=t, cruise=True, fresh_force=True)
            for dt in (-.005, .005):
                scale.append(dict(t=t+dt, seq=len(scale)+1, value=x+(dt if outbound else -dt),
                                  accepted=True, reference_mm=15000., coordinate_sign=1))
        self.write_rows(self.hraw/'force_points.csv', rows)
        self.write_rows(self.hraw/'raw_scale.csv', scale)
        save(self.hraw/'segments.json', [
            dict(direction=direction, start_mono_s=rows[first]['force_mono_s']-.01,
                 end_mono_s=rows[last]['force_mono_s']+.01)
            for direction, first, last in [('outbound', 0, 62), ('return', 63, 125)]])
        return rows, scale

    def test_independent_directional_baselines_recover_angle_and_kt(self):
        rows, _ = self.native_force_capture()
        baseline = self.baseline()
        self.assertEqual(baseline.metadata['baseline_mode'], 'directional_ruler')
        self.assertEqual(baseline.metadata['alignment']['status'], 'unreliable')
        self.assertEqual(baseline.metadata['alignment']['shift_mm'], 0.)
        for row in rows:
            cog, fric = baseline.at(row['target_stroke_mm'])
            correction = cog+fric if row['direction'] == 'outbound' else cog-fric
            self.assertAlmostEqual(correction, row['force_N'])
        _, vector = fixture()
        for row in vector:
            terms = baseline.at(row['position_mm'])
            if terms is not None:
                cog, fric = terms
                sign = 1 if row['leg'] == 'forward' else -1
                row['net_force_N'] += cog + sign*fric - (8. + sign*.8)
        self.write_rows(self.vraw/'points.csv', vector)
        result, corrected = analyze_compensated(self.vector, self.hall)
        self.assertTrue(result['measurement_complete'], result['error'])
        self.assertTrue(result['fit']['valid'], result['error'])
        self.assertAlmostEqual(result['fit']['slope_zeroed_deg_per_mm'], 45., delta=.02)
        self.assertEqual(len(result['thrust_points']), 8)
        for point in result['thrust_points']:
            self.assertAlmostEqual(point['kt_N_per_A'], 6.5, delta=.003)
        self.assertTrue(corrected)

    def test_native_positions_require_matching_scale_evidence_and_preserve_gaps(self):
        rows, scale = self.native_force_capture()
        rows[3]['fresh_force'] = False
        rows[8]['position_mm'] += .02  # Wrong saved coordinate at an otherwise fresh timestamp.
        self.write_rows(self.hraw/'force_points.csv', rows)
        b = self.baseline()
        for x in (1.05, 1.2, 1.35, 2.55, 2.7, 2.85, 0., 20.):
            self.assertIsNone(b.at(x), x)
        self.assertIsNotNone(b.at(3.6))
        for p in scale:
            p['reference_mm'] += 1.
        self.write_rows(self.hraw/'raw_scale.csv', scale)
        with self.assertRaisesRegex(ValueError,'覆盖不足'):
            self.baseline()
        (self.hraw/'raw_scale.csv').unlink()
        with self.assertRaisesRegex(ValueError,'时标复核未通过'):
            self.baseline()

    def test_native_baseline_does_not_bridge_two_verified_capture_segments(self):
        rows, scale = self.native_force_capture()
        archive = self.hraw/'previous_capture/segment_1'
        archive.mkdir(parents=True)
        raw = json.loads((self.hraw/'config.json').read_text('utf-8'))
        save(archive/'config.json', dict(raw, capture_segment=1))
        (archive/'segments.json').write_bytes((self.hraw/'segments.json').read_bytes())
        self.write_rows(archive/'raw_scale.csv', scale)
        for row in rows:
            if row['target_stroke_mm'] >= 9.6:
                row['capture_segment'] = 1
        self.write_rows(self.hraw/'force_points.csv', rows)
        baseline = self.baseline()
        self.assertIsNotNone(baseline.at(9.3))
        self.assertIsNotNone(baseline.at(9.6))
        self.assertIsNone(baseline.at(9.45))
        raw['config']['scale_reference_mm'] += 1.
        save(archive/'config.json', dict(raw, capture_segment=1))
        with self.assertRaisesRegex(ValueError, '采样段零点'):
            self.baseline()

    def test_pending_capture_reprocesses_after_trace_repair(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from prod_vector_analysis import SCHEMA, analyze_vector_scan
        from prod_vector_reprocess import CORRECTED_CSV, pending_vector_result, refresh_vector_compensation

        self.native_force_capture()
        base = analyze_vector_scan(self.rows, self.config, self.completed['complete_scans'])
        record = dict(state='completed', folder=self.vector.name, recipe=self.recipe,
                      result=pending_vector_result(dict(base, calibration_schema=SCHEMA)))
        records = dict(elec_alignment=record,
                       hall=dict(state='completed', folder=self.hall.name, result=self.result))
        session = SimpleNamespace(folder=self.hall.parent, data=dict(measurements=records, recipe=self.recipe))
        path = self.hraw/'raw_scale.csv'
        trace = path.read_bytes()
        path.unlink()
        first = refresh_vector_compensation(session)
        self.assertEqual(first['force_compensation']['state'], 'pending')
        self.assertEqual(first['thrust_points'], [])
        path.write_bytes(trace)
        second = refresh_vector_compensation(session)
        self.assertEqual(second['force_compensation']['state'], 'applied')
        self.assertIn('读力时刻', second['summary'])
        self.assertTrue((self.vector/CORRECTED_CSV).is_file())
        with patch('prod_vector_reprocess._publish', side_effect=AssertionError('unexpected cache miss')):
            self.assertIs(refresh_vector_compensation(session), second)
        save(self.hraw/'segments.json', [])
        last = refresh_vector_compensation(session)
        self.assertEqual(last['force_compensation']['state'], 'pending')
        self.assertEqual(last['thrust_points'], [])
        self.assertFalse((self.vector/CORRECTED_CSV).exists())

    def test_ruler_input_changes_invalidate_only_compensation_that_depends_on_it(self):
        from prod_vector_reprocess import _source_key
        self.native_force_capture()
        record = dict(result=self.result)
        ruler = _source_key(self.vector, self.hall, record, include_ruler=True)
        ordinary = _source_key(self.vector, self.hall, record)
        save(self.hraw/'segments.json', [])
        self.assertNotEqual(_source_key(self.vector, self.hall, record, include_ruler=True), ruler)
        self.assertEqual(_source_key(self.vector, self.hall, record), ordinary)

    def test_unverified_original_pairs_are_reference_only(self):
        self.result['force'].pop('alignment')
        with self.assertRaisesRegex(ValueError, '位置对齐'):
            self.baseline()
        self.result['force']['alignment'] = dict(algorithm=ALGORITHM, status='unreliable', reason='相关性不足')
        with self.assertRaisesRegex(ValueError, '相关性不足'):
            self.baseline()

    def test_no_extrapolation_or_interpolation_through_missing_baseline_cell(self):
        self.pairs[2]['status'] = '样本不足'
        del self.pairs[8]
        curve = self.baseline()
        for x in (0., .70, .75, .80, 2.25, 2.3, 13.):
            self.assertIsNone(curve.at(x))
        self.assertEqual(curve.at(1.)[0], 11.)
        self.assertAlmostEqual(curve.at(1.)[1], .35)
        self.assertAlmostEqual(curve.at(1.1)[1], .8 - .45*1.1)

    def test_guard_against_cross_workpiece_and_wrong_measurement_reference(self):
        for kwargs in [dict(scale_coordinate_sign=-1), dict(scale_zero_absolute_mm=15000.1),
                       dict(speed_mm_s=.5), dict(actual_speed_mm_s=3.), dict(end_mm=-13)]:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                self.baseline(**kwargs)
        with self.assertRaisesRegex(ValueError,'零偏'):
            load_force_baseline(self.hall, self.recipe, self.config, simulated=False,
                                force_zero={'offset_N': 3.})
        with self.assertRaisesRegex(ValueError,'工件'):
            load_force_baseline(self.hall, dict(self.recipe,serial='other'), self.config,
                                simulated=False, force_zero=self.offset)

    def test_rejects_incomplete_scan_or_unconfirmed_shutdown(self):
        for field, value in [('shutdown_confirmed',False), ('stop_confirmed',False),
                             ('complete_scans',list(range(1,16)))]:
            save(self.vraw/'result.json', dict(self.completed, **{field:value}))
            with self.subTest(field=field), self.assertRaisesRegex(ValueError,'确认'):
                analyze_compensated(self.vector, self.hall)

    def test_baseline_gap_at_one_crest_and_24pct_period_offset_still_succeeds(self):
        cfg = dict(self.config, nominal_period_mm=10.5)
        save(self.vraw/'config.json', dict(config=cfg))
        intact, _ = analyze_compensated(self.vector, self.hall)
        self.assertTrue(intact['fit']['valid'], intact['fit'].get('reason'))
        self.assertAlmostEqual(intact['fit']['electrical_period_mm'], 8., delta=.02)
        target_pos = intact['thrust_points'][0]['position_mm']
        for pair in self.pairs:
            if abs(pair['target_stroke_mm'] - target_pos) <= .3:
                pair['status'] = '样本不足'
        save(self.hall/'结果.json', dict(force=aligned_fixture(self.pairs)))
        result, _ = analyze_compensated(self.vector, self.hall)
        self.assertEqual(result['force_compensation']['state'], 'applied')
        self.assertTrue(result['fit']['valid'], result['fit'].get('reason'))
        self.assertTrue(result['thrust_fit']['valid'], result['thrust_fit'].get('reason'))
        self.assertTrue(result['measurement_complete'])
        self.assertGreaterEqual(len(result['thrust_points']), 7)
        for p in result['thrust_points']:
            self.assertAlmostEqual(p['kt_N_per_A'], 6.5, delta=.01)


if __name__ == '__main__':
    unittest.main()
