"""Response provenance, continuation and known-lag synthetic force regression."""
import copy
from contextlib import contextmanager
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_analysis import roundtrip_pairs
from prod_dynamic_capture import dynamic_targets
from prod_dynamic_resume import load_resume, DynamicResumeError, require_force_response_checkpoint
from prod_force_speed_comparison import collect_runs
from prod_report import save_json
from prod_workflow import RealMeasurements, force_result
import test_dynamic_resume as resume_fixture
import test_force_speed_comparison as comparison_fixture


class ResponseIdentityTests(unittest.TestCase):
    def test_alignment_metadata_without_any_force_pairs_cannot_start_next_task(self):
        from prod_sequence import HALL_COEFFICIENTS, result_ready
        result = dict(hall_fitted=True, firmware_coefficients=dict.fromkeys(HALL_COEFFICIENTS, 1.),
                      series=dict(direction=['outbound', 'return'], position_mm=[0., 1.],
                                  raw_mm=[0., 1.], corrected_mm=[0., 1.]),
                      hall_adc=dict(direction=['outbound', 'return'], position_mm=[0., 1.],
                                    sin_raw=[1000., 1001.], cos_raw=[2000., 2001.]),
                      force=dict(alignment=dict(status='unreliable')))
        okay, reason = result_ready('hall', result, APP)
        self.assertFalse(okay)
        self.assertIn('尚未生成有效曲线数据', reason)

    def test_failed_postcheck_cannot_be_laundered_by_restoring_filter_and_resuming(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            raw = folder/'原始数据'
            def capture(job, report):
                report['capture_started'] = True
                save_json(raw/'config.json', dict(config=dict(force_response=dict(version=1, filter=1, rate_raw=640))))
                return {'quality_valid': True}
            engine = NS(bench=NS(service=object()), _hall_capture=Mock(side_effect=capture))
            job = NS(folder=folder, resume=False, status=Mock(), log=Mock(), check=Mock())
            @contextmanager
            def changed_response(service, check, log, record):
                report = dict(status='active', filter_active=1, rate_raw=640)
                record(report)
                yield report
                report.update(status='failed', postcheck_status='failed', filter_after=25, rate_after_raw=640)
                record(report)
                raise RuntimeError('滤波改变')
            with patch('bench_force_response.capture_force_response', side_effect=changed_response) as context:
                with self.assertRaisesRegex(RuntimeError, '滤波改变'):
                    RealMeasurements._hall(engine, job)
                self.assertTrue((raw/'force_response_invalid.json').is_file())
                previous = (folder/'测力响应设置.json').read_bytes()
                job.resume = True
                with self.assertRaisesRegex(DynamicResumeError, '检查失败'):
                    RealMeasurements._hall(engine, job)
                self.assertEqual(context.call_count, 1)
                self.assertEqual((folder/'测力响应设置.json').read_bytes(), previous)
                with self.assertRaisesRegex(DynamicResumeError, '检查失败'):
                    load_resume(raw)

    def test_controlled_stop_with_verified_response_can_resume_but_crash_cannot(self):
        with tempfile.TemporaryDirectory() as directory:
            raw = Path(directory)
            save_json(raw/'config.json', dict(config=dict(force_response=dict(version=1, filter=25, rate_raw=640))))
            with self.assertRaisesRegex(DynamicResumeError, '缺少测后'):
                require_force_response_checkpoint(raw)
            proof = dict(status='failed', postcheck_status='verified', filter_active=25, filter_after=25,
                         rate_raw=640, rate_after_raw=640)
            save_json(raw/'force_response_check.json', proof)
            require_force_response_checkpoint(raw)
            save_json(raw/'force_response_check.json', dict(proof, filter_after=1))
            with self.assertRaisesRegex(DynamicResumeError, '缺少测后'):
                require_force_response_checkpoint(raw)
            proof.update(status='active', postcheck_status=None)
            save_json(raw/'force_response_check.json', proof)
            with self.assertRaisesRegex(DynamicResumeError, '缺少测后'):
                require_force_response_checkpoint(raw)

    def test_rejected_preflight_preserves_prior_response_proof(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            raw = folder/'原始数据'
            save_json(raw/'config.json', dict(config=dict(force_response=dict(version=1, filter=1, rate_raw=640))))
            proof = dict(status='failed', postcheck_status='verified', filter_active=1, filter_after=1,
                         rate_raw=640, rate_after_raw=640)
            save_json(raw/'force_response_check.json', proof)
            before = (raw/'force_response_check.json').read_bytes()
            engine = NS(bench=NS(service=object()),
                        _hall_capture=Mock(side_effect=DynamicResumeError('采样档位不符')))
            job = NS(folder=folder, resume=True, status=Mock(), log=Mock(), check=Mock())
            @contextmanager
            def changed_rate(service, check, log, record):
                report = dict(status='active', filter_active=1, rate_raw=1280)
                record(report)
                try:
                    yield report
                except Exception:
                    report.update(status='failed', postcheck_status='verified', filter_after=1, rate_after_raw=1280)
                    record(report)
                    raise
            with patch('bench_force_response.capture_force_response', side_effect=changed_rate):
                with self.assertRaisesRegex(DynamicResumeError, '采样档位不符'):
                    RealMeasurements._hall(engine, job)
            self.assertEqual((raw/'force_response_check.json').read_bytes(), before)
            require_force_response_checkpoint(raw)
            self.assertFalse((raw/'force_response_invalid.json').exists())

    def test_resume_requires_the_same_confirmed_filter_and_rate(self):
        fixture = resume_fixture.SimResumeTests()
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            fixture.interrupted(folder)
            raw = folder/'原始数据'
            path = raw/'config.json'
            document = json.loads(path.read_text(encoding='utf-8'))
            current = copy.deepcopy(document['config'])
            current['force_response'] = dict(version=1, filter=1, rate_raw=640)
            before = {p.name:p.read_bytes() for p in raw.glob('*.csv')}
            with self.assertRaisesRegex(DynamicResumeError, '测力滤波'):
                load_resume(raw, config=current)
            document['config']['force_response'] = copy.deepcopy(current['force_response'])
            save_json(path, document)
            self.assertEqual(load_resume(raw, config=current).completed, 7)
            for field, value in (('filter', 25), ('rate_raw', 1280)):
                changed = copy.deepcopy(current)
                changed['force_response'][field] = value
                with self.assertRaisesRegex(DynamicResumeError, '测力滤波'):
                    load_resume(raw, config=changed)
            # UI readiness can defer the hardware setting check to job preflight.
            current.pop('force_response')
            self.assertEqual(load_resume(raw, config=current).completed, 7)
            self.assertEqual(before, {p.name:p.read_bytes() for p in raw.glob('*.csv')})

    def test_old_unknown_filter_is_not_mixed_into_new_speed_comparison(self):
        fixture = comparison_fixture.ComparisonTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        fixture.capture(.5)
        fixture.capture(1.)
        folder, recipe, _, _ = fixture.capture(3.)
        response = dict(version=1, filter=1, rate_raw=640)
        path = folder/'原始数据/config.json'
        data = json.loads(path.read_text(encoding='utf-8'))
        data['config']['force_response'] = response
        save_json(path, data)
        runs = collect_runs(fixture.work.folder, recipe, True)
        self.assertEqual([run['actual_mm_s'] for run in runs], [3.])
        self.assertEqual(runs[0]['force_response'], response)
        folder, recipe, _, _ = fixture.capture(1.)
        path = folder/'原始数据/config.json'
        data = json.loads(path.read_text(encoding='utf-8'))
        data['config']['force_response'] = response
        save_json(path, data)
        self.assertEqual([r['actual_mm_s'] for r in collect_runs(fixture.work.folder, recipe, True)], [1.02, 3.])
        # Returning to an earlier response setup keeps its previous speeds.
        for speed, rate in ((2., 1280), (.5, 640)):
            folder, recipe, _, _ = fixture.capture(speed)
            path = folder/'原始数据/config.json'
            data = json.loads(path.read_text(encoding='utf-8'))
            data['config']['force_response'] = dict(version=1, filter=1, rate_raw=rate)
            save_json(path, data)
        self.assertEqual([r['actual_mm_s'] for r in collect_runs(fixture.work.folder, recipe, True)], [.48, 1.02, 3.])


class KnownLagModelTests(unittest.TestCase):
    def test_force_result_calculates_with_aligned_curves_by_default(self):
        for sign in (-1, 1):
            rows = []
            cfg = dict(start_mm=0., end_mm=sign*19., dynamic_start_endpoint='end')
            for index, (cycle, direction, target) in enumerate(dynamic_targets(cfg), 1):
                leg = 1 if direction == 'outbound' else -1
                position = target+sign*leg*.03
                force = 4*math.sin((position-sign*leg*.3)*math.pi/1.65)+leg*.8
                rows.append(dict(point_index=index, cycle=cycle, direction=direction,
                    target_stroke_mm=target, position_mm=position, force_N=force,
                    valid_pair=True, stationary=False, cruise=True, fresh_force=True,
                    force_samples=1, acquisition_mode='continuous_position_trigger', step_mm=.3, capture_segment=0))
            before = copy.deepcopy(rows)
            with patch('prod_force_alignment.auto_align_force', side_effect=AssertionError('raw view')):
                raw = force_result(rows, 63, .05, align=False)
            self.assertNotIn('alignment', raw)
            self.assertEqual(raw['pairs'], roundtrip_pairs(rows))
            result = force_result(rows, 63, .05)
            self.assertEqual(result['alignment']['status'], 'applied')
            self.assertAlmostEqual(result['alignment']['shift_mm'], -sign*.6, delta=.04)
            self.assertLess(abs(result['friction_mean_abs_N']-.8), .05)
            self.assertIn('自动水平对齐', result['summary'])
            self.assertEqual(result['raw_pairs'], roundtrip_pairs(rows))
            self.assertEqual(rows, before)

    def test_no_filter_lag_preserves_friction_at_all_measured_speeds_and_routes(self):
        # Synthetic 90 ms lag demonstrates the acquisition issue; this value is
        # NOT a device calibration or a compensation applied to historical data.
        for sign in (-1, 1):
            for route in ('zero', 'end'):
                for speed in (.48, 1.02, 3.):
                    with self.subTest(sign=sign, route=route, speed=speed):
                        cfg = dict(start_mm=0., end_mm=sign*19., dynamic_start_endpoint=route)
                        rms = []
                        for lag in (0., .09):
                            rows = []
                            for index, (cycle, direction, target) in enumerate(dynamic_targets(cfg), 1):
                                leg = 1 if direction == 'outbound' else -1
                                velocity = sign*leg*speed
                                position = target+velocity*.012
                                source_position = position-velocity*lag
                                force = 4*math.sin(source_position*math.pi/3)+leg*.8
                                rows.append(dict(point_index=index, cycle=cycle, direction=direction,
                                    target_stroke_mm=target, position_mm=position, force_N=force,
                                    valid_pair=True, stationary=False, cruise=True, fresh_force=True,
                                    force_samples=1, acquisition_mode='continuous_position_trigger',
                                    step_mm=.3, capture_segment=0))
                            pairs = [p for p in roundtrip_pairs(rows) if p['status']=='已配对']
                            self.assertGreater(len(pairs), 55)
                            rms.append(math.sqrt(sum((p['friction_force_N']-.8)**2 for p in pairs)/len(pairs)))
                        self.assertLess(rms[0], .03)
                        self.assertGreater(rms[1], max(.08, 3*rms[0]))


if __name__ == '__main__':
    unittest.main()
