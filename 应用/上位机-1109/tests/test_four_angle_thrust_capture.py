"""Four-angle thrust plans share a fixed order across capture, analysis and resume."""
import csv
import json
from types import SimpleNamespace
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_config import DEFAULTS
from prod_thrust_scan import analyze_thrust_scan, angle_decisions
from prod_vector_resume import ATTEMPTS, RAW, resume_vector_capture
from prod_vector_scan import THRUST_ANGLES, capture_vectors, vector_scan_config


class ThrustCaptureTests(unittest.TestCase):
    def config(self, end=-19., task='thrust_scan'):
        recipe = dict(profile='large', motor_id=3, start_mm=0., end_mm=end, nominal_pitch_mm=13.)
        return vector_scan_config(recipe, DEFAULTS['bench'], task=task)

    def test_disjoint_profile_window_is_rejected_before_motion(self):
        with self.assertRaisesRegex(ValueError, '0 至 19 mm.*-14 至 -1 mm'):
            self.config(19.)
        self.assertEqual(self.config()['speed_mm_s'], 3.)
        self.assertEqual(self.config()['cooldown_s'], 0.)
        legacy = self.config(19., task='elec_alignment')
        self.assertEqual(legacy['speed_mm_s'], 1.)
        self.assertEqual(legacy['angles_deg'], list(range(0, 360, 45)))

    def test_completed_angles_are_preserved_and_partial_angle_is_restarted(self):
        cfg = self.config()
        cancel = Event()
        origin = (1500., -1)
        def stop_on_30(row):
            if row['command_deg'] == 30:
                cancel.set()
        with TemporaryDirectory() as temp, patch('prod_vector_scan._wait_simulated_angle') as wait:
            folder = Path(temp)
            with self.assertRaises(InterruptedError):
                capture_vectors(None, None, cfg, folder/RAW, cancel, simulate=True,
                                simulated_origin=origin, on_point=stop_on_30)
            checkpoint = json.loads((folder/RAW/'角度断点.json').read_text(encoding='utf-8'))
            self.assertEqual(checkpoint['completed_angles'], [0])
            cancel.clear()
            def capture_remainder(parameters, destination):
                self.assertEqual(parameters['speed_mm_s'], 3.)
                self.assertEqual(parameters['resume_angles'], [30, 60, 90])
                return capture_vectors(None, None, parameters, destination, cancel,
                                       simulate=True, simulated_origin=origin)
            rows, scans, saved = resume_vector_capture(folder, cfg, origin, True, capture_remainder,
                                                      lambda *_: None)
            self.assertEqual(sorted(scans), list(range(1, 9)))
            self.assertEqual({row['command_deg'] for row in rows}, set(THRUST_ANGLES))
            result, pairs = analyze_thrust_scan(rows, saved, scans)
            self.assertEqual([row['command_deg'] for row in angle_decisions(result)], list(THRUST_ANGLES))
            self.assertTrue(result['measurement_complete'], result.get('error'))
            peak = result['selected_peak']
            self.assertAlmostEqual(peak['kt_N_per_A'], peak['mean_force_N']/peak['mean_current_A'])
            self.assertEqual({p['command_deg'] for p in pairs}, set(THRUST_ANGLES))
            wait.assert_not_called()

    def test_pre_upgrade_angles_continue_at_their_original_speed(self):
        cfg = self.config()
        origin = (1500., -1)
        with TemporaryDirectory() as temp, patch('prod_vector_scan._wait_simulated_angle'):
            folder = Path(temp)
            capture_vectors(None, None, dict(cfg, speed_mm_s=1., resume_angles=[0]), folder/RAW,
                            Event(), simulate=True, simulated_origin=origin)
            config_file = folder/RAW/'config.json'
            previous = json.loads(config_file.read_text(encoding='utf8'))
            previous['config']['cooldown_s'] = 5.
            config_file.write_text(json.dumps(previous), encoding='utf8')

            def capture_remaining(parameters, destination):
                self.assertEqual(parameters['speed_mm_s'], 1.)
                self.assertEqual(parameters['resume_angles'], [30, 60, 90])
                return capture_vectors(None, None, parameters, destination, Event(), simulate=True,
                                       simulated_origin=origin)
            _, scans, saved = resume_vector_capture(folder, cfg, origin, True, capture_remaining, lambda *_: None)
            self.assertEqual(sorted(scans), list(range(1, 9)))
            self.assertEqual(saved['speed_mm_s'], 1.)
            self.assertEqual(saved['cooldown_s'], 0.)

    def run_automatic_retest(self, folder, mode, *, speed=3.):
        from prod_workflow import TestJob
        cfg = dict(self.config(), speed_mm_s=speed)
        recipe = dict(serial='自动补测', profile='large', motor_id=3, start_mm=0., end_mm=-19., nominal_pitch_mm=13.)
        engine = SimpleNamespace(simulated=True, origin_context=(1500., -1), force_zero_metadata=lambda: {'offset_N': 0.})
        calls = []

        def capture(bench, can, params, dest, cancel, **kwargs):
            angles = list(params.get('retest_angles', ()))
            calls.append(angles)
            self.assertEqual(params['speed_mm_s'], speed)
            if angles and mode == 'stop':
                cancel.set()
            rows, scans, saved = capture_vectors(bench, can, params, dest, cancel, **kwargs)
            if mode != 'clean' and (not angles or mode == 'persistent'):
                rows = [r for r in rows if not (r['command_deg'] == 30 and r['leg'] == 'forward'
                        and -8.0 < r['position_mm'] < -7.0)]
                current = next(r for r in rows if r['command_deg'] == 60 and abs(r['position_mm'] + 7.) < .05)
                current.update(current_A=None, pwm_valid_pair=False)
                with (dest/'points.csv').open('w', newline='', encoding='utf-8-sig') as out:
                    writer = csv.DictWriter(out, fieldnames=rows[0].keys())
                    writer.writeheader()
                    writer.writerows(rows)
            return rows, scans, saved

        job = TestJob(engine, 'thrust_scan', recipe, folder, lambda *args: None, vector_config=cfg)
        with patch('prod_vector_scan.capture_vectors', side_effect=capture), patch('prod_vector_scan._wait_simulated_angle'):
            job.run()
        self.assertTrue((folder/RAW/'points.csv').is_file())
        self.assertGreaterEqual(job.measurement_finished, job.measurement_started)
        return job, calls

    def test_finished_capture_with_two_different_gaps_automatically_repairs_only_their_angles(self):
        with TemporaryDirectory() as temp:
            job, calls = self.run_automatic_retest(Path(temp), 'repair')
            self.assertEqual(job.state, 'completed', job.error)
            self.assertEqual(calls, [[], [30, 60]])
            self.assertEqual(job.result['force_retest_angles'], [])
            self.assertEqual(job.result['current_retest']['pending'], 0)
            self.assertTrue(job.result['measurement_complete'])

    def test_existing_one_mm_per_second_measurement_repairs_at_its_recorded_speed(self):
        from prod_workflow import TestJob

        with TemporaryDirectory() as tmp, patch('prod_vector_scan._wait_simulated_angle'):
            folder = Path(tmp)
            first, _ = self.run_automatic_retest(folder, 'persistent', speed=1.)
            self.assertEqual(first.state, 'failed')
            speeds = []
            def repair(bench, can, parameters, *args, **kwargs):
                speeds.append(parameters['speed_mm_s'])
                return capture_vectors(bench, can, parameters, *args, **kwargs)
            job = TestJob(first.engine, 'thrust_scan', first.recipe, folder, lambda *_: None,
                          vector_config=self.config(), current_only=True)
            with patch('prod_vector_scan.capture_vectors', side_effect=repair):
                job.run()
            self.assertEqual(job.state, 'completed', job.error)
            self.assertEqual(speeds, [1.])
            self.assertEqual(job.result['scan_config']['speed_mm_s'], 1.)

    def test_clean_capture_skips_supplement_and_persistent_gaps_or_stop_are_not_completed(self):
        for mode, state, expected in [('clean', 'completed', [[]]), ('persistent', 'failed', [[], [30, 60]]),
                                      ('stop', 'stopped', [[], [30, 60]])]:
            with self.subTest(mode=mode), TemporaryDirectory() as temp:
                folder = Path(temp)
                job, calls = self.run_automatic_retest(folder, mode)
                self.assertEqual(calls, expected)
                self.assertEqual(job.state, state, job.error)
                if mode == 'persistent':
                    self.assertFalse(job.result['measurement_complete'])
                    self.assertIn('30°', job.error)
                if mode == 'stop':
                    self.assertFalse(json.loads((folder/'结果.json').read_text(encoding='utf-8'))['measurement_complete'])

    def test_other_angle_plan_is_not_resumed_even_before_first_checkpoint(self):
        cfg = self.config()
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            raw = folder/RAW
            raw.mkdir()
            metadata = raw/'config.json'
            old = json.dumps(dict(config=dict(cfg, angles_deg=list(range(0, 91, 10)))))
            metadata.write_text(old, encoding='utf-8')
            with self.assertRaisesRegex(ValueError, '历史角度计划'):
                resume_vector_capture(folder, cfg, (1500., -1), True, self.fail, self.fail)
            self.assertEqual(metadata.read_text(encoding='utf-8'), old)
            self.assertFalse((folder/ATTEMPTS).exists())
