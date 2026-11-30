"""Repeated interruptions and the production Continue button use round-trip checkpoints."""
import csv
import hashlib
import json
from pathlib import Path
from shutil import copytree
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_config import DEFAULTS
from prod_recipes import make_recipe
from prod_vector_compensation import read_vector_capture
from prod_vector_resume import ATTEMPTS, ORIGINAL
from prod_vector_scan import capture_vectors, vector_scan_config
import test_sequence_power_consent as ui_fixture


class CaptureResumeTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.raw = Path(temporary.name)/'自动往返原始数据'
        recipe = make_recipe(DEFAULTS, 'large', 3, 'SIM-RESUME', -19.)
        self.config = vector_scan_config(recipe, DEFAULTS['bench'])
        cooldown = patch('prod_vector_scan._wait_simulated_angle')
        cooldown.start()
        self.addCleanup(cooldown.stop)

    def capture(self, *, resume=False, fault=None, cancel_at=None, origin=(1234., -1), config=None):
        self.seen = []
        cancel = threading.Event()

        def point(row):
            pair = row['command_deg'], row['leg']
            if not self.seen or pair != self.seen[-1]:
                self.seen.append(pair)
            if pair == fault:
                raise RuntimeError('模拟中途采集失败')
            if pair == cancel_at:
                cancel.set()

        return capture_vectors(None, None, config or self.config, self.raw, cancel, simulate=True,
                               simulated_origin=origin, resume=resume, on_point=point)

    def test_failed_return_and_second_interruption_recover_without_repeating_committed_angles(self):
        with self.assertRaisesRegex(RuntimeError, '中途'):
            self.capture(fault=(90, 'reverse'))
        before = {name: hashlib.sha256((self.raw/name).read_bytes()).digest()
                  for name in ('config.json', 'points.csv', 'result.json')}
        self.assertEqual(json.loads((self.raw/'result.json').read_text())['complete_scans'], [1, 2, 3, 4])
        with self.assertRaises(InterruptedError):
            self.capture(resume=True, cancel_at=(225, 'forward'))
        self.assertEqual(self.seen[0], (90, 'forward'))
        self.assertEqual({angle for angle, leg in self.seen}, {90, 135, 180, 225})
        self.capture(resume=True)
        self.assertEqual(self.seen[0], (225, 'forward'))
        self.assertEqual({angle for angle, leg in self.seen}, {225, 270, 315})
        for name, digest in before.items():
            self.assertEqual(hashlib.sha256((self.raw/ATTEMPTS/ORIGINAL/name).read_bytes()).digest(), digest)
        rows, config, scans = read_vector_capture(self.raw.parent)
        self.assertEqual(scans, list(range(1, 17)))
        self.assertEqual(len({(row['scan_id'], row['point_index']) for row in rows}), len(rows))
        with (self.raw/ATTEMPTS/ORIGINAL/'points.csv').open(encoding='utf-8-sig', newline='') as old, \
             (self.raw/'points.csv').open(encoding='utf-8-sig', newline='') as new:
            self.assertEqual([r for r in csv.DictReader(old) if int(r['scan_id']) <= 4],
                             [r for r in csv.DictReader(new) if int(r['scan_id']) <= 4])
        for row in rows:
            i, direction = divmod(row['scan_id'] - 1, 2)
            self.assertEqual((row['command_deg'], row['leg']), (config['angles_deg'][i], ('forward', 'reverse')[direction]))
        files = {p: p.stat().st_mtime_ns for p in self.raw.rglob('*') if p.is_file()}
        self.capture(resume=True)
        self.assertEqual(self.seen, [])
        self.assertEqual(files, {p: p.stat().st_mtime_ns for p in self.raw.rglob('*') if p.is_file()})

    def test_resume_checks_the_frame_and_remeasures_only_a_sparse_angle_in_configured_order(self):
        config = dict(self.config, angles_deg=[45, 90, 315, 180, 135, 225, 270, 0],
                      speed_tolerance=.15, fit_error_deg=5.)
        self.capture(config=config)
        with self.assertRaisesRegex(ValueError, '零点'):
            self.capture(resume=True, config=config, origin=(999., -1))
        with self.assertRaisesRegex(ValueError, 'pwm'):
            self.capture(resume=True, config=dict(config, pwm=1000))
        self.assertFalse((self.raw/ATTEMPTS).exists())
        path = self.raw/'points.csv'
        with path.open(encoding='utf-8-sig', newline='') as f:
            rows = list(csv.DictReader(f))
        with path.open('w', encoding='utf-8-sig', newline='') as f:
            writer = csv.DictWriter(f, rows[0].keys())
            writer.writeheader()
            for row in rows:
                if row['scan_id'] == '6':
                    row['valid'] = False
                writer.writerow(row)
        _, scans, restored = self.capture(resume=True)
        self.assertEqual(self.seen, [(315, 'forward'), (315, 'reverse')])
        self.assertEqual(scans, set(range(1, 17)))
        self.assertEqual((restored['speed_tolerance'], restored['fit_error_deg']), (.15, 5.))

    def test_failed_stop_confirmation_reacquires_the_affected_angle(self):
        self.capture()
        path = self.raw/'result.json'
        result = json.loads(path.read_text(encoding='utf-8'))
        result.update(state='failed', active_angle_deg=90, stop_confirmed=False)
        path.write_text(json.dumps(result), encoding='utf-8')
        self.capture(resume=True)
        self.assertEqual(self.seen, [(90, 'forward'), (90, 'reverse')])


class ContinueButtonTests(unittest.TestCase):
    def test_failed_second_experiment_continues_from_its_failed_angle_through_final_report(self):
        self.exercise_button(reopen=False)

    def test_continue_after_reopening_recovers_the_same_angle_from_disk(self):
        self.exercise_button(reopen=True)

    def exercise_button(self, reopen):
        fixture = ui_fixture.SequencePowerConsentTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        app = fixture.app
        app.sequence_remeasure_buttons['hall'].invoke()
        fixture.finish()
        from prod_vector_scan import _simulate
        schedules = []

        def interrupt_once(config, folder, cancel, on_point, on_status, origin, indices):
            schedules.append([config['angles_deg'][i] for i in indices])

            def point(row):
                if len(schedules) == 1 and row['command_deg'] == 135 and row['leg'] == 'reverse':
                    raise RuntimeError('模拟 135° 回程失败')
                on_point(row)
            return _simulate(config, folder, cancel, point, on_status, origin, indices)

        with patch('prod_vector_scan._simulate', interrupt_once):
            app.sequence_remeasure_buttons['elec_alignment'].invoke()
            deadline = time.monotonic() + 30.
            while time.monotonic() < deadline and app.sequence.phase != 'error':
                if app.sequence.phase in ('waiting', 'retry'):
                    app._sequence_tick()
                app._poll_impl()
                fixture.cancel_timers()
                time.sleep(.005)
            failed = app.session.data['measurements']['elec_alignment']
            self.assertEqual((app.sequence.phase, failed['state']), ('error', 'failed'), app.sequence_status.get())
            self.assertIn('135°', failed['error'])
            fixture.errors.assert_called_once()
            fixture.errors.reset_mock()
            folder = app.session.folder/failed['folder']
            started = failed['started']
            if reopen:
                previous = app.session.folder
                fixture = ui_fixture.SequencePowerConsentTests()
                fixture.setUp()
                self.addCleanup(fixture.doCleanups)
                app = fixture.app
                restored = app.results_root/previous.name
                copytree(previous, restored)
                folder = restored/failed['folder']
            app.sequence_continue_buttons['elec_alignment'].invoke()
            fixture.finish()
        finished = app.session.data['measurements']['elec_alignment']
        self.assertEqual(schedules, [list(range(0, 360, 45)), [135, 180, 225, 270, 315]])
        self.assertEqual((finished['started'], finished['state'], finished['attempts']), (started, 'completed', 2))
        self.assertTrue(finished['result']['measurement_complete'])
        self.assertEqual(finished['result']['force_compensation']['state'], 'applied')
        self.assertEqual(read_vector_capture(folder)[2], list(range(1, 17)))
