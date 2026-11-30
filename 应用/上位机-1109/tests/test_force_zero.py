"""Offline force-zero regression: synthetic samples only, no device I/O."""
import copy
import csv
from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_rs485 import BenchService, Endpoint, Reading, force_newtons
from bench_stepper import MotionBench, StepperReading
from bench_force_static import ForceStatic
from bench_rated_thrust import RatedThrust
from prod_combined import force_point
from prod_config import DEFAULTS
from prod_devices import BenchLink
from prod_recipes import make_recipe
from prod_workflow import (ForceZeroMismatch, SimMeasurements, TestJob,
                           force_result, validate_force_zero_resume)


def reading(role, value, seq=1, at=None, **changes):
    at = time.monotonic() if at is None else at
    sample = Reading(role, seq, at, at, at-.001, at+.001, value, value,
                     'N' if role == 'force' else 'mm', 'original-reply', 'read-only-request',
                     unit_code=1 if role == 'force' else None)
    return replace(sample, **changes)


def motor(seq=1, at=None, **changes):
    at = time.monotonic() if at is None else at
    return replace(StepperReading('stepper', seq, at, at, at-.001, at+.001,
                                 0, 2, 0, 0, 0., 'motor-reply', 'motor-request'), **changes)


def bench(value=10.):
    service = MotionBench([Endpoint(**d) for d in DEFAULTS['bench']['devices']])
    service.running = True  # No start(), ports or polling threads.
    publish(service, motor())
    publish(service, reading('scale', 0.))
    publish(service, reading('force', value))
    return service


def publish(service, sample):
    with service.lock:
        service._publish_reading(sample)


def window(service, value):
    forces = [service._zeroed_force(reading('force', value, i+2, t))
              for i, t in enumerate((10.3, 10.7))]
    scales = [reading('scale', 0., i+1, t, reference_mm=0.)
              for i, t in enumerate((10.1, 10.5, 10.9))]
    motors = [motor(i+1, t) for i, t in enumerate((10.1, 10.5, 10.9))]
    return dict(force=forces, scale=scales, stepper=motors)


class SensorZeroTests(unittest.TestCase):
    def test_snapshot_history_and_raw_reply_share_one_offset(self):
        service = bench(10.)
        original = service.snapshot()[0]['force']
        self.assertEqual(original.value, 10.)
        metadata = service.zero_force()
        self.assertEqual(metadata['offset_N'], 10.)
        self.assertEqual(service.snapshot()[0]['force'].value, 0.)
        publish(service, reading('force', 13., 2))
        sample = service.snapshot()[0]['force']
        self.assertEqual(sample.value, 3.)
        self.assertEqual(sample.force_unzeroed_N, 13.)
        self.assertEqual(sample.force_zero_offset_N, 10.)
        self.assertEqual((sample.raw, sample.raw_hex), (13., 'original-reply'))
        self.assertEqual(service.readings_since('force', 1), [sample])
        self.assertEqual(service.raw_readings_since('force', 1), [sample])
        self.assertEqual(service.metadata()['force_zero'], metadata)
        link = BenchLink(DEFAULTS)
        link.service = service
        self.assertEqual(link.snapshot()['force'].value, 3.)
        self.assertEqual(link.zero_force()['offset_N'], 13.)

    def test_repeat_zero_and_negative_force_do_not_accumulate_offsets(self):
        service = bench(-8.)
        service.zero_force()
        self.assertEqual(service.zero_force()['offset_N'], -8.)
        publish(service, reading('force', -5., 2))
        self.assertEqual(service.snapshot()[0]['force'].value, 3.)
        self.assertEqual(service.zero_force()['offset_N'], -5.)
        self.assertEqual([s.value for s in service.readings_since('force', None)], [0.])
        publish(service, reading('force', -7., 3))
        self.assertEqual(service.snapshot()[0]['force'].value, -2.)

    def test_offset_is_in_newtons_across_transmitter_units(self):
        for raw, unit in ((1., 0), (1000., 2), (.01, 3), (.001, 4)):
            with self.subTest(unit=unit):
                value = force_newtons(raw, unit)
                service = bench(value)
                service.zero_force()
                publish(service, reading('force', value+2., 2, raw=raw,
                                         unit_code=unit, unit='sensor-unit'))
                self.assertAlmostEqual(service.snapshot()[0]['force'].value, 2.)
                self.assertEqual(service.snapshot()[0]['force'].raw, raw)

    def test_bad_or_busy_samples_leave_previous_zero_unchanged(self):
        mutations = [
            lambda s: setattr(s, 'running', False),
            lambda s: setattr(s, 'stop_unconfirmed', True),
            lambda s: setattr(s, 'motion_active', True),
            lambda s: s.motion_inhibit.clear(),
            lambda s: s.errors.update(force='CRC error'),
            lambda s: s.errors.update(stepper='timeout'),
            lambda s: s.samples.pop('force'),
            lambda s: s.samples.update(force=replace(s.samples['force'], t=time.monotonic()-2)),
            lambda s: s.samples.update(stepper=replace(s.samples['stepper'], t=time.monotonic()-2)),
            lambda s: s.samples.update(force=replace(s.samples['force'], value=math.nan)),
            lambda s: s.samples.update(force=replace(s.samples['force'], force_unzeroed_N=math.inf)),
            lambda s: s.samples.update(stepper=replace(s.samples['stepper'], state=3)),
            lambda s: s.samples.update(stepper=replace(s.samples['stepper'], alarm=1)),
            lambda s: s.samples.update(stepper=replace(s.samples['stepper'], speed_rps=math.nan)),
            lambda s: s.samples.update(stepper=replace(s.samples['stepper'], speed_rps=.1)),
        ]
        for index, mutate in enumerate(mutations):
            with self.subTest(case=index):
                service = bench()
                before = service.zero_force()
                history = service.readings_since('force', None)
                mutate(service)
                with self.assertRaises(RuntimeError):service.zero_force()
                self.assertEqual(service.force_zero_metadata(), before)
                self.assertEqual(service.readings_since('force', None), history)

    def test_force_zero_does_not_change_position_reference_or_hide_overload(self):
        service = bench(20.)
        service.set_position_reference(12.)
        service.zero_force()
        self.assertEqual(service.position_reference_mm, 12.)
        service.set_position_reference(15.)
        self.assertEqual(service.force_zero_offset_N, 20.)
        service.guard = (NS(check_position=Mock()), 15., 1.)
        with self.assertRaisesRegex(RuntimeError, '受力超过'):service._guard_check()

    def test_new_connection_resets_force_zero_without_device_writes(self):
        service = bench()
        service.zero_force()
        service.running = False
        with patch.object(BenchService, 'start') as start:
            service.start()
        start.assert_called_once()
        self.assertEqual(service.force_zero_offset_N, 0.)
        self.assertIsNone(service.force_zeroed_at)
        self.assertEqual(service.command_log, [])


class MeasurementZeroTests(unittest.TestCase):
    def test_static_csv_and_cogging_friction_use_zeroed_forces(self):
        service = bench(10.)
        service.zero_force()
        with tempfile.TemporaryDirectory() as directory:
            run = object.__new__(ForceStatic)
            run.config = dict(start_mm=0., end_mm=1.)
            run.rows, run.files, run.writers = [], {}, {}
            run.folder = Path(directory)
            run._commit_point = Mock()
            run.on_row = run.log = Mock()
            try:
                for direction, value in (('outbound', 13.), ('return', 9.)):
                    run._save_point(1, direction, 0, 0., 0, 0, (10., 11., window(service, value)))
                result = force_result(run.rows, expected=1)
                self.assertEqual(result['pairs'][0]['cogging_force_N'], 1.)
                self.assertEqual(result['pairs'][0]['friction_force_N'], 2.)
                with (run.folder/'force_points.csv').open(encoding='utf-8-sig', newline='') as f:
                    saved = list(csv.DictReader(f))
                self.assertEqual([float(r['force_N']) for r in saved], [3., -1.])
                self.assertEqual([float(r['force_raw']) for r in saved], [13., 9.])
                sample = window(service, 13.)['force'][0]
                run._row('raw_force', asdict(sample))
                with (run.folder/'raw_force.csv').open(encoding='utf-8-sig', newline='') as f:
                    raw = next(csv.DictReader(f))
                self.assertEqual(float(raw['value']), 3.)
                self.assertEqual(float(raw['force_unzeroed_N']), 13.)
                self.assertEqual(float(raw['force_zero_offset_N']), 10.)
            finally:
                for f in run.files.values():f.close()

    def test_combined_hall_force_window_uses_zeroed_values(self):
        service = bench(10.)
        service.zero_force()
        config = dict(pair_gap_s=1., scale_reference_mm=0., coordinate_sign=1,
                      arrival_mm=.03, step_stability_mm=.02)
        halls = [NS(t=t, host_s=t) for t in (10.1, 10.3, 10.5, 10.7, 10.9)]
        rows = []
        for direction, value in (('outbound', 13.), ('return', 9.)):
            data = window(service, value)
            point = dict(point_index=len(rows)+1, cycle=1, direction=direction,
                         target_mm=0., start_mono_s=10., end_mono_s=11.)
            row = force_point(point, data['force'], data['scale'], data['stepper'], halls, config)
            self.assertTrue(row['valid_pair'], row['error_reason'])
            rows.append(row)
        self.assertEqual([r['force_N'] for r in rows], [3., -1.])
        result = force_result(rows, expected=1)
        self.assertEqual(result['pairs'][0]['cogging_force_N'], 1.)
        self.assertEqual(result['pairs'][0]['friction_force_N'], 2.)
        overloaded = force_point(point, data['force'], data['scale'], data['stepper'], halls,
                                 dict(config, force_limit_N=8.))
        self.assertFalse(overloaded['valid_pair'])
        self.assertIn('受力超限', overloaded['error_reason'])

    def test_thrust_sample_csv_baseline_and_powered_force_are_zeroed(self):
        service = bench(10.)
        service.zero_force()
        with tempfile.TemporaryDirectory() as directory:
            run = object.__new__(RatedThrust)
            run.config = dict(settle_s=.1, sample_s=1., stability_mm=.02, arrival_mm=.03, a_per_count=.001374)
            run.coordinate_frame, run.target_mm = (0., 1), 0.
            run.require_hall_data, run.client = False, None
            run.folder, run.rows, run.files, run.writers = Path(directory), [], {}, {}
            run.wait = run.check = run.on_row = Mock()
            run.hall_history = lambda: []
            run.telemetry = lambda *_: dict(iq_measured_A=run.iq_A)
            try:
                for phase, value in (('baseline', 12.), ('powered', 17.)):
                    data = window(service, value)
                    run.service = NS(readings_since=lambda role, seq: data[role])
                    run.iq_A = 0. if phase == 'baseline' else 1.
                    with patch('bench_rated_thrust.time.monotonic', side_effect=[10., 11.]), \
                         patch('bench_rated_thrust.time.time', side_effect=[10., 11.]):
                        run.sample_force(phase, run.rows[0] if run.rows else None)
                self.assertEqual([r['force_N'] for r in run.rows], [2., 7.])
                self.assertEqual(run.rows[1]['baseline_force_N'], 2.)
                self.assertEqual(run.rows[1]['force_difference_N'], 5.)
                with (run.folder/'rated_thrust_points.csv').open(encoding='utf-8-sig', newline='') as f:
                    saved = list(csv.DictReader(f))
                self.assertEqual([float(r['force_N']) for r in saved], [2., 7.])
            finally:
                for f in run.files.values():f.close()

    def test_simulation_exports_same_offset_without_changing_thrust_difference(self):
        config = copy.deepcopy(DEFAULTS)
        recipe = make_recipe(config, 'large', 3, 'force-zero-test', 5.)
        recipe['iq_levels_A'] = [0., 1., 2.]
        with tempfile.TemporaryDirectory() as directory:
            engine = SimMeasurements(config, delay=0)
            engine.force_N = 5.
            engine.zero_force()
            self.assertEqual(engine.force_N, 0.)
            job = NS(recipe=recipe, folder=Path(directory), resume=False, result=None,
                     check=lambda:None, emit=lambda *_:None, status=lambda *_:None)
            result = engine._thrust(job)
            first = result['positions'][0]['levels']
            self.assertAlmostEqual(first[0]['force_N'], -4.8)
            self.assertAlmostEqual(first[1]['baseline_force_N'], .23-5.)
            self.assertAlmostEqual(first[1]['delta_force_N'], 7.5*.997)
            saved = json.loads((Path(directory)/'推力断点.json').read_text(encoding='utf8'))
            self.assertEqual(saved['positions'][0]['levels'], first)

    def test_resume_rejects_new_offset_before_measurement_and_preserves_config(self):
        config = copy.deepcopy(DEFAULTS)
        recipe = make_recipe(config, 'large', 3, 'force-zero-test', 5.)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            path = folder/'测试配置.json'
            original = json.dumps(dict(force_zero=dict(offset_N=5.)))
            path.write_text(original, encoding='utf8')
            validate_force_zero_resume(folder, dict(offset_N=5.))
            engine = SimMeasurements(config, delay=0)
            engine.force_N = 6.
            engine.zero_force()
            engine.measure = Mock()
            job = TestJob(engine, 'thrust', recipe, folder, lambda *_:None, resume=True)
            job.run()
            self.assertEqual(job.state, 'failed')
            self.assertFalse(job.retryable)
            engine.measure.assert_not_called()
            self.assertEqual(path.read_text(encoding='utf8'), original)
            path.write_text('{}', encoding='utf8')
            validate_force_zero_resume(folder, dict(offset_N=0.))
            with self.assertRaises(ForceZeroMismatch):
                validate_force_zero_resume(folder, dict(offset_N=1.))

    def test_full_hall_job_saves_zeroed_force_curves_and_zero_metadata(self):
        config = copy.deepcopy(DEFAULTS)
        recipe = make_recipe(config, 'large', 3, 'force-zero-hall', 19.)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            engine = SimMeasurements(config, delay=0)
            engine.force_N = 5.
            engine.zero_force()
            job = TestJob(engine, 'hall', recipe, folder, lambda *_:None)
            job.run()
            self.assertEqual(job.state, 'completed', job.error)
            saved = json.loads((folder/'测试配置.json').read_text(encoding='utf8'))
            self.assertEqual(saved['force_zero']['offset_N'], 5.)
            self.assertEqual(job.result['force_zero']['offset_N'], 5.)
            with (folder/'原始数据'/'force_points.csv').open(encoding='utf-8-sig', newline='') as f:
                rows = list(csv.DictReader(f))
            x = float(rows[0]['position_mm'])
            cog = 1.6*math.sin(2*math.pi*x/13.)+.3*math.sin(8*math.pi*x/13.)
            self.assertAlmostEqual(float(rows[0]['force_N']), cog+.8-5.)
            self.assertAlmostEqual(float(rows[-1]['force_N']), cog-.8-5.)
            self.assertEqual(float(rows[0]['force_zero_offset_N']), 5.)
            self.assertAlmostEqual(float(rows[0]['force_unzeroed_N']), cog+.8)
            pair = job.result['force']['pairs'][0]
            self.assertAlmostEqual(pair['cogging_force_N'], cog-5.)
            self.assertAlmostEqual(pair['friction_force_N'], .8)


class ForceDisplayTests(unittest.TestCase):
    def test_header_shows_live_force_without_a_zero_button(self):
        root = APP.parents[1]
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {
            'MPLCONFIGDIR': str(Path(directory)/'matplotlib'),
            'TCL_LIBRARY': str(root/'runtime/tcl/tcl8.6'),
            'TK_LIBRARY': str(root/'runtime/tcl/tk8.6'),
        }):
            from prod_app import ProductionApp
            app = ProductionApp(config=copy.deepcopy(DEFAULTS), simulate=True, results=directory)
            app.withdraw()
            try:
                app.update()
                widgets = [app]
                for widget in widgets:
                    widgets.extend(widget.winfo_children())
                buttons = [w.cget('text') for w in widgets if w.winfo_class() in ('Button', 'TButton')]
                self.assertNotIn('力置零', buttons)
                self.assertIn('停止 / 关闭输出', buttons)
                self.assertTrue(any(w.winfo_class() == 'TLabel' and w.cget('text') == '力 · N'
                                    for w in widgets))
                app.positioning.connected = True
                app.engine.force_N = 13.
                app._refresh_devices()
                self.assertEqual(app.force_value.get(), '+13.000')
                app.lock(True)
                app.engine.force_N = -2.5
                app._refresh_devices()
                self.assertEqual(app.force_value.get(), '-2.500')
                self.assertEqual(app.engine.force_zero_offset_N, 0.)
                app.lock(False)
            finally:
                app.destroyed = True
                for pending in app.tk.splitlist(app.tk.call('after', 'info')):
                    app.after_cancel(pending)
                app.destroy()


if __name__ == '__main__':
    unittest.main()
