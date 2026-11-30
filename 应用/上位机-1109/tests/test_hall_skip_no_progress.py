"""Offline point-skip, sparse checkpoint and fitting checks; no device access."""
from contextlib import contextmanager
import copy
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from bench_hall_position import source_profile
from bench_hall_resume import (HallResumeError, prepare_resume, read_skipped_points,
                               seed_resume_files, validate_resume_live)
from bench_hall_steps import POINT_FIELDS, capture_targets
from bench_stepper import Mechanics
from bench_travel import PositionNoProgress, Stopped
from prod_combined import CombinedCapture, FORCE_FIELDS
from prod_analysis import roundtrip_pairs
from prod_calibration import analyze_capture, read_csv
from prod_config import load_config
from prod_recipes import make_recipe
from prod_workflow import combined_result

MECHANICS = Mechanics(6., 4000, -1, -25., 25., 60.)
PROFILE = asdict(source_profile(2, False))
CONFIG = dict(start_mm=0., end_mm=-.9, cycles=1, step_mm=.3, arrival_mm=.03,
              combined_force_hall=True, skip_no_progress_point=True, can_motor_id=2,
              small_firmware=False, motor_size='中电机', scale_reference_mm=100., coordinate_sign=1,
              plot_scale_sign=1, speed_mm_s=1., dwell_s=.2, point_timeout_s=120., pair_gap_s=.2,
              speed_tolerance=.1, step_settle_s=.2, step_sample_s=.3, step_stability_mm=.02,
              power_supply_on_confirmed=True, drive_output_disabled_verified=True)


def write_json(path, data):
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')


def write_csv(path, rows, fields):
    with Path(path).open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def bundle(config, index):
    cycle, direction, target = capture_targets(config)[index-1]
    phase = PROFILE['angle_sign']*target*2*math.pi/(PROFILE['pitch_mm']*1.01)
    raw = target/1.01
    frames = [dict(point_index=index, cycle=cycle, direction=direction, target_mm=target,
                   sin_raw=PROFILE['sin_offset']+PROFILE['sin_amplitude']*math.sin(phase),
                   cos_raw=PROFILE['cos_offset']+PROFILE['cos_amplitude']*math.cos(phase),
                   source_hall_angle_rad=math.atan2(math.sin(phase), math.cos(phase)),
                   source_hall_position_mm=raw, comparison_magnetic_mm=target,
                   iq_meas=0., iq_ref=0., ia_counts=0., ib_counts=0.) for _ in range(5)]
    row = dict.fromkeys(POINT_FIELDS, '')
    row.update(point_index=index, cycle=cycle, direction=direction, target_mm=target,
               magnetic_relative_mm=target, comparison_magnetic_mm=target, plot_scale_sign=1,
               source_hall_position_mm=raw, comparison_hall_position_mm=raw, hall_count=5,
               hall_sin_raw_mean=frames[0]['sin_raw'], hall_cos_raw_mean=frames[0]['cos_raw'])
    force = dict.fromkeys(FORCE_FIELDS, '')
    force.update(point_index=index, cycle=cycle, direction=direction, target_stroke_mm=target,
                 position_mm=target, force_N=math.sin(phase)+(1 if direction=='outbound' else -1),
                 force_std_N=.001, valid_pair=True, stationary=True, force_samples=3)
    return row, frames, force


def skip_row(config, index):
    cycle, direction, target = capture_targets(config)[index-1]
    exc = PositionNoProgress(NS(value=target+.04), NS(value=target+.042), target)
    return dict(point_index=index, cycle=cycle, direction=direction, target_mm=target,
                start_mm=exc.start.value, end_mm=exc.end.value, target_error_mm=exc.end.value-target,
                progress_mm=exc.progress_mm, reason_code='position_no_progress', reason=str(exc), host_s=1.)


def checkpoint(folder, accepted, skipped=(), config=None):
    config = dict(CONFIG if config is None else config)
    data = [bundle(config, i) for i in accepted]
    write_csv(folder/'hall_step_points.csv', [b[0] for b in data], POINT_FIELDS)
    if data:
        write_csv(folder/'point_hall_samples.csv', [f for b in data for f in b[1]], data[0][1][0].keys())
        write_csv(folder/'force_points.csv', [b[2] for b in data], FORCE_FIELDS)
    write_json(folder/'config.json', dict(config=config, mechanics=asdict(MECHANICS),
                                         hall_position=dict(profile=PROFILE), simulated=True))
    if skipped:
        write_json(folder/'skipped_points.json', [skip_row(config, i) for i in skipped])


@contextmanager
def capture(folder, *, resume=None, failures=None, config=None):
    config = dict(CONFIG if config is None else config)
    service = NS(error_totals=lambda:{}, command_log=[], metadata=lambda:{},
                 snapshot=lambda:({'scale':NS(seq=1)}, {}), stop_motion=lambda:NS(result=lambda _:None))
    logged, emitted, attempted = [], [], []
    run = CombinedCapture(service, MECHANICS, config, folder, lambda:[], lambda:None, lambda:None,
                          logged.append, emitted.append, resume=resume, on_skip=lambda r:None)
    run.check = Mock(return_value={'scale':NS(value=0., reference_mm=100., coordinate_sign=1)})
    run.drain_raw = lambda:None
    run._transport_diagnostics = lambda:dict(io_errors=[], stop_events=[])
    start_index = resume.completed if resume else 0

    def arrive(target):
        attempted.append(target)
        index = start_index+len(attempted)
        failure = (failures or {}).get(index)
        if failure is True:
            raise PositionNoProgress(NS(value=target+.04), NS(value=target+.042), target)
        if failure is not None:
            raise failure

    def sample(target, index, cycle, direction):
        row, frames, force = bundle(config, index)
        for frame in frames:
            run._row('point_hall_samples', frame)
        run.pending_force = force
        run._row('hall_step_points', row, POINT_FIELDS)
        run.rows.append(row)
        run.on_point(row)

    run.arrive = arrive
    run.sample_point = sample
    try:
        yield run, attempted, logged, emitted
    finally:
        for handle in run.files.values():
            handle.close()


class CaptureTests(unittest.TestCase):
    def test_skip_only_one_direction_and_keep_next_target_and_original_indices(self):
        with tempfile.TemporaryDirectory() as tmp, capture(Path(tmp), failures={2:True}) as (run, moves, logs, events):
            targets = capture_targets(CONFIG)
            run._capture_targets(targets)
            self.assertEqual(moves, [t[2] for t in targets])
            self.assertEqual([r['point_index'] for r in events], [1,3,4,5,6,7,8])
            self.assertEqual([r['point_index'] for r in read_skipped_points(tmp)], [2])
            self.assertEqual([r['point_index'] for r in run.force_rows], [1,3,4,5,6,7,8])
            self.assertIn('继续下一个计划点', logs[0])
            self.assertTrue(any(r['direction']=='return' and r['target_mm']==-.3 for r in events))
            pairs = roundtrip_pairs(run.force_rows)
            missing = next(p for p in pairs if p['target_stroke_mm']==-.3)
            self.assertEqual(missing['status'], '缺少去程')
            self.assertEqual(missing['cogging_force_N'], '')
            self.assertEqual(len([p for p in pairs if p['status']=='已配对']), 3)

    def test_consecutive_skips_do_not_drop_following_points(self):
        with tempfile.TemporaryDirectory() as tmp, capture(Path(tmp), failures={2:True,3:True,6:True}) as (run, moves, _, events):
            run._capture_targets(capture_targets(CONFIG))
            self.assertEqual(len(moves), 8)
            self.assertEqual([r['point_index'] for r in events], [1,4,5,7,8])
            self.assertEqual([r['point_index'] for r in run.skipped_points], [2,3,6])

    def test_policy_is_opt_in_for_combined_experiment_only(self):
        for override in ({'skip_no_progress_point':False}, {'combined_force_hall':False}):
            with self.subTest(override=override), tempfile.TemporaryDirectory() as tmp:
                with capture(Path(tmp), failures={1:True}, config=dict(CONFIG, **override)) as (run, moves, _, _):
                    with self.assertRaises(PositionNoProgress):
                        run._capture_targets(capture_targets(CONFIG))
                    self.assertEqual(len(moves), 1)
                    self.assertFalse(run.skipped_points)

    def test_other_errors_stop_and_are_never_recorded_as_skips(self):
        for failure in (RuntimeError('CAN 遥测过期'), RuntimeError('步进报警'), RuntimeError('步进位移回读不符'),
                        RuntimeError('补走达到上限'), RuntimeError('磁栅坐标改变'), Stopped('用户停止')):
            with self.subTest(error=str(failure)), tempfile.TemporaryDirectory() as tmp:
                with capture(Path(tmp), failures={2:failure}) as (run, moves, _, events):
                    with self.assertRaises(type(failure)):
                        run._capture_targets(capture_targets(CONFIG))
                    self.assertEqual(len(moves), 2)
                    self.assertEqual([r['point_index'] for r in events], [1])
                    self.assertFalse(run.skipped_points)

    def test_new_guard_fault_or_record_write_failure_stops_before_next_point(self):
        for guard_fault in (True, False):
            with self.subTest(guard_fault=guard_fault), tempfile.TemporaryDirectory() as tmp:
                with capture(Path(tmp), failures={1:True}) as (run, moves, _, _):
                    if guard_fault:
                        run.check.side_effect = [{'scale':NS(value=0.)}, Stopped('用户停止')]
                        with self.assertRaises(Stopped):
                            run._capture_targets(capture_targets(CONFIG))
                    else:
                        with patch.object(Path, 'replace', side_effect=OSError('disk unavailable')):
                            with self.assertRaises(OSError):
                                run._capture_targets(capture_targets(CONFIG))
                    self.assertEqual(len(moves), 1)
                    self.assertFalse(run.skipped_points)

    def test_sampling_fault_is_not_caught_by_arrival_skip(self):
        with tempfile.TemporaryDirectory() as tmp, capture(Path(tmp)) as (run, moves, _, _):
            run.sample_point = Mock(side_effect=PositionNoProgress(NS(value=.04), NS(value=.042), 0.))
            with self.assertRaises(PositionNoProgress):
                run._capture_targets(capture_targets(CONFIG))
            self.assertEqual(len(moves), 1)
            self.assertFalse(run.skipped_points)

    def test_execute_finishes_with_valid_and_skipped_counts(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/'capture'
            with capture(folder, failures={1:True}) as (run, moves, _, _):
                def confirm_header(_row):
                    with (folder/'hall_step_points.csv').open(encoding='utf-8-sig', newline='') as handle:
                        self.assertEqual(next(csv.reader(handle)), list(POINT_FIELDS))
                run.on_skip = confirm_header
                with patch('bench_hall_steps.stable_scale', return_value=NS(value=0.)), \
                     patch('bench_hall_steps.require_hall_origin'), patch('bench_hall_steps.wait_stopped'), \
                     patch('bench_hall_step_plot.export_step_plots', return_value=([], '')):
                    run._execute()
                result = json.loads((folder/'result.json').read_text(encoding='utf-8'))
                self.assertEqual(run.state, 'completed', run.error)
                self.assertEqual((result['points'], result['skipped_count'], result['processed_points'],
                                  result['planned_points']), (7,1,8,8))
                self.assertEqual(len(moves), 8)

    def test_real_logged_small_reverse_generates_typed_failure(self):
        # Actual production pulse/feedback path with the failing workpiece's
        # ruler trajectory, using only scripted feedback from the fake bench.
        from test_arrival_reverse_correction import ReverseCorrectionTests
        harness = ReverseCorrectionTests()
        run, bench = harness.harness(0., [-13.003,-13.097,-13.236,-13.238])
        with self.assertRaises(PositionNoProgress) as caught:
            harness.arrive(run, bench, -13.2)
        self.assertAlmostEqual(caught.exception.end.value, -13.238)
        self.assertAlmostEqual(caught.exception.progress_mm, -.002)
        self.assertEqual(len(bench.moves), 4)


class ResumeTests(unittest.TestCase):
    def test_resume_after_skip_and_measurement_appends_without_renumbering(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            checkpoint(folder, [1,3], [2])
            resume = prepare_resume(folder, CONFIG, MECHANICS)
            self.assertEqual(resume.completed, 3)
            self.assertEqual([r['point_index'] for r in resume.rows], [1,3])
            self.assertIn('skipped_points.json', resume.source_hashes)
            with capture(folder, resume=resume, failures={6:True}) as (run, moves, _, events):
                seed_resume_files(run, resume)
                # _execute normally opens the Hall commit CSV for append.
                handle = (folder/'hall_step_points.csv').open('a', encoding='utf-8', newline='')
                run.files['hall_step_points'] = handle
                run.writers['hall_step_points'] = csv.DictWriter(handle, fieldnames=POINT_FIELDS)
                run._capture_targets(capture_targets(CONFIG))
                self.assertEqual(moves, [t[2] for t in capture_targets(CONFIG)[3:]])
                self.assertEqual([r['point_index'] for r in events], [4,5,7,8])
                self.assertEqual([r['point_index'] for r in run.skipped_points], [2,6])
            self.assertEqual([int(r['point_index']) for r in read_csv(folder/'hall_step_points.csv')], [1,3,4,5,7,8])
            self.assertEqual([int(r['point_index']) for r in read_csv(folder/'force_points.csv')], [1,3,4,5,7,8])

    def test_resume_after_skip_before_first_valid_sample(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            checkpoint(folder, [], [1,2])
            resume = prepare_resume(folder, CONFIG, MECHANICS)
            self.assertEqual(resume.completed, 2)
            self.assertEqual(resume.rows, [])
            info = validate_resume_live(resume, NS(value=0.), NS(hall_mm=0.),
                                        NS(alarm=0,state=2,speed_rps=0.), MECHANICS)
            self.assertEqual(info['resumed_from'], -.3)
            with capture(folder, resume=resume) as (run, _, _, _):
                seed_resume_files(run, resume)
                self.assertNotIn('force_points', run.files)

    def test_partial_sample_after_skip_is_trimmed_but_committed_gap_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            checkpoint(folder, [1,3,4], [2])
            samples = read_csv(folder/'point_hall_samples.csv')
            samples = [r for r in samples if int(r['point_index']) != 4] + [samples[-1]]
            write_csv(folder/'point_hall_samples.csv', samples, samples[0].keys())
            resume = prepare_resume(folder, CONFIG, MECHANICS)
            self.assertEqual(resume.completed, 3)
            self.assertEqual([r['point_index'] for r in resume.rows], [1,3])
            self.assertEqual(len(read_csv(folder/'point_hall_samples.csv')), 10)
            self.assertEqual([r['point_index'] for r in read_skipped_points(folder)], [2])
            self.assertTrue((folder/'previous_capture/segment_1/checkpoint_before_repair/skipped_points.json').is_file())

    def test_legacy_checkpoint_without_skip_keeps_original_prefix(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            config = dict(CONFIG)
            config.pop('skip_no_progress_point')
            checkpoint(folder, [1,2,3], config=config)
            before = (folder/'hall_step_points.csv').read_bytes()
            resume = prepare_resume(folder, CONFIG, MECHANICS)
            self.assertEqual(resume.completed, 3)
            self.assertEqual(resume.skipped_points, [])
            self.assertEqual((folder/'hall_step_points.csv').read_bytes(), before)

    def test_corrupt_conflicting_or_wrong_target_skips_rejected_before_repair(self):
        for kind in ('conflict','duplicate','wrong_target','non_finite','bad_json'):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                checkpoint(folder, [1,3], [2])
                skips = read_skipped_points(folder)
                if kind == 'conflict':
                    skips = [skip_row(CONFIG, 1)]
                elif kind == 'duplicate':
                    skips += copy.deepcopy(skips)
                elif kind == 'wrong_target':
                    skips[0]['target_mm'] -= .01
                    skips[0]['target_error_mm'] += .01
                elif kind == 'non_finite':
                    skips[0]['end_mm'] = float('nan')
                write_json(folder/'skipped_points.json', skips)
                if kind == 'bad_json':
                    (folder/'skipped_points.json').write_text('[', encoding='utf-8')
                before = (folder/'hall_step_points.csv').read_bytes()
                with self.assertRaises(HallResumeError):
                    prepare_resume(folder, CONFIG, MECHANICS)
                self.assertEqual((folder/'hall_step_points.csv').read_bytes(), before)
                self.assertFalse((folder/'previous_capture').exists())


class AnalysisTests(unittest.TestCase):
    def setUp(self):
        config, _ = load_config()
        self.settings = make_recipe(config, 'medium', 2, 'offline_skip', -16.95)['settings']
        self.capture_config = dict(CONFIG, end_mm=-16.95)

    def fixture(self, folder, skips):
        count = len(capture_targets(self.capture_config))
        checkpoint(folder, [i for i in range(1,count+1) if i not in skips], skips, self.capture_config)
        write_json(folder/'result.json', dict(state='completed', planned_points=count, skipped_count=len(skips)))
        return count

    def test_sparse_real_fit_uses_only_valid_samples_and_marks_missing_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            count = self.fixture(folder, [8,9,85])
            result = analyze_capture(folder, 'hall', self.settings)
            self.assertEqual(len(result['series']['position_mm']), count-3)
            self.assertEqual(result['skipped_count'], 3)
            self.assertFalse(result['quality_valid'])
            force_rows = [bundle(self.capture_config,i)[2] for i in range(1,count+1) if i not in (8,9,85)]
            combined = combined_result(folder, self.settings, force_rows, count//2, .03)
            self.assertTrue(combined['hall_fitted'])
            self.assertIn('已跳过 3 个测点', combined['summary'])
            self.assertFalse(combined['quality_valid'])

    def test_unrecorded_missing_points_and_unfinished_capture_still_rejected(self):
        for mode in ('missing_skip', 'unfinished', 'skip_count_mismatch'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                count = self.fixture(folder, [8])
                if mode == 'missing_skip':
                    (folder/'skipped_points.json').unlink()
                elif mode == 'unfinished':
                    write_json(folder/'result.json', dict(state='failed', planned_points=count, skipped_count=1))
                else:
                    write_json(folder/'result.json', dict(state='completed', planned_points=count, skipped_count=2))
                with self.assertRaises(ValueError):
                    analyze_capture(folder, 'hall', self.settings)

    def test_all_points_skipped_produces_no_fabricated_fit(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            count = len(capture_targets(self.capture_config))
            self.fixture(folder, list(range(1,count+1)))
            result = combined_result(folder, self.settings, [], count//2, .03)
            self.assertFalse(result['hall_fitted'])
            self.assertFalse(result['quality_valid'])
            self.assertEqual(result['skipped_count'], count)
            self.assertEqual(result['force']['pairs'], [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
