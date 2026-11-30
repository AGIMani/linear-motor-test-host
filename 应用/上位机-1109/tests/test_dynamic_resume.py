"""Offline interruption recovery, including the actual continuous capture path."""
import copy
import csv
from dataclasses import asdict, replace
from concurrent.futures import Future
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_config import DEFAULTS
from prod_recipes import make_recipe
from prod_workflow import SimMeasurements, TestJob
from prod_calibration import read_csv
from prod_report import csv_rows, save_json
from prod_dynamic_resume import load_resume, prepare_files, resume_lead_in, DynamicResumeError, _typed
from prod_dynamic_capture import DynamicCombinedCapture, dynamic_targets
from prod_continue import _hall_resume
from bench_hall_position import source_profile
from bench_static_capture import HallSample, Stopped
from bench_rs485 import Reading
from test_dynamic_capture import FakeService, scale, motor, config, MECHANICS


class SimResumeTests(unittest.TestCase):
    def interrupted(self, folder, count=7, end=19.):
        conf = copy.deepcopy(DEFAULTS)
        recipe = make_recipe(conf, 'large', 3, 'resume-test', end)
        engine = SimMeasurements(conf, delay=0)
        engine.origin_context = [100., -1]
        engine.force_N = 5.
        engine.zero_force()
        def emit(kind, payload):
            if kind == 'point' and payload['row']['point_index'] == count:
                job.cancel.set()
        job = TestJob(engine, 'hall', recipe, folder, emit)
        job.run()
        self.assertEqual(job.state, 'stopped', job.error)
        return engine, recipe

    def test_outbound_return_and_repeated_interruptions_export_all_unique_points(self):
        for end in (19., -19.):
            for first_stop in (1, 35, 63, 90, 125):
                with self.subTest(end=end, first_stop=first_stop), tempfile.TemporaryDirectory() as d:
                    folder = Path(d)
                    engine, recipe = self.interrupted(folder, first_stop, end)
                    raw = folder/'原始数据'
                    original = (raw/'force_points.csv').read_bytes()
                    cfg_bytes = (folder/'测试配置.json').read_bytes()
                    session = NS(origin_for=lambda _:dict(reference_mm=100.,axis_sign=-1))
                    self.assertEqual(_hall_resume(session, folder, recipe, True), (2056.,2065.,347.,354.))
                    resume = load_resume(raw, simulated=True, origin=engine.origin_context)
                    self.assertEqual(resume.completed, first_stop)
                    second_stop = min(first_stop+3, 126)
                    def emit(kind, payload):
                        if kind == 'point' and payload['row']['point_index'] == second_stop:
                            job.cancel.set()
                    job = TestJob(engine, 'hall', recipe, folder, emit, resume=True)
                    job.run()
                    self.assertEqual(job.state, 'stopped', job.error)
                    self.assertEqual((raw/'previous_capture/segment_1/force_points.csv').read_bytes(), original)
                    job = TestJob(engine, 'hall', recipe, folder, lambda *_:None, resume=True)
                    job.run()
                    self.assertEqual(job.state, 'completed', job.error)
                    forces = read_csv(raw/'force_points.csv')
                    points = read_csv(raw/'hall_step_points.csv')
                    samples = read_csv(raw/'point_hall_samples.csv')
                    for rows in (forces, points, samples):
                        self.assertEqual([int(row['point_index']) for row in rows], list(range(1,127)))
                    for old, new in zip(read_csv(raw/'previous_capture/segment_1/force_points.csv'), forces):
                        self.assertEqual(float(old['force_N']), float(new['force_N']))
                        self.assertEqual(new['capture_segment'], '0')
                    self.assertTrue(all(float(row['force_zero_offset_N']) == 5. for row in forces))
                    self.assertTrue(all(row['stationary'] == 'False' for row in forces))
                    self.assertEqual(job.result['force']['counts']['paired'], 63)
                    self.assertAlmostEqual(job.result['force']['friction_mean_abs_N'], .8)
                    self.assertTrue(job.result['hall_fitted'], job.result['summary'])
                    self.assertEqual((folder/'测试配置.json').read_bytes(), cfg_bytes)

    def test_mismatches_are_read_only(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            engine, recipe = self.interrupted(folder)
            raw = folder/'原始数据'
            before = {p.name:p.read_bytes() for p in raw.iterdir() if p.is_file()}
            attempts = [dict(simulated=False), dict(origin=[101.,-1]),
                        dict(force_zero=dict(offset_N=6.)), dict(config=dict(speed_mm_s=2.)),
                        dict(config=dict(end_mm=-19.)), dict(profile=source_profile(2))]
            for kwargs in attempts:
                with self.subTest(kwargs=kwargs), self.assertRaises(DynamicResumeError):
                    load_resume(raw, **kwargs)
            self.assertEqual({p.name:p.read_bytes() for p in raw.iterdir() if p.is_file()}, before)
            self.assertFalse((raw/'previous_capture').exists())
            engine.force_N = 9.
            engine.zero_force()
            job = TestJob(engine, 'hall', recipe, folder, lambda *_:None, resume=True)
            job.run()
            self.assertEqual(job.state, 'failed')
            self.assertIn('力置零基准', job.error)
            self.assertEqual({p.name:p.read_bytes() for p in raw.iterdir() if p.is_file()}, before)

    def test_partial_or_invalid_point_discards_only_tail_after_backup(self):
        for defect in ('partial', 'missing_hall', 'stationary', 'invalid_force'):
            with self.subTest(defect=defect), tempfile.TemporaryDirectory() as d:
                folder = Path(d)
                self.interrupted(folder, 7)
                raw = folder/'原始数据'
                if defect == 'partial':
                    path = raw/'force_points.csv'
                    path.write_bytes(path.read_bytes()+b'8,broken')
                    expected = 7
                elif defect == 'missing_hall':
                    path = raw/'point_hall_samples.csv'
                    csv_rows(path, read_csv(path)[:-1]); expected = 6
                else:
                    path = raw/'force_points.csv'
                    rows = read_csv(path)
                    rows[3]['stationary' if defect == 'stationary' else 'valid_pair'] = str(defect == 'stationary')
                    csv_rows(path, rows); expected = 3
                original = path.read_bytes()
                resume = load_resume(raw)
                self.assertEqual(resume.completed, expected)
                self.assertEqual(path.read_bytes(), original)
                prepare_files(resume)
                self.assertEqual((raw/'previous_capture/segment_1'/path.name).read_bytes(), original)
                self.assertEqual(len(read_csv(raw/'force_points.csv')), expected)

    def test_changed_checkpoint_legacy_mode_and_corrupt_order_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d); self.interrupted(folder)
            raw = folder/'原始数据'
            resume = load_resume(raw)
            path = raw/'force_points.csv'
            path.write_bytes(path.read_bytes()+b'\n')
            with self.assertRaisesRegex(DynamicResumeError, '发生变化'):
                prepare_files(resume)
            self.assertFalse((raw/'previous_capture').exists())
            rows = read_csv(path); rows[1]['point_index'] = '1'; csv_rows(path, rows)
            with self.assertRaisesRegex(DynamicResumeError, '序号'):
                load_resume(raw)
            saved = json.loads((raw/'config.json').read_text(encoding='utf8'))
            saved['config']['acquisition_mode'] = 'stationary'; save_json(raw/'config.json', saved)
            with self.assertRaisesRegex(DynamicResumeError, '旧停稳'):
                load_resume(raw)

    def test_lead_in_stays_inside_travel_and_precedes_next_point(self):
        for end in (19., -19.):
            c = dict(start_mm=0.,end_mm=end,cycles=1,step_mm=.3,actual_speed_mm_s=1.02)
            targets = dynamic_targets(c)
            for n, (_, direction, target) in enumerate(targets):
                lead = resume_lead_in(c, n)
                sign = (1 if end > 0 else -1)*(1 if direction == 'outbound' else -1)
                self.assertGreater((target-lead)*sign, 0.)
                self.assertTrue(min(0.,end) <= lead <= max(0.,end))
            self.assertEqual(resume_lead_in(c,len(targets)),0.)

    def test_numeric_raw_hex_is_never_converted(self):
        row = _typed(dict(raw_hex='000000123456', request_hex='001122', point_index='1', valid_pair='False'))
        self.assertEqual(row['raw_hex'], '000000123456')
        self.assertEqual(row['request_hex'], '001122')
        self.assertFalse(row['valid_pair'])

    def test_per_point_force_zero_cannot_disagree_with_capture_metadata(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);self.interrupted(folder)
            raw=folder/'原始数据';path=raw/'force_points.csv'
            rows=read_csv(path);rows[2]['force_zero_offset_N']='0';csv_rows(path,rows)
            original=path.read_bytes()
            with self.assertRaisesRegex(DynamicResumeError,'第 3 点的力置零'):
                load_resume(raw)
            self.assertEqual(path.read_bytes(),original)
            self.assertFalse((raw/'previous_capture').exists())


class LivePathResumeTests(unittest.TestCase):
    def test_actual_capture_resumes_after_reposition_and_keeps_unique_moving_samples(self):
        for stop_point in (4, 8):
            with self.subTest(stop_point=stop_point), tempfile.TemporaryDirectory() as d:
                service, halls, moves = FakeService(), [], []
                now, direction = [time.monotonic()], [1]
                active = [None]
                c = config(2.1); c.update(speed_mm_s=1.,actual_speed_mm_s=1.02)
                profile = source_profile(3)
                def publish(x, state=3, delta=.01):
                    now[0] += delta/1.02
                    n = len(service.histories['scale'])+1
                    s = scale(x,n,now[0]);service.histories['scale'].append(s)
                    service.histories['stepper'].append(motor(x,n,now[0],direction[0],state))
                    angle = profile.angle_sign*x*2*math.pi/profile.pitch_mm
                    halls.append(HallSample(now[0],time.time(),round(profile.sin_offset+profile.sin_amplitude*math.sin(angle)),
                        round(profile.cos_offset+profile.cos_amplitude*math.cos(angle)),x,'',n,'TLM3',angle,0.,0.,0.,0,0))
                    if getattr(service, 'callback', None):service.callback(s)
                    return s
                def force_read():
                    s=service.histories['scale'][-1];n=len(service.histories['force'])+1
                    value=2*s.value+direction[0]*.8-5.
                    f=Reading('force',n,s.t+.001,time.time(),time.time(),time.time(),value+5.,value,'N','','',unit_code=1,
                              force_unzeroed_N=value+5.,force_zero_offset_N=5.)
                    service.histories['force'].append(f)
                    future=Future();future.set_result(f);return future
                service.force_factory = force_read
                service.metadata = lambda:dict(force_zero=dict(offset_N=5.))
                def move(run,target,start=None,**_arrival_options):
                    start=start or service.histories['scale'][-1]
                    if abs(target-start.value) < 1e-9:return start
                    moves.append((target, run._grid is not None))
                    direction[0]=1 if target > start.value else -1
                    count=round(abs(target-start.value)/.01)
                    for k in range(1,count+1):
                        publish(start.value+(target-start.value)*k/count,delta=abs(target-start.value)/count)
                        run.drain_raw()
                        if run.cancel.is_set():
                            publish(service.histories['scale'][-1].value,2)
                            raise Stopped('offline interruption')
                    publish(target,2);run.drain_raw()
                    return service.histories['scale'][-1]
                publish(0.,2)
                folder=Path(d)/'capture'
                def point(row):
                    if row['point_index'] == stop_point:active[0].cancel.set()
                run=DynamicCombinedCapture(service,MECHANICS,c,folder,lambda:halls,lambda:None,lambda:None,on_point=point)
                active[0]=run
                with patch('prod_dynamic_capture.stable_scale',side_effect=lambda *a,**kw:service.histories['scale'][-1]), \
                     patch('prod_dynamic_capture.ManualMove._arrive_once',new=move), \
                     patch('prod_dynamic_capture.wait_stopped'):
                    with patch.object(run,'check',side_effect=lambda:service.snapshot()[0]):run.execute()
                    self.assertEqual(run.state,'stopped',run.error)
                    resume=load_resume(folder,config=run.config,mechanics=MECHANICS,profile=profile,
                                       force_zero=dict(offset_N=5.),simulated=False)
                    self.assertEqual(resume.completed,stop_point)
                    kept=[row['force_N'] for row in resume.force_rows]
                    original=(folder/'force_points.csv').read_bytes()
                    service.callback=None;publish(0.,2);service.motion_inhibit.clear();moves.clear()
                    run=DynamicCombinedCapture(service,MECHANICS,c,folder,lambda:halls,lambda:None,lambda:None,resume=resume)
                    with patch.object(run,'check',side_effect=lambda:service.snapshot()[0]):run.execute()
                self.assertEqual(run.state,'completed',run.error)
                self.assertEqual([row['point_index'] for row in run.force_rows],list(range(1,13)))
                self.assertEqual([row['point_index'] for row in run.rows],list(range(1,13)))
                self.assertEqual([row['force_N'] for row in run.force_rows[:stop_point]],kept)
                self.assertTrue(all(row['valid_pair'] and row['cruise'] and not row['stationary'] for row in run.force_rows))
                self.assertTrue(all(row['force_samples']==1 for row in run.force_rows))
                self.assertEqual([t for t, measuring in moves if measuring], [2.1,0.] if stop_point<6 else [0.])
                self.assertFalse(moves[0][1])
                self.assertEqual((folder/'previous_capture/segment_1/force_points.csv').read_bytes(),original)

    def test_dynamic_overload_uses_unzeroed_force(self):
        from test_dynamic_capture import CruiseQualificationTests
        with tempfile.TemporaryDirectory() as d:
            helper=CruiseQualificationTests()
            run,service,event,force,scales=helper.fixture(Path(d))
            run.config['force_limit_N']=10.
            force=replace(force,value=0.,force_unzeroed_N=25.,force_zero_offset_N=25.)
            row=run._force_row(event,force,scales)
            self.assertFalse(row['valid_pair'])
            self.assertIn('超限',row['error_reason'])
            self.assertEqual(row['force_N'],0.)
            self.assertEqual(row['force_unzeroed_N'],25.)


if __name__ == '__main__':
    unittest.main()
