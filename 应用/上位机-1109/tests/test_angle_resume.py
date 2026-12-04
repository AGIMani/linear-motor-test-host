"""Exercise interrupted offset and vector acquisition using the virtual CAN/RS485 bench."""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP),str(APP/'tools'),str(APP/'tests')]
import test_fixed_angle as fixture
from prod_angle_resume import RAW, begin_attempt, candidates, capture_dir, inspect_checkpoint
from prod_fixed_angle import AnglePaused, COARSE, TRIALS, TrialQuality, analyze
from prod_fixed_angle_scan import FixedAngleRun
from prod_report import save_json
from prod_vector_compensation import read_vector_capture

ORIGIN = (10000.,1)
RECIPE = dict(serial='checkpoint',profile='large',motor_id=6,start_mm=0.,end_mm=1.2,settings={})


class ResumeTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.task = Path(temp.name)/'电角度标定'
        self.task.mkdir()
        self.raw = self.task/RAW
        self.rig = fixture.ProductionTransportTests()
        save_json(self.task/'测试配置.json',dict(recipe=RECIPE,task='elec_alignment',simulated=False,
                                               force_zero=dict(offset_N=0.)))

    def config(self):
        return json.loads((self.raw/'config.json').read_text('utf8'))['config']

    def interrupt_offset(self, phase):
        attempted = []
        original = FixedAngleRun._measure_once
        def measure(run,index,x,b):
            if index==1 and phase(b):
                attempted.append(b)
                run.energize(90,60)
                raise TrialQuality('测力窗口仍在漂移')
            return original(run,index,x,b)
        with patch.object(FixedAngleRun,'_measure_once',measure), self.assertRaises(AnglePaused):
            self.rig.run_bench(self.raw)
        self.assertEqual(len(attempted),3)
        self.assertFalse(self.rig.bus.active)
        status=json.loads((self.raw/'result.json').read_text('utf8'))
        self.assertTrue(status['shutdown_confirmed'] and status['stop_confirmed'])
        return attempted[0]

    def test_repeated_drift_restarts_at_the_missing_fine_offset_and_same_current(self):
        bias=self.interrupt_offset(lambda b:b not in COARSE)
        cfg=self.config()
        cp=inspect_checkpoint(self.task,cfg,ORIGIN,False)
        self.assertEqual(cp.next_offset(cfg),(0.,bias))
        self.assertEqual(len(cp.trials),12)
        original=(self.raw/TRIALS).read_bytes()
        raw2=begin_attempt(self.task,cp,cfg,ORIGIN,False)
        # Process exit before making the next capture still leaves a complete checkpoint.
        self.assertEqual(inspect_checkpoint(self.task,cfg,ORIGIN,False).progress,cp.progress)
        visits=[]
        measure=FixedAngleRun._measure_once
        def record(run,index,x,b):
            visits.append((index,b,run.current_goal))
            return measure(run,index,x,b)
        with patch.object(FixedAngleRun,'_measure_once',record):
            self.rig.run_bench(raw2,checkpoint=cp)
        self.assertEqual(visits[0],(1,bias,cp.current))
        self.assertFalse(set((i,b) for i,b,_ in visits) & set(cp.trials))
        self.assertEqual((self.raw/TRIALS).read_bytes(),original)
        self.assertEqual(capture_dir(self.task),raw2)
        self.assertTrue(analyze(raw2,cfg)['valid'])
        restored=inspect_checkpoint(self.task,cfg,ORIGIN,False)
        self.assertEqual(restored.progress,(66,8))
        with (raw2/TRIALS).open(encoding='utf-8-sig') as f:
            self.assertEqual({float(r['target_current_A']) for r in csv.DictReader(f)},{cp.current})
        rows,_,scans=read_vector_capture(self.task)
        self.assertTrue(rows)
        self.assertEqual(scans,list(range(1,17)))

    def test_existing_pair_survives_another_interruption_without_repeating_stations(self):
        original=FixedAngleRun.scan_round_trip
        def stop_after_pair(run,targets,i,total):
            if i==3:
                raise InterruptedError('停止于下一矢量前')
            return original(run,targets,i,total)
        with patch.object(FixedAngleRun,'scan_round_trip',stop_after_pair), self.assertRaises(InterruptedError):
            self.rig.run_bench(self.raw)
        cfg=self.config()
        cp=inspect_checkpoint(self.task,cfg,ORIGIN,False)
        self.assertEqual(cp.progress,(66,2))
        raw2=begin_attempt(self.task,cp,cfg,ORIGIN,False)
        with patch.object(FixedAngleRun,'_measure_once',side_effect=AssertionError('不应重复已完成的定点测量')):
            _,service=self.rig.run_bench(raw2,checkpoint=cp)
        self.assertEqual(len(service.moves),12)
        rows,_,ids=read_vector_capture(self.task)
        self.assertEqual(ids,list(range(1,17)))
        for i in (1,2,3,4):
            angle=cfg['angles_deg'][(i-1)//2]
            self.assertEqual(sum(r['scan_id']==i for r in rows),
                             sum(int(r['scan_id'])==i for r in cp.vectors[angle]))

    def test_archives_remain_separate_and_wrong_lut_or_scope_is_rejected(self):
        self.interrupt_offset(lambda b:b==90)
        cfg=self.config()
        current=inspect_checkpoint(self.task,cfg,ORIGIN,False)
        import shutil
        archive=self.task.parent/'重要数据汇总/历史/电角度标定_较早轮'
        shutil.copytree(self.task,archive)
        save_json(archive/'运行状态.json',dict(state='failed'))
        path=self.raw/TRIALS
        data=path.read_bytes().splitlines(keepends=True)
        path.write_bytes(b''.join(data[:-1])+b'1,0,')
        curr,older=candidates(self.task,cfg,RECIPE,ORIGIN,False,dict(offset_N=0.))
        self.assertEqual((len(curr.trials),len(older.trials)),(2,3))
        self.assertEqual(older.next_offset(cfg),(0.,90))
        raw=begin_attempt(self.task,older,cfg,ORIGIN,False)
        self.assertNotEqual(raw,archive/RAW)
        self.assertEqual(inspect_checkpoint(self.task,cfg,ORIGIN,False).progress,current.progress)
        with self.assertRaises(ValueError):
            inspect_checkpoint(self.task,cfg,(ORIGIN[0]+.1,1),False)
        with self.assertRaises(ValueError):
            candidates(self.task,cfg,RECIPE,ORIGIN,False,dict(offset_N=2.))
        plan=dict(cfg['fixed_angle'],position_lut=dict(cfg['fixed_angle']['position_lut'],crc32=0))
        with self.assertRaises(ValueError):
            inspect_checkpoint(self.task,dict(cfg,fixed_angle=plan),ORIGIN,False)

    def test_transient_bad_trial_recovers_without_counting_it_twice(self):
        visits=[]
        original=FixedAngleRun._measure_once
        def transient(run,index,x,b):
            if index==1 and b==30:
                visits.append(b)
                if len(visits)==1:
                    raise TrialQuality('一次测力漂移')
            return original(run,index,x,b)
        with patch.object(FixedAngleRun,'_measure_once',transient):
            self.rig.run_bench(self.raw)
        self.assertEqual(visits,[30,30])
        self.assertEqual(inspect_checkpoint(self.task,self.config(),ORIGIN,False).progress,(66,8))

    def test_weak_peak_only_invalidates_its_own_station(self):
        from prod_fixed_angle import settings
        from prod_fixed_angle_scan import simulate_stationary
        from prod_report import csv_rows
        self.raw.mkdir()
        cfg=dict(start_mm=0.,end_mm=2.,fixed_angle=settings(RECIPE,fixture.position_table()),
                 min_prominence_N=.1,angles_deg=list(range(0,360,45)),
                 scale_zero_absolute_mm=ORIGIN[0],scale_reference_mm=ORIGIN[0],scale_coordinate_sign=1)
        save_json(self.raw/'config.json',dict(config=cfg,simulated=True))
        simulate_stationary(cfg,self.raw,fixture.Clock(),lambda msg:None)
        path=self.raw/TRIALS
        with path.open(encoding='utf-8-sig') as f:
            rows=list(csv.DictReader(f))
        bad = [dict(row) for row in rows]
        next(row for row in bad if row['point']=='2' and row['trial_offset_deg']=='30')['net_force_N']='nan'
        csv_rows(path,bad)
        partial=inspect_checkpoint(self.task,cfg,ORIGIN,True)
        self.assertEqual((partial.progress,partial.next_offset(cfg)),((55,0),(1.,30)))
        for row in rows:
            if row['point']=='2':
                row.update(force_on_N=row['force_off_N'],net_force_N='0')
        csv_rows(path,rows)
        cp=inspect_checkpoint(self.task,cfg,ORIGIN,True)
        self.assertEqual((cp.review,cp.progress,cp.next_offset(cfg)),({2},(44,0),(1.,0)))
        target=begin_attempt(self.task,cp,cfg,ORIGIN,True)
        target.mkdir()
        save_json(target/'config.json',dict(config=cfg,simulated=True))
        visits=[]
        simulate_stationary(cfg,target,fixture.Clock(),visits.append,checkpoint=cp)
        self.assertTrue(all('目标 1 mm' in v for v in visits))
        self.assertEqual(len(visits),22)
        self.assertTrue(analyze(target,cfg)['valid'])

    def test_protection_failure_is_not_retried_as_a_bad_point(self):
        with patch.object(FixedAngleRun,'_measure_once',side_effect=RuntimeError('驱动器保护')) as once:
            with self.assertRaisesRegex(RuntimeError,'驱动器保护'):
                self.rig.run_bench(self.raw)
        self.assertEqual(once.call_count,1)
        self.assertFalse(self.rig.bus.active)
