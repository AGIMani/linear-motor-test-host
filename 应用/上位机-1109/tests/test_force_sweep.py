"""Exercise third-speed interruptions, quality rejection and report-only recovery offline."""
import copy
import csv
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP),str(APP/'tools')]
from prod_config import DEFAULTS
from prod_continue import _hall_resume
from prod_dynamic_route import KEY as ENDPOINT
from prod_force_sweep import SPEEDS, PASS, REPEAT, load_plan, pass_folder, read, verify_exports
from prod_force_speed_comparison import collect_runs, ROUNDTRIP_RELATIVE_PNG
from prod_recipes import make_recipe
from prod_report import Workpiece
from prod_workflow import SimMeasurements, TestJob


class SpeedSweepTests(unittest.TestCase):
    def setUp(self):
        work=tempfile.TemporaryDirectory();self.addCleanup(work.cleanup)
        config=copy.deepcopy(DEFAULTS)
        config.setdefault('production',{}).update(dynamic_force_speed_mm_s=2., **{ENDPOINT:'end'})
        self.recipe=make_recipe(config,'large',3,'SIM-sweep',-19.)
        self.engine=SimMeasurements(config,delay=0.)
        self.engine.origin_context=[1500.,1]
        self.session=Workpiece(Path(work.name),self.recipe,simulate=True);self.session.set_origin(1500.,1)
        self.root=self.session.start('hall')

    def execute(self, resume=False, emit=None):
        if resume:
            _hall_resume(self.session,self.root,self.recipe,True)
            self.session.resume('hall')
        job=TestJob(self.engine,'hall',self.recipe,self.root,emit or (lambda *args:None),resume,speed_sweep=True)
        job.run();self.session.complete(job)
        return job

    def test_operator_stop_on_third_pass_then_resume_only_that_pass(self):
        events=[];count=0;wait=self.engine._wait
        def interrupt(job):
            nonlocal count
            if job.speed==3.:
                count+=1
                if count==9:job.cancel.set()
            return wait(job)
        def eventsink(kind,v):
            if kind=='force_pass':events.append(v['speed'])
        with patch.object(self.engine,'_wait',side_effect=interrupt):
            job=self.execute(emit=eventsink)
        self.assertEqual(job.state,'stopped',job.error)
        self.assertEqual([r['requested_mm_s'] for r in load_plan(self.root)['completed']],[.5,1.])
        prefix=[(pass_folder(self.root,s)/'原始数据/force_points.csv').read_bytes() for s in (.5,1.)]
        last=pass_folder(self.root,3.)/'原始数据';before=(last/'force_points.csv').read_bytes()
        with (last/'force_points.csv').open(encoding='utf-8-sig') as f:self.assertEqual(len(list(csv.DictReader(f))),8)
        self.assertFalse((self.root/'结果.json').exists());self.assertEqual(events,list(SPEEDS))
        job=self.execute(resume=True,emit=eventsink)
        self.assertEqual(job.state,'completed',job.error);self.assertEqual(events,[.5,1.,3.,3.])
        self.assertEqual(prefix,[(pass_folder(self.root,s)/'原始数据/force_points.csv').read_bytes() for s in (.5,1.)])
        self.assertEqual((last/'previous_capture/segment_1/force_points.csv').read_bytes(),before)
        self.assertEqual(self.engine.position,-19.)
        self.assertEqual(self.recipe['settings']['dynamic_force_speed_mm_s'],2.)
        self.assertEqual(read(self.root/'结果.json')['recipe']['settings']['dynamic_force_speed_mm_s'],1.)
        self.assertEqual([r['requested_mm_s'] for r in collect_runs(self.session.folder,self.recipe,True)],list(SPEEDS))
        self.assertEqual(job.result['position_lut'],read(self.root/PASS)['result']['position_lut'])
        svg = ElementTree.parse(self.root/'测量曲线.svg', parser=ElementTree.XMLParser(
            target=ElementTree.TreeBuilder(insert_comments=True)))
        for direction in ('outbound', 'return'):
            axis = svg.find(f".//*[@id='hall-position-{direction}-by-speed']")
            self.assertIsNotNone(axis)
            labels = [node.text for node in axis.iter() if node.tag is ElementTree.Comment]
            for speed in ('0.5→0.48', '1→1.02', '3'):
                for stage in ('修正前', '修正后'):
                    self.assertTrue(any(f'{speed} mm/s · {stage}' in text for text in labels), (speed, stage))
        self.assertIn('不同速度的霍尔位置误差', self.session.report_path().read_text(encoding='utf-8'))
        import prod_force_speed_comparison as charts
        charts_path=(self.session.folder/ROUNDTRIP_RELATIVE_PNG).with_suffix('.json')
        with patch.object(charts,'ROUNDTRIP_RELATIVE_PNG',charts.RELATIVE_PNG.replace('.png','_missing.png')):
            with self.assertRaises(FileNotFoundError): verify_exports(self.root,job.result)
        self.assertTrue(charts_path.is_file())

    def test_incomplete_third_round_never_advances_and_export_retry_never_moves(self):
        measure=self.engine.measure;seen=[]
        def short(job):
            seen.append(job.speed);result=measure(job)
            if job.speed==3.:result['sampling_coverage']['valid_pairs']=0
            return result
        with patch.object(self.engine,'measure',side_effect=short):
            failed=self.execute()
        self.assertEqual(failed.state,'failed');self.assertIn('力采样不足',failed.error)
        self.assertEqual(seen,list(SPEEDS));self.assertEqual(len(load_plan(self.root)['completed']),2)
        last=pass_folder(self.root,3.);self.assertTrue((last/REPEAT).is_file())
        self.assertFalse((self.root/'结果.json').exists());self.assertFalse(failed.retryable)
        with patch.object(self.engine,'measure',wraps=measure) as moves, \
             patch('prod_force_speed_comparison.export_comparison', side_effect=OSError('模拟报告写入失败')):
            failed=self.execute(resume=True);self.assertEqual([c.args[0].speed for c in moves.call_args_list],[3.])
        self.assertEqual(failed.state,'failed');self.assertIn('模拟报告写入失败',failed.error)
        self.assertTrue(list((last/'重测备份').glob('*/原始数据/force_points.csv')))
        self.assertEqual(len(load_plan(self.root)['completed']),3)
        with patch.object(self.engine,'measure',side_effect=AssertionError('完成过的档位不应重新运动')):
            recovered=self.execute(resume=True)
        self.assertEqual(recovered.state,'completed',recovered.error);verify_exports(self.root,recovered.result)

if __name__=='__main__':unittest.main()
