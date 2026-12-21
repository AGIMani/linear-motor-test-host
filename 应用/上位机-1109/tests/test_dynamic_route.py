"""Endpoint selection: actual capture loops, coordinate invariance and recovery."""
from collections import defaultdict
import copy
from dataclasses import asdict
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch, MagicMock
from types import SimpleNamespace as NS

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_dynamic_route import KEY, LABELS, starting_position, measuring_legs, require_start
from prod_dynamic_capture import dynamic_targets, DynamicCombinedCapture
from prod_dynamic_resume import load_resume, resume_lead_in, DynamicResumeError
from prod_config import DEFAULTS
from prod_recipes import make_recipe
from prod_workflow import SimMeasurements, RealMeasurements, TestJob, force_result
from prod_calibration import read_csv
from prod_hall_preview import live_preview
from prod_force_speed_comparison import collect_runs
from test_dynamic_capture import config, MECHANICS, scale
import test_dynamic_arrival_correction as virtual
import test_sequence_power_consent as ui_fixture


class RoutePlanTests(unittest.TestCase):
    def test_both_starts_use_identical_world_grid_for_signed_noninteger_travel(self):
        for end in (19., -19., 16.95, -16.95):
            normal = config(end)
            reversed_run = dict(normal, **{KEY:'end'})
            original = copy.deepcopy(reversed_run)
            n, r = dynamic_targets(normal), dynamic_targets(reversed_run)
            half = len(n)//2
            self.assertEqual(r, n[half:]+n[:half])
            self.assertEqual(set(n),set(r))
            self.assertEqual([direction for direction,_ in measuring_legs(reversed_run)], ['return','outbound'])
            self.assertEqual([target for _,target in measuring_legs(reversed_run)], [0.,end])
            self.assertEqual(starting_position(reversed_run), end)
            self.assertEqual(reversed_run, original)

    def test_expected_start_changes_without_resetting_zero_or_direction(self):
        c = dict(config(-19.), **{KEY:'end'})
        before = copy.deepcopy(c)
        resolved = require_start(scale(-19.),c)
        self.assertEqual(resolved['scale_reference_mm'],1000.)
        self.assertEqual(resolved['coordinate_sign'],1)
        self.assertEqual(resolved['absolute_start_mm'],981.)
        self.assertEqual(resolved['absolute_end_mm'],1000.)
        self.assertEqual(c,before)
        with self.assertRaisesRegex(RuntimeError,'起点'):
            require_start(scale(0.), c)

    def test_legacy_defaults_to_zero_and_unknown_selection_is_rejected(self):
        self.assertEqual(starting_position(config()),0.)
        for invalid in ('other',None,1):
            with self.assertRaises(ValueError):
                dynamic_targets(dict(config(), **{KEY:invalid}))

    def test_start_selection_does_not_change_origin_or_unrelated_thrust_resume(self):
        from prod_continue import same_origin_recipe
        from prod_checkpoint import ThrustCheckpoint
        recipe=make_recipe(copy.deepcopy(DEFAULTS),'large',3,'unrelated',19.)
        recipe['settings'].pop(KEY,None)  # A record saved before this feature.
        updated=copy.deepcopy(recipe);updated['settings'][KEY]='end'
        self.assertTrue(same_origin_recipe(recipe,updated))
        with tempfile.TemporaryDirectory() as folder:
            old=ThrustCheckpoint(folder,recipe,{'simulated':True})
            old.save()
            resumed=ThrustCheckpoint(folder,updated,{'simulated':True},resume=True)
            self.assertEqual(resumed.data['recipe'],recipe)
            altered=copy.deepcopy(updated);altered['end_mm']=18.
            with self.assertRaises(ValueError):
                ThrustCheckpoint(folder,altered,{'simulated':True},resume=True)


class RouteCaptureTests(unittest.TestCase):
    def run_capture(self, folder, end, mode='end', resume=None, stop_at=None, ends=None, check_nodes=False):
        clock=virtual.Clock(2000. if resume else 1000.)
        bench=virtual.VirtualBench(clock,ends)
        cfg=dict(config(end), **{KEY:mode})
        cfg.update(speed_mm_s=1., actual_speed_mm_s=1.02, arrival_mm=.05, point_timeout_s=45.,
                   passive_current_limit_counts=30.)
        bench.value=starting_position(cfg)
        bench.position=bench.target=round(bench.value/6*4000*-1)
        run=DynamicCombinedCapture(bench,MECHANICS,cfg,folder,lambda:bench.halls,
                                   lambda:None,lambda:None,resume=resume,check_hall_nodes=check_nodes)
        bench.capture=run
        run.cancel=virtual.Cancel(clock)
        if stop_at:
            run.on_point=lambda row:run.cancel.set() if row['point_index']==stop_at else None
        bench.publish()
        with patch('time.monotonic',side_effect=lambda:clock.t), \
             patch('time.time',side_effect=lambda:clock.t+1000.), \
             patch('time.sleep',side_effect=clock.sleep):
            run.execute()
        return run,bench

    def test_node_check_waits_for_both_legs_and_cleanup_fault_blocks_retry(self):
        from prod_calibration import PositionNodeError
        reason = PositionNodeError('霍尔位置表节点回折')
        with tempfile.TemporaryDirectory() as name, patch('prod_position_lut.check_outbound_nodes', side_effect=reason):
            folder = Path(name)/'初测'
            with self.assertRaises(PositionNodeError):
                self.run_capture(folder, -1.5, mode='zero', check_nodes=True)
            self.assertEqual([s['direction'] for s in json.loads((folder/'segments.json').read_bytes())],
                             ['outbound', 'return'])
            self.assertEqual(json.loads((folder/'result.json').read_bytes())['state'], 'failed')
            with patch('prod_dynamic_capture.wait_stopped', side_effect=RuntimeError('无反馈')):
                failed, _ = self.run_capture(Path(name)/'停机异常', -1.5, mode='zero', check_nodes=True)
            self.assertEqual(failed.state, 'failed')
            self.assertIn('步进停止未确认', failed.error)

    def test_actual_capture_moves_to_zero_then_back_to_endpoint_with_same_force_sign(self):
        with tempfile.TemporaryDirectory() as name:
            for end in (19.,-19.,16.95,-16.95):
                fitted=[]
                for mode in ('zero','end'):
                    run,bench=self.run_capture(Path(name)/f'{end}_{mode}',end,mode)
                    self.assertEqual(run.state,'completed',run.error)
                    self.assertAlmostEqual(bench.value,0. if mode=='zero' else end,places=6)
                    self.assertEqual(bench.reference_mm,1000.)
                    segments=run.segments
                    self.assertEqual([s['direction'] for s in segments],
                                     ['outbound','return'] if mode=='zero' else ['return','outbound'])
                    self.assertEqual([s['target_mm'] for s in segments],
                                     [end,0.] if mode=='zero' else [0.,end])
                    self.assertEqual(len(bench.moves),2)
                    plan=dynamic_targets(run.config)
                    self.assertEqual([r['target_stroke_mm'] for r in run.force_rows],[p[2] for p in plan])
                    self.assertTrue(all(r['force_samples']==1 for r in run.force_rows))
                    summary=force_result(run.force_rows,len(plan)//2,.05)
                    fitted.append(summary)
                    self.assertGreaterEqual(summary['counts']['paired'],len(plan)//2-3)
                self.assertAlmostEqual(fitted[0]['friction_mean_abs_N'],fitted[1]['friction_mean_abs_N'],places=6)
                values=[{p['target_stroke_mm']:p for p in f['pairs'] if p['status']=='已配对'} for f in fitted]
                for target in set(values[0])&set(values[1]):
                    for key in ('cogging_force_N','friction_force_N'):
                        self.assertAlmostEqual(values[0][target][key],values[1][target][key],places=5)

    def test_resume_on_either_leg_retains_rows_and_finishes_at_same_endpoint(self):
        for stop_at in (15,70):
            with tempfile.TemporaryDirectory() as name:
                folder=Path(name)/'capture'
                first,_=self.run_capture(folder,-19.,stop_at=stop_at)
                self.assertEqual(first.state,'stopped',first.error)
                old=(folder/'force_points.csv').read_bytes()
                checkpoint=load_resume(folder,config=first.config,simulated=False)
                self.assertEqual(checkpoint.completed,stop_at)
                lead=resume_lead_in(first.config,stop_at)
                self.assertTrue(-19. <= lead <= 0.)
                with self.assertRaisesRegex(DynamicResumeError,'起始端'):
                    load_resume(folder,config=dict(first.config,**{KEY:'zero'}))
                self.assertEqual((folder/'force_points.csv').read_bytes(),old)
                resumed,bench=self.run_capture(folder,-19.,resume=checkpoint)
                self.assertEqual(resumed.state,'completed',resumed.error)
                self.assertEqual([r['point_index'] for r in resumed.force_rows],list(range(1,127)))
                self.assertAlmostEqual(bench.value,-19.)
                self.assertFalse(bench.moves[0]['measuring'])
                self.assertEqual((folder/'previous_capture/segment_1/force_points.csv').read_bytes(),old)

    def test_stopped_endpoint_correction_is_not_committed_as_measurement(self):
        with tempfile.TemporaryDirectory() as name:
            run,bench=self.run_capture(Path(name)/'capture',-19.,ends={2:-18.937})
            self.assertEqual(run.state,'completed',run.error)
            self.assertAlmostEqual(bench.value,-19.,places=3)
            self.assertFalse(bench.moves[-1]['measuring'])
            self.assertTrue(all(r['move']!=3 for r in bench.requests))


class RouteFittingTests(unittest.TestCase):
    def test_old_zero_start_checkpoint_without_new_key_still_resumes(self):
        cfg=copy.deepcopy(DEFAULTS)
        recipe=make_recipe(cfg,'large',3,'legacy-route',19.)
        engine=SimMeasurements(cfg,delay=0)
        with tempfile.TemporaryDirectory() as name:
            def stop(kind,payload):
                if kind=='point' and payload['row']['point_index']==7: job.cancel.set()
            job=TestJob(engine,'hall',recipe,Path(name),stop)
            job.run()
            self.assertEqual(job.state,'stopped')
            raw=Path(name)/'原始数据';meta=json.loads((raw/'config.json').read_text(encoding='utf-8'))
            meta['config'].pop(KEY)
            (raw/'config.json').write_text(json.dumps(meta),encoding='utf-8')
            loaded=load_resume(raw,config=dict(meta['config'],**{KEY:'zero'}),simulated=True)
            self.assertEqual(loaded.completed,7)
            with self.assertRaisesRegex(DynamicResumeError,'起始端'):
                load_resume(raw,config=dict(meta['config'],**{KEY:'end'}),simulated=True)

    def test_zero_and_endpoint_results_match_for_large_medium_small_both_travel_signs(self):
        for profile,motor,travel in [('large',3,19.),('medium',2,16.95),('small',1,12.4)]:
            for end in (travel,-travel):
                summaries=[]
                for mode in ('zero','end'):
                    with tempfile.TemporaryDirectory() as name:
                        cfg=copy.deepcopy(DEFAULTS)
                        cfg.setdefault('production',{})[KEY]=mode
                        recipe=make_recipe(cfg,profile,motor,'route-fit',end)
                        engine=SimMeasurements(cfg,delay=0)
                        job=TestJob(engine,'hall',recipe,Path(name),lambda *_:None)
                        with patch('prod_report.plot_result'):
                            job.run()
                        self.assertEqual(job.state,'completed',job.error)
                        self.assertTrue(job.result['hall_fitted'],job.result['summary'])
                        self.assertTrue(job.result['sampling_coverage']['sufficient'])
                        self.assertEqual(engine.position,0. if mode=='zero' else end)
                        self.assertEqual(job.result[KEY],mode)
                        force=read_csv(Path(name)/'原始数据/force_points.csv')
                        self.assertEqual(force[0]['direction'],'return' if mode=='end' else 'outbound')
                        self.assertEqual(force[-1]['direction'],'outbound' if mode=='end' else 'return')
                        summaries.append(job.result)
                self.assertEqual(summaries[0]['position_lut'], summaries[1]['position_lut'])
                for first,second in zip(summaries[0]['force']['pairs'],summaries[1]['force']['pairs']):
                    # Source point indices intentionally change with acquisition
                    # order; force signs and values in workpiece coordinates do not.
                    for key in ('target_stroke_mm','status','forward_force_N','return_force_N',
                                'cogging_force_N','friction_force_N'):
                        self.assertEqual(first[key],second[key])


class RealRouteWorkflowTests(unittest.TestCase):
    def test_endpoint_mode_positions_before_capture_without_resetting_coordinate_bounds(self):
        from bench_hall_position import source_profile
        config_data=copy.deepcopy(DEFAULTS)
        config_data.setdefault('production',{})[KEY]='end'
        recipe=make_recipe(config_data,'large',3,'real-route-spy',-19.)
        profile=source_profile(3,False)
        bench=MagicMock(reference_mm=1000.,axis_sign=1)
        bench.mechanics.return_value=MECHANICS
        bench.prepare_motion.return_value=(MECHANICS,1.02)
        bench.last_start_stop_adjustment={}
        can=MagicMock()
        bench.position_datum=dict(node=3, reference_mm=1000., axis_sign=1, datum=0x4C550001, zero_rad=0.)
        can.position_info.return_value=dict(datum=0x4C550001, zero_rad=0.)
        can.read_hall_parameters.return_value=([profile.sin_offset,profile.cos_offset,
                                               profile.sin_amplitude,profile.cos_amplitude],1)
        can.hall_history.return_value=[object()]
        engine=RealMeasurements(config_data,bench,can)
        capture=MagicMock(state='completed',force_rows=[])
        with tempfile.TemporaryDirectory() as name:
            job=TestJob(engine,'hall',recipe,Path(name),lambda *_:None)
            with patch.object(engine,'_move') as move, patch('bench_hall_position.SourceHallPosition'), \
                 patch('bench_force_response.capture_force_response') as response_context, \
                 patch('prod_motion_origin.motion_origin',return_value={'motor_pulse':0}), \
                 patch('bench_travel.stable_scale',return_value=scale(-19.)), \
                 patch('prod_dynamic_sampling.measure_capacity',return_value={'maximum_speed_mm_s':3.}), \
                 patch('prod_dynamic_sampling.save_report'), \
                 patch('prod_dynamic_capture.DynamicCombinedCapture',return_value=capture) as factory, \
                 patch('prod_workflow.combined_result',return_value={}):
                response_context.return_value.__enter__.return_value = dict(filter_active=1, rate_raw=640)
                engine._hall(job)
            self.assertEqual(move.call_args.args[1],-19.)
            saved=factory.call_args.args[2]
            self.assertEqual((saved['start_mm'],saved['end_mm']),(0.,-19.))
            self.assertEqual(saved[KEY],'end')
            self.assertEqual(saved['confirmed_start_mm'],-19.)
            self.assertEqual(saved['scale_reference_mm'],1000.)
            self.assertEqual(saved['coordinate_sign'],1)
            self.assertEqual(saved['force_response'],dict(version=1,filter=1,rate_raw=640,
                timestamp_policy='continuous_wire_midpoint_v1'))


class RouteUITests(unittest.TestCase):
    def setUp(self):
        self.fixture=ui_fixture.SequencePowerConsentTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.app=self.fixture.app
        self.app.dynamic_speed_var.set('1')
        self.assertTrue(self.app.apply_dynamic_speed())

    def select(self,mode):
        self.app.dynamic_start_var.set(LABELS[mode])
        return self.app.apply_dynamic_start()

    def test_selection_is_scoped_and_busy_blocks_changes(self):
        app=self.app
        app.sequence_power.set(True)
        reference=app.bench.reference_mm
        before=copy.deepcopy(app.config_data)
        self.assertTrue(self.select('end'))
        expected=copy.deepcopy(before);expected.setdefault('production',{})[KEY]='end'
        self.assertEqual(app.config_data,expected)
        self.assertEqual(app.bench.reference_mm,reference)
        self.assertTrue(app.sequence_power.get())
        self.assertIn('另一端 → 零点 → 另一端',app.views['hall']['recipe'].get())
        with patch.object(app,'busy',True):
            app._sync_dynamic_speed_controls()
            self.assertEqual(str(app.dynamic_start_choice.cget('state')),'disabled')
            self.assertFalse(self.select('zero'))
        self.assertEqual(app.recipe()['settings'][KEY],'end')
        self.assertEqual(app.dynamic_start_var.get(),LABELS['end'])

    def test_real_selection_saves_only_after_success_and_rolls_back_on_failure(self):
        app=self.app
        with patch.object(app,'simulate',False),patch('prod_dynamic_speed_ui.save_config') as save:
            self.assertTrue(self.select('end'))
            self.assertEqual(save.call_args.args[0]['production'][KEY],'end')
            save.side_effect=OSError('disk unavailable')
            self.assertFalse(self.select('zero'))
            self.assertEqual(app.recipe()['settings'][KEY],'end')
            self.assertEqual(app.dynamic_start_var.get(),LABELS['end'])

    def test_end_start_runs_from_ui_and_comparison_keeps_modes_separate(self):
        app=self.app;app.sequence_power.set(True)
        for mode in ('zero','end'):
            self.assertTrue(self.select(mode))
            app.sequence_remeasure_buttons['hall'].invoke()
            self.fixture.finish()
            record=app.session.data['measurements']['hall']
            raw=app.session.folder/record['folder']/'原始数据'
            captured=json.loads((raw/'config.json').read_text(encoding='utf-8'))['config']
            self.assertEqual(captured[KEY],mode)
            self.assertEqual(app.engine.position,0. if mode=='zero' else app.recipe()['end_mm'])
            self.assertTrue(record['result']['hall_fitted'])
        for mode in ('zero','end'):
            self.assertTrue(self.select(mode))
            runs=collect_runs(app.session.folder,app.recipe(),True)
            self.assertEqual([r['requested_mm_s'] for r in runs], [1.])
            self.assertEqual({r[KEY] for r in runs},{mode})
            self.assertFalse(any(r.get('sweep_id') for r in runs))
            self.assertTrue(app.views['hall']['force_chart'].series)
            self.assertTrue(app.views['hall']['force_chart'].include_zero)


if __name__=='__main__':
    unittest.main()
