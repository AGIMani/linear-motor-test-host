"""Offline checks for full CCR sweeps with independent 5/5/4 A protection."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_phase_pwm import PwmHallRun, PwmSample, phase_ccr, validate_config
from prod_phase_hall import phase_hall_defaults, SimPhaseHallJob
from prod_phase_checkpoint import PhaseHallCheckpoint, capture_config

LIMITS = {'large': 5., 'medium': 5., 'small': 4.}


def sample(current, phase=1, sign=1):
    counts = round(current/.001)
    return PwmSample(t=100., host_s=1000., command_seq=1, sample_seq=1,
        active=1, position_loop=0, current_loop=0, off_mask=0,
        ccr=phase_ccr(phase, sign*3500), ia_raw=counts if phase==1 else 0,
        ib_raw=counts if phase==2 else 0, hall_sin=2048, hall_cos=2048,
        temperature_C=30., a_per_count=.001, fault_flags=0, device_ms=1,
        watchdog_ms=500, period=4199, raw_hex='')


class CurrentLimitTests(unittest.TestCase):
    @patch('bench_phase_pwm.time.monotonic', return_value=100.)
    def test_only_fresh_driver_fault_records_a_hardware_stop(self, _clock):
        run = self.make_run('medium')
        run.stage = 'enable_zero_pwm'
        off = replace(sample(0), active=0, off_mask=3, ccr=(0,0,0,0), fault_flags=8)
        with self.assertRaisesRegex(RuntimeError, '过期'):
            run.check(replace(off, t=98.))
        self.assertIsNone(run.drive_fault)
        with self.assertRaisesRegex(RuntimeError, '驱动故障/关闭'):
            run.check(off)
        stage, snapshot = run.drive_fault
        self.assertEqual((stage, snapshot['fault_flags'], snapshot['off_mask']), ('enable_zero_pwm', 8, 3))

    def make_run(self, profile):
        cfg, _ = phase_hall_defaults(profile, node=3)
        run = PwmHallRun(None, None, cfg, Path(tempfile.gettempdir()), positioner=Mock())
        run.adc_changed_at=100.
        run.power_active=True
        return run

    def test_all_profiles_use_full_ccr_sweep_with_separate_stop_limits(self):
        for profile, limit in LIMITS.items():
            with self.subTest(profile=profile):
                cfg, meta = phase_hall_defaults(profile, node=3)
                validate_config(cfg)
                self.assertEqual(cfg['current_limit_A'], limit)
                self.assertEqual(cfg['ccr_scan']['endpoint_mode'], 'pwm_limit')
                self.assertNotIn('max_abs_current_A', cfg['ccr_scan'])
                self.assertEqual(meta['current_limit_A'], limit)
                self.assertEqual(meta['ccr_scan'], cfg['ccr_scan'])
                self.assertEqual(cfg['ccr_scan']['step_ccr'], 700)
                self.assertEqual(cfg['position_stability_mm'], .1)
                self.assertEqual(capture_config(cfg)['current_limit_A'], limit)
                self.assertEqual(self.make_run(profile).config['current_limit_A'], limit)

    def test_invalid_scan_modes_fixed_current_boundary_and_excess_stop_limit_are_rejected(self):
        for profile in LIMITS:
            cfg, _ = phase_hall_defaults(profile, node=3)
            for key in ('scan', 'mode', 'stop'):
                bad = copy.deepcopy(cfg)
                if key=='scan':bad['ccr_scan']['max_abs_current_A'] = 3.
                elif key=='mode':bad['ccr_scan']['endpoint_mode']='unknown'
                else:bad['current_limit_A']=5.01
                with self.subTest(profile=profile, key=key), self.assertRaises(ValueError):
                    validate_config(bad)
        cfg, _ = phase_hall_defaults('large', node=3)
        with self.assertRaises(ValueError):validate_config(cfg, current_limit_max_A=4.)

    @patch('bench_phase_pwm.time.monotonic', return_value=100.)
    def test_both_phases_and_polarities_stop_only_above_requested_threshold(self, _clock):
        for profile, limit in LIMITS.items():
            run = self.make_run(profile)
            for phase in (1, 2):
                for sign in (-1, 1):
                    with self.subTest(profile=profile, phase=phase, sign=sign):
                        run.check(sample(limit-.001, phase, sign))
                        run.check(sample(limit, phase, sign))
                        with self.assertRaisesRegex(RuntimeError, f'停止阈值 {limit:g} A'):
                            run.check(sample(limit+.001, phase, sign))

    @patch('bench_phase_pwm.time.monotonic', return_value=100.)
    def test_reported_small_motor_2_508_amp_case_passes_new_guard(self, _clock):
        run = self.make_run('small')
        run.check(sample(2.508))
        self.assertEqual(run._ccr_scan_endpoint(4000, 'positive_out', 2.508), '')

    @patch('bench_phase_pwm.time.monotonic', return_value=100.)
    def test_scanner_reaches_both_ccr_extremes_even_if_current_plateaus_at_stop_limit(self, _clock):
        for profile, limit in LIMITS.items():
            for phase in (1, 2):
                with self.subTest(profile=profile, phase=phase):
                    run=self.make_run(profile)
                    run.phase=phase
                    calls=[]
                    def point(delta, segment):
                        # A reaches the stop limit at CCR 2000; B has a smaller
                        # plateau. Neither is a preset scan endpoint.
                        current=limit*(1. if phase==1 else .6)*min(abs(delta)/2000.,1.)
                        run.check(sample(current, phase, 1 if delta>=0 else -1))
                        measured=current*(1 if delta>=0 else -1)
                        reason=run._ccr_scan_endpoint(delta,segment,measured)
                        calls.append((delta,segment,reason))
                        return {'scan_segment_end': bool(reason)}
                    run.ccr_scan_point=point
                    run._scan_phase()
                    for sign,prefix in ((1,'positive'),(-1,'negative')):
                        out=[d for d,s,_ in calls if s==prefix+'_out']
                        back=[d for d,s,_ in calls if s==prefix+'_return']
                        self.assertEqual(out,[sign*d for d in [700,1400,2100,2800,3500,4199]])
                        self.assertEqual(back,[sign*d for d in [3500,2800,2100,1400,700,0]])
                        self.assertIn((sign*4199,prefix+'_out','pwm_limit'),calls)
                        self.assertFalse(any(reason=='current_limit' for _,_,reason in calls))

    @patch('bench_phase_pwm.time.monotonic', return_value=100.)
    def test_stale_feedback_board_fault_and_cancellation_still_abort(self, _clock):
        run=self.make_run('large')
        with self.assertRaisesRegex(RuntimeError,'过期'):run.check(replace(sample(1.),t=99.))
        with self.assertRaisesRegex(RuntimeError,'PWM模式异常'):
            run.check(replace(sample(1.),position_loop=1))
        run.cancel.set()
        with self.assertRaises(InterruptedError):run.check(sample(1.))

    def test_simulated_scan_exports_and_resumes_with_new_limits(self):
        for profile in LIMITS:
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as tmp:
                cfg,meta=phase_hall_defaults(profile,node=3)
                cfg['positions_mm']=meta['positions_mm']=[0.]
                context={'reference_mm':0.,'axis_sign':1}
                checkpoint=PhaseHallCheckpoint(tmp,cfg,meta,context,simulated=True)
                job=SimPhaseHallJob(cfg,tmp,lambda *_:None,profile_meta=meta,checkpoint=checkpoint)
                job.cancel=NS(is_set=lambda:False,wait=lambda _:False)
                with patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
                    job.run()
                self.assertEqual(job.state,'completed',job.error)
                self.assertIn('每700 CCR记录',job.result['summary'])
                self.assertEqual(checkpoint.next_position,2)
                resumed=PhaseHallCheckpoint(tmp,cfg,meta,context,simulated=True,resume=True)
                self.assertEqual(resumed.rows,checkpoint.rows)
                self.assertEqual({r['phase'] for r in resumed.rows},{'A','B'})
                endpoints=[r for r in resumed.rows if r['scan_endpoint_reason']=='pwm_limit']
                self.assertEqual(len(endpoints),4)
                self.assertEqual({r['target_ccr'] for r in endpoints},{-4199,4199})
                self.assertTrue(all(0<abs(r['measured_A'])<LIMITS[profile] for r in endpoints))
                bad=copy.deepcopy(resumed.rows)
                endpoint=next(r for r in bad if r['scan_endpoint_reason']=='pwm_limit')
                endpoint['scan_endpoint_reason']='current_limit'
                with self.assertRaisesRegex(ValueError,'电流端点不能代替'):
                    resumed.validate_position(1,bad)
                # A complete position must include the final 3500 -> 4199 step.
                bad=copy.deepcopy(resumed.rows)
                bad=[r for r in bad if not (r['phase']=='A' and r['scan_segment']=='positive_out' and r['target_ccr']==4199)]
                endpoint=next(r for r in bad if r['phase']=='A' and r['scan_segment']=='positive_out' and r['target_ccr']==3500)
                endpoint.update(scan_endpoint_reason='pwm_limit',scan_segment_end=True)
                with self.assertRaisesRegex(ValueError,'尚未达到4199'):
                    resumed.validate_position(1,bad)

    def test_previous_scan_settings_are_not_silently_reused(self):
        for profile, old_scan, old_stop in (('large',3.,4.),('medium',2.5,4.),('small',2.,2.5),('large',None,5.)):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as tmp:
                cfg,meta=phase_hall_defaults(profile,node=3)
                old_cfg,old_meta=copy.deepcopy(cfg),copy.deepcopy(meta)
                old_cfg['current_limit_A']=old_meta['current_limit_A']=old_stop
                old_cfg['ccr_scan']['step_ccr']=old_meta['ccr_scan']['step_ccr']=500
                if old_scan is not None:
                    old_cfg['ccr_scan'].pop('endpoint_mode')
                    old_meta['ccr_scan'].pop('endpoint_mode')
                    old_cfg['ccr_scan']['max_abs_current_A']=old_meta['ccr_scan']['max_abs_current_A']=old_scan
                context={'reference_mm':0.,'axis_sign':1}
                old=PhaseHallCheckpoint(tmp,old_cfg,old_meta,context)
                old.file.write_text(json.dumps(old.data),encoding='utf-8')
                before=old.file.read_bytes()
                with self.assertRaisesRegex(ValueError,'扫描参数与断点不一致'):
                    PhaseHallCheckpoint(tmp,cfg,meta,context,resume=True)
                self.assertEqual(old.file.read_bytes(),before)

    def test_legacy_current_boundary_remains_readable_without_changing_new_defaults(self):
        cfg,_=phase_hall_defaults('large',node=3)
        cfg['ccr_scan'].pop('endpoint_mode')
        cfg['ccr_scan']['max_abs_current_A']=3.
        cfg['current_limit_A']=4.
        validate_config(cfg)
        run=PwmHallRun(None,None,cfg,Path(tempfile.gettempdir()),positioner=Mock())
        self.assertEqual(run._ccr_scan_endpoint(2000,'positive_out',3.),'current_limit')
        cfg['ccr_scan']['max_abs_current_A']=4.01
        with self.assertRaisesRegex(ValueError,'不能超过'):validate_config(cfg)

    def test_report_describes_measured_endpoint_current(self):
        from prod_report import all_sampled_points_html
        cfg,_=phase_hall_defaults('large',node=3)
        html=all_sampled_points_html({'config':cfg,'fits':[]})
        self.assertIn('±4199',html)
        self.assertIn('700 CCR',html)
        self.assertIn('以端点实测值为准',html)
        self.assertNotIn('达到电流扫描边界',html)

    def test_phase_hall_keeps_sin_cos_and_maps_a_to_drv1_sin_b_to_drv2_cos(self):
        from bench_phase_hall_plot import _coupling_panels
        from prod_phase_hall import nine_point_fit
        self.assertEqual(phase_ccr(1, 1400)[:2], (2799, 1399))
        self.assertEqual(phase_ccr(1, 1400)[2:], (0, 0))
        self.assertEqual(phase_ccr(2, 1400)[:2], (0, 0))
        self.assertEqual(phase_ccr(2, 1400)[2:], (1399, 2799))
        with tempfile.TemporaryDirectory() as tmp:
            cfg, _ = phase_hall_defaults('large', node=3)
            run = PwmHallRun(None, None, cfg, Path(tmp), positioner=Mock(point_metadata=lambda: {}))
            samples = [replace(sample(1., phase=1), sample_seq=i+1, hall_sin=1900+i, hall_cos=2300+2*i)
                       for i in range(5)]
            row = run._record_point(samples, 'increase')
            self.assertAlmostEqual(row['hall_sin'], 1902.)
            self.assertAlmostEqual(row['hall_cos'], 2304.)
        panels = _coupling_panels()
        self.assertEqual(panels[:2], (
            ('A', 'hall_sin', 'A相 → Hall Sin（主耦合）'),
            ('B', 'hall_cos', 'B相 → Hall Cos（主耦合）'),
        ))
        self.assertEqual(nine_point_fit([], ccr_scan=True)['channels'], {'A': 'hall_sin', 'B': 'hall_cos'})


if __name__=='__main__':
    unittest.main(verbosity=2)
