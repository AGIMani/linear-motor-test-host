"""Offline checks: no host 80 C stop, with fresh telemetry and other guards."""
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_alignment_session import AlignmentSession, AlignmentTemperatureGate, TEMPERATURE_LIMIT_C
from prod_scale_alignment import alignment_defaults, ALIGNMENT_CURRENT_LIMIT_A
from prod_elec_alignment import ALIGNMENT_DEFAULTS
from bench_elec_alignment import AlignmentRun, validate_alignment_config
from bench_elec_scale import ScaleAngleRun, make_config, vector_ccr, window_point
from bench_phase_pwm import PwmHallRun, PwmSample
from bench_rs485 import Reading


def pwm(temperature=95., t=100., seq=1):
    return PwmSample(t=t,host_s=t+1000.,command_seq=1,sample_seq=seq,
        active=1,position_loop=0,current_loop=0,off_mask=0,ccr=vector_ccr(0,3800),
        ia_raw=1000,ib_raw=0,hall_sin=2048,hall_cos=2048,temperature_C=temperature,
        a_per_count=.001,fault_flags=0,device_ms=seq,watchdog_ms=500,period=4199,raw_hex='')


def scale(t=100., seq=1):
    return Reading(role='scale',seq=seq,t=t,host_s=t+1000.,request_host_s=t+1000.,
        receive_host_s=t+1000.,raw=10000,value=10.,unit='mm',raw_hex='',request_hex='',
        absolute_mm=10.)


class TemperatureGateTests(unittest.TestCase):
    def test_temperature_above_80_is_displayed_without_cooling_lock(self):
        self.assertIsNone(TEMPERATURE_LIMIT_C)
        gate = AlignmentTemperatureGate()
        for temperature in (79.9,80.,95.,120.):
            with self.subTest(temperature=temperature):
                gate.observe(pwm(temperature))
                ready, message = gate.status(now=100.)
                self.assertTrue(ready)
                self.assertIn(f'{temperature:.1f}',message)
                self.assertNotIn('冷却锁定',message)
                with patch('prod_alignment_session.time.monotonic',return_value=100.):
                    gate.require_ready()
        self.assertIsNone(AlignmentSession().metadata()['temperature_limit_C'])
        json.dumps(AlignmentSession().metadata(),allow_nan=False)

    def test_missing_nonfinite_stale_and_stalled_adc_still_block(self):
        gate = AlignmentTemperatureGate()
        self.assertFalse(gate.status(now=100.)[0])
        for temperature in (math.nan,math.inf,-math.inf):
            gate.observe(pwm(temperature))
            self.assertFalse(gate.status(now=100.)[0])
        gate.reset_readback();gate.observe(pwm())
        self.assertFalse(gate.status(now=100.5)[0])
        gate.observe(pwm(t=100.5,seq=1))  # Transport fresh, ADC sequence frozen.
        self.assertFalse(gate.status(now=100.5)[0])
        gate.observe(pwm(t=100.5,seq=2))
        self.assertTrue(gate.status(now=100.5)[0])

    def test_explicit_legacy_temperature_limit_still_works(self):
        gate = AlignmentTemperatureGate(temperature_limit_C=80.)
        gate.observe(pwm(80.))
        self.assertFalse(gate.status(now=100.)[0])
        self.assertIn('冷却锁定',gate.status(now=100.)[1])
        gate.observe(pwm(79.9,t=100.1,seq=2))
        self.assertTrue(gate.status(now=100.1)[0])
        for limit in (math.nan,math.inf,-1.):
            with self.assertRaises(ValueError):AlignmentTemperatureGate(limit)


class AlignmentRunTemperatureTests(unittest.TestCase):
    def run_fixture(self):
        c = alignment_defaults('medium',2)
        service = NS(snapshot=lambda:({'scale':scale()},{}))
        run = ScaleAngleRun(None,None,service,c,0.,Path(tempfile.gettempdir()),threading.Event())
        run.latest,run.adc_changed_at = pwm(),100.
        run.manual_override = vector_ccr(0,c['pwm'])
        run.power_active = True
        return run

    def test_production_profiles_disable_only_temperature_limit(self):
        for profile,node in (('large',3),('medium',2),('small',1)):
            with self.subTest(profile=profile):
                c = alignment_defaults(profile,node)
                self.assertIsNone(c['temperature_limit_C'])
                self.assertEqual(c['current_limit_A'],ALIGNMENT_CURRENT_LIMIT_A[profile])
                self.assertEqual(c['timeout_s'],2.5)
                self.assertEqual(c['freshness_s'],.3)
                json.dumps(c,allow_nan=False)
                self.assertIsNone(make_config(node,**{k:v for k,v in c.items() if k!='node'})['temperature_limit_C'])

    def test_explicit_tool_limits_and_unrelated_config_guards_remain(self):
        self.assertEqual(make_config(2)['temperature_limit_C'],80.)
        self.assertEqual(make_config(2,temperature_limit_C=95.)['temperature_limit_C'],95.)
        for kwargs in (dict(temperature_limit_C=math.nan),dict(current_limit_A=5.1),dict(freshness_s=.5)):
            with self.subTest(kwargs=kwargs),self.assertRaises(ValueError):make_config(2,**kwargs)

    @patch('bench_elec_scale.time.monotonic',return_value=100.)
    def test_hot_telemetry_passes_sampling_and_on_command_precheck(self,_clock):
        run = self.run_fixture()
        run.check(run.latest)
        with patch.object(PwmHallRun,'send',return_value='sent') as transport:
            self.assertEqual(run.send(1),'sent')
            transport.assert_called_once_with(1,True)
        self.assertTrue(run.excitation_attempted)

    @patch('bench_elec_scale.time.monotonic',return_value=100.)
    def test_current_driver_fault_and_stale_telemetry_still_stop(self,_clock):
        run = self.run_fixture()
        for bad in (replace(pwm(),ia_raw=4501),replace(pwm(),fault_flags=2),
                    replace(pwm(),fault_flags=8),replace(pwm(),t=99.),
                    replace(pwm(),temperature_C=math.nan),replace(pwm(),current_loop=1)):
            with self.subTest(sample=bad),self.assertRaises(RuntimeError):run.check(bad)
        run.adc_changed_at=99.
        with self.assertRaisesRegex(RuntimeError,'ADC序号'):run.check(pwm())

    @patch('bench_elec_scale.time.monotonic',return_value=100.)
    def test_invalid_temperature_cannot_enable_output_but_off_remains_available(self,_clock):
        run = self.run_fixture();run.latest=replace(pwm(),temperature_C=math.nan)
        with patch.object(PwmHallRun,'send',return_value='sent') as transport:
            with self.assertRaisesRegex(RuntimeError,'板温读数无效'):run.send(1)
            transport.assert_not_called()
            self.assertEqual(run.send(0),'sent')
            self.assertEqual(run.send(2),'sent')

    def window_fixture(self):
        c=alignment_defaults('medium',2)
        times=[100.+i*.05 for i in range(7)]
        return c,[pwm(95.+i*.25,t,i+1) for i,t in enumerate(times)], [scale(t,i+1) for i,t in enumerate(times)]

    def test_high_temperature_is_retained_in_valid_window_result(self):
        c,ps,ss=self.window_fixture()
        row=window_point(ps,ss,0.,c,100.,100.3)
        self.assertTrue(row['valid'])
        self.assertEqual(row['temperature_max_C'],96.5)
        self.assertEqual(row['pwm_samples'],7)

    def test_window_still_rejects_nonfinite_temperature_faults_and_explicit_limits(self):
        for defect in ('nan','fault','current','limit'):
            c,ps,ss=self.window_fixture()
            if defect=='nan':ps[3]=replace(ps[3],temperature_C=math.nan)
            elif defect=='fault':ps[3]=replace(ps[3],fault_flags=8)
            elif defect=='current':ps[3]=replace(ps[3],ia_raw=4501)
            else:c['temperature_limit_C']=80.
            with self.subTest(defect=defect),self.assertRaises(ValueError):
                window_point(ps,ss,0.,c,100.,100.3)

    @patch('bench_elec_scale.time.monotonic',return_value=100.)
    def test_legacy_alignment_path_accepts_none_limit_without_type_error(self,_clock):
        c=dict(ALIGNMENT_DEFAULTS,node=3,motor_size='L',profile={'motor_size':'L'},
               hall_params=[2048.,2048.,500.,500.],directions=('angle_0',),current_levels=None)
        self.assertIsNone(c['temperature_limit_C'])
        validate_alignment_config(c)
        run=AlignmentRun(None,None,c,Path(tempfile.gettempdir()))
        run.temperature_gate=AlignmentTemperatureGate()
        run.adc_changed_at=100.;run.power_active=True
        run.check(pwm())
        with self.assertRaises(RuntimeError):run.check(replace(pwm(),fault_flags=2))


if __name__=='__main__':unittest.main()
