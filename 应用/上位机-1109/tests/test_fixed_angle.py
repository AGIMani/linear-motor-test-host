"""Stationary bias selection, workpiece coordinates and the guarded production transport."""
from dataclasses import replace
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_fixed_angle import (COARSE, PERIOD_MM, TRIALS, analyze, difference, hall_position,
                             positions, read_fit, scan_offsets, settings, verify_datum)
from prod_position_lut import TAG, table_crc
from prod_fixed_angle_scan import bridge_vector
from prod_protocol import MotorCtrlClient
from prod_vector_scan import capture_vectors, vector_scan_config
from test_vector_scan_transport import Bus, Clock, ImmediatePool, Mechanics, Service


def position_table():
    values = [5*i for i in range(-250, 251)]
    table = dict(first_index=-250, offset_um=values, step_mm=.1, zero_rad=.25, datum=TAG | 7)
    table['crc32'] = table_crc(table)
    return table


class FixedAngleTests(unittest.TestCase):
    def test_wrapped_negative_peak_at_fixed_period_in_signed_coordinates(self):
        for profile, period in PERIOD_MM.items():
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as tmp:
                plan = settings(dict(profile=profile), position_table())
                config = dict(fixed_angle=plan, start_mm=0., end_mm=-15.4, min_prominence_N=.1)
                k = 360./period
                def measure(index, target, bias):
                    x = .83*target
                    peak = 358. if index % 2 else 2.
                    theta = (k*x+bias) % 360.
                    phi = math.radians(theta+90.)
                    base = 11. + .2*index + .1*bias
                    net = 1.5 - 4*math.cos(math.radians(bias-peak))
                    return dict(position_mm=x, scale_off_mm=target, force_off_N=base, force_on_N=base+net,
                                off_std_N=0., on_std_N=0., ia_A=.5*math.cos(phi), ib_A=.5*math.sin(phi),
                                current_A=.5, target_current_A=.5, command_elec_deg=theta)
                scan_offsets(positions(0., -15.4), measure, tmp, lambda _:None, Clock())
                fit = analyze(tmp, config)
                self.assertAlmostEqual(fit['slope_zeroed_deg_per_mm'], k, places=10)
                self.assertAlmostEqual(difference(fit['intercept_at_zero_deg']), 0., places=6)
                self.assertTrue(all(r['net_force_N'] < -2.4 and r['trial_offset_deg'] == 0
                                    for r in fit['points_detail']))
                self.assertLess(fit['points_detail'][-1]['theta_e_unwrapped_deg'], -300)
                self.assertEqual(fit['position_lut_crc32'], plan['position_lut']['crc32'])
                path=Path(tmp)/TRIALS
                original=path.read_text('utf-8-sig').splitlines()
                path.write_text('\n'.join(original[:-1]), encoding='utf-8-sig')
                self.assertFalse(read_fit(tmp, config)['valid'])
                # A complete but angle-independent set of net forces must also fail.
                with path.open('w',encoding='utf-8-sig', newline='') as out:
                    reader=csv.DictReader(original)
                    writer=csv.DictWriter(out, fieldnames=reader.fieldnames)
                    writer.writeheader()
                    for row in reader:
                        row['net_force_N']=-1.; row['force_on_N']=float(row['force_off_N'])-1.
                        writer.writerow(row)
                self.assertFalse(read_fit(tmp, config)['valid'])

    def test_compensated_coordinate_and_zero_proof(self):
        table=position_table()
        plan=settings(dict(profile='small'), table)
        packet=dict(telemetry_format='TLM3', hall_raw_position_mm=-2., pos_act=8., hall_zero_angle_rad=.25)
        self.assertEqual(hall_position(table, packet),(-2.,-2.1))
        proof=dict(datum=table['datum'], zero_rad=.25, node=2, reference_mm=1520., axis_sign=-1)
        verify_datum(plan,proof,dict(proof, crc32=0),2,1520.,-1)
        with self.assertRaises(ValueError):
            verify_datum(plan,proof,dict(proof,datum=TAG|8),2,1520.,-1)
        for key,value in [('telemetry_format','TLM2'),('hall_zero_angle_rad',0.),('hall_raw_position_mm',None)]:
            with self.assertRaises(ValueError):
                hall_position(table,dict(packet,**{key:value}))

    def test_arbitrary_direct_vector_wire_order(self):
        for a,b in [(0,800),(0,-800),(-120,75),(35,-62),(73,0)]:
            ccr=bridge_vector(a,b)
            self.assertEqual((ccr[0]-ccr[1],ccr[3]-ccr[2]),(a,b))


class StationaryService(Service):
    def fresh(self):
        old=len(self.histories['force'])
        super().fresh()
        if len(self.histories['force']) == old:
            return
        off=7.+.1*self.x
        a,b,c,d=self.client.ccr
        force=off
        if a!=b or c!=d:
            theta=math.degrees(math.atan2(d-c,a-b))-90.
            physical=360/13.2*(.84*self.x)+355.
            force+=1.-4.*math.cos(math.radians(theta-physical))
        self.histories['force'][-1]=replace(self.histories['force'][-1], value=force)

    def readings_since(self, role, seq):
        self.fresh()
        return self.histories[role][seq or 0:]


class ProductionTransportTests(unittest.TestCase):
    def run_bench(self, dest, cancel_at=None, bad_datum=False, checkpoint=None):
        clock=Clock(cancel_at)
        bus=Bus(clock,None,False,0.,None,6)
        service=StationaryService(clock,bus)
        motor=MotorCtrlClient(bus,6)
        mechanics=Mechanics(6,4000,1,-5,5,10)
        cfg=vector_scan_config(dict(nominal_pitch_mm=13.2, motor_id=6,start_mm=0.,end_mm=1.2),
                               dict(accel_rps2=100,decel_rps2=100,mechanics=vars(mechanics)))
        table=position_table()
        cfg.update(fixed_angle=settings(dict(profile='large'),table),pwm=800)
        proof=dict(datum=table['datum'],zero_rad=.25,reference_mm=10000.,axis_sign=1,node=6)
        bench=NS(service=service,reference_mm=10000.,axis_sign=1,mechanics=lambda:mechanics,position_datum=proof)
        def tlm():
            tick=int(clock.t*100)
            return NS(t=tick/100,seq=tick,packet=dict(telemetry_format='TLM3',hall_zero_angle_rad=.25,
                                                      hall_raw_position_mm=.8*service.x, pos_act=88.))
        can=NS(client=motor, motor_id=6, channel='0',check=lambda:None,latest_sample=tlm,
               position_info=lambda:dict(proof,datum=0 if bad_datum else proof['datum']),
               attach_pwm_receiver=lambda r:setattr(bus,'receiver',r),
               detach_pwm_receiver=lambda r:setattr(bus,'receiver',None))
        self.bus=bus
        with patch('time.monotonic',side_effect=lambda:clock.t),patch('time.sleep',clock.sleep), \
             patch('bench_force_angle.ThreadPoolExecutor',ImmediatePool):
            capture_vectors(bench,can,cfg,dest,clock,checkpoint=checkpoint)
        return cfg,service

    def test_transport_measures_negative_peak_and_moves_unpowered_between_stations(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest=Path(tmp)/'capture'
            cfg, service=self.run_bench(dest)
            fit=analyze(dest,cfg)
            self.assertLess(abs(difference(fit['intercept_at_zero_deg']-355.)),.7)
            for p in fit['points_detail']:
                self.assertAlmostEqual(p['position_mm'],.84*p['scale_off_mm'],places=4)
                self.assertLess(p['net_force_N'],-2.95)
            self.assertTrue(all(not any(ccr) for _,ccr,_ in service.moves[:-16]))
            self.assertEqual(len(service.moves[:-16]),3)
            self.assertFalse(self.bus.active)
            with (dest/TRIALS).open(encoding='utf-8-sig') as f:
                self.assertEqual(len(list(csv.DictReader(f))),len(positions(0.,1.2))*(len(COARSE)+10))

    def test_cancel_and_wrong_zero_do_not_leave_output_enabled(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest=Path(tmp)/'capture'
            with self.assertRaises(ValueError):
                self.run_bench(dest,bad_datum=True)
            self.assertEqual(self.bus.commands,[])
            with self.assertRaises(InterruptedError):
                self.run_bench(dest,cancel_at=105.)
            result=json.loads((dest/'result.json').read_text('utf8'))
            self.assertTrue(result['shutdown_confirmed'] and result['stop_confirmed'])
            self.assertFalse(self.bus.active)
