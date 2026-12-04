"""Position-paired live curves use passive samples while the actual leg is still in progress."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP / 'tools')]
from prod_kb_sweep import _KbSweepMotion
from prod_vector_view import accept_kb_curve, paint_kb_curve


class KbLiveCurveTests(unittest.TestCase):
    def test_each_leg_draws_before_arrival_and_agrees_with_recorded_rows(self):
        clock = SimpleNamespace(now=10.)
        buffers = {'scale': [], 'stepper': [], 'force': [], 'can': []}
        cfg = dict(start_mm=0., end_mm=-3., actual_speed_mm_s=3., speed_tolerance=.2,
                   pair_gap_s=.08, velocity_window_s=.12, scale_reference_mm=100., scale_coordinate_sign=1,
                   a_per_count=.01, current_zero_limit_A=.12, iq_A=1.)
        chart = Mock()
        view = {'chart': chart, 'angle_view_mode': 'angle'}
        receipts = []
        motion = _KbSweepMotion.__new__(_KbSweepMotion)
        motion.cfg = cfg
        motion.can = SimpleNamespace(history=lambda: list(buffers['can']), latest_pwm_snapshot=lambda: None,
                                     disable_for_ota=Mock())
        motion.service = SimpleNamespace(raw_readings_window=lambda role, a, b:
                                         [s for s in buffers[role] if a <= s.t <= b])
        motion.write_rows = Mock()
        motion.baseline = {}
        runner = motion.runner = SimpleNamespace(mechanics=SimpleNamespace(
            direction=1, mm_per_rev=1., pulses_per_rev=1000), wait=Mock())
        started = []

        def enter(event):
            started.append(event)
            accept_kb_curve(view, event)
            paint_kb_curve(view)
            if event['leg'] == 'forward':
                self.assertEqual(view['kb_preview']['curves'], {'forward': [], 'reverse': []})

        def arrive(target, on_shortfall=None):
            if on_shortfall is None:
                return
            event = started[-1]
            leg, angle = event['leg'], event['b_deg']
            iq = 0. if angle is None else cfg['iq_A']
            x0 = cfg['start_mm'] if leg == 'forward' else cfg['end_mm']
            velocity = target - x0
            began = clock.now
            checkpoints = []
            for i in range(101):
                t = began + i * .01
                x = x0 + i * .01 * velocity
                clock.now = t
                buffers['scale'].append(SimpleNamespace(t=t, seq=i, value=x, absolute_mm=x+100,
                                                        reference_mm=100., coordinate_sign=1, accepted=True))
                buffers['stepper'].append(SimpleNamespace(t=t, seq=i, position=x*1000, state=3, alarm=0,
                                                          speed_rps=velocity))
                buffers['can'].append(SimpleNamespace(t=t, packet=dict(telemetry_format='TLM3',
                    id_meas=0., iq_meas=iq*100, iq_ref=iq*100, pos_act=x, mcu_temperature_c=40.)))
                if 25 <= i < 95:
                    tf = t+.004
                    xf = x0+(tf-began)*velocity
                    raw = (.5 if leg == 'forward' else 2.)+xf*.2+(0. if angle is None else -6.)
                    buffers['force'].append(SimpleNamespace(t=tf, seq=i, host_s=tf, raw=raw, value=raw, unit='N'))
                if i in (42, 65, 90):
                    if i == 65 and angle == 153. and leg == 'forward':
                        # Delay the latest CAN frames while new force readings are already in memory.
                        recent = buffers['can'][-12:]
                        del buffers['can'][-12:]
                        paint_kb_curve(view)
                        pending = len(view['kb_preview']['curves'][leg])
                        self.assertEqual(event['reader'].read(), [])
                        buffers['can'].extend(recent)
                        paint_kb_curve(view)
                        self.assertGreater(len(view['kb_preview']['curves'][leg]), pending)
                    paint_kb_curve(view)
                    state = view['kb_preview']
                    checkpoints.append(len(state['curves'][leg]))
                    before = list(state['curves'][leg])
                    paint_kb_curve(view)
                    self.assertEqual(before, state['curves'][leg])
                    if leg == 'reverse':
                        self.assertGreater(len(state['curves']['forward']), 0)
                    if angle is not None:
                        self.assertTrue(all(abs(y+6.) < 1e-8 for _, y in before))
            self.assertTrue(0 < checkpoints[0] < checkpoints[1] < checkpoints[2], (event, checkpoints))
            receipts.append((angle, leg, tuple(checkpoints)))

        motion.on_curve = enter
        runner.arrive = arrive
        with patch('prod_kb_sweep.time.monotonic', side_effect=lambda: clock.now):
            for cycle, angle in enumerate((None, 153., 155.)):
                clock.now += 1.
                segs = motion.run_round_trip(cycle, '扫参', angle, powered=angle is not None, on_status=lambda _: None)
                paint_kb_curve(view)
                recorded = motion.read_segments(segs, None, angle, float(angle is not None), motion.baseline or None)
                for leg in ('forward', 'reverse'):
                    key = 'force_N' if angle is None else 'net_force_N'
                    expected = [(r['position_mm'], r[key]) for r in recorded[leg] if r['valid'] and r[key] is not None]
                    self.assertEqual(view['kb_preview']['curves'][leg], expected)
                if angle is None:
                    motion.baseline = {leg: sorted((r['position_mm'], r['force_N']) for r in rows if r['valid'])
                                       for leg, rows in recorded.items()}
                    self.assertIn('实测力', chart.set_series.call_args.kwargs['ylabel'])
                else:
                    self.assertIn('净推力', chart.set_series.call_args.kwargs['ylabel'])
        self.assertEqual(len(receipts), 6)
