"""Physical synthetic round trips, gap integrity and phase identifiability."""
import copy
import math
from pathlib import Path
import sys
import unittest
import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from prod_force_alignment import auto_align_force, display_force_segments
from prod_analysis import STATUS_PAIRED, STATUS_OUTSIDE_COMMON


def waveform(x):
    return 3*math.sin(2*math.pi*x/3.7)+.8*math.sin(2*math.pi*x/8.3+.4)


def rows(delta=.6, sign=1, start='zero', func=waveform, return_gain=1.):
    targets = [sign*.3*k for k in range(1,64)]
    data = []
    order = ('outbound','return') if start=='zero' else ('return','outbound')
    for direction in order:
        for target in targets if direction=='outbound' else reversed(targets):
            forward = direction=='outbound'
            force = func(target+(delta/2 if forward else -delta/2))
            force = force*(1. if forward else return_gain)+(2. if forward else -2.)
            data.append(dict(point_index=len(data)+1, cycle=1, direction=direction,
                target_stroke_mm=round(target,9), position_mm=target, force_N=force,
                force_samples=1, valid_pair=True, step_mm=.3,
                acquisition_mode='continuous_position_trigger', capture_segment=0,
                force_seq=len(data)+100, error_reason=''))
    return data


class ForceAlignmentTests(unittest.TestCase):

    def test_display_draws_only_continuous_pairs_between_cropped_ends(self):
        force = auto_align_force(rows(.135, sign=-1))
        segments = display_force_segments(force)
        paired = [row for row in force['pairs'] if row['status'] == STATUS_PAIRED]
        self.assertEqual(segments, [paired])
        self.assertGreater(len(paired), 50)
        self.assertLess(len(paired), len(force['pairs']))
        for keep_row in (True, False):
            gap = copy.deepcopy(force)
            if keep_row:
                gap['pairs'][12]['status'] = '数据无效'
            else:
                del gap['pairs'][12]
            self.assertEqual(len(display_force_segments(gap)), 2)

    def test_display_respects_capture_segments_and_legacy_grid(self):
        positions = (-.9, -.6, -.3)
        pairs = [dict(status=STATUS_PAIRED, target_stroke_mm=x) for x in positions]
        self.assertEqual(display_force_segments({'pairs': pairs}), [pairs])
        for i, pair in enumerate(pairs):
            pair['interpolation_sources'] = dict(forward=[dict(point_index=i, capture_segment=int(i>0))])
        self.assertEqual(display_force_segments({'pairs': pairs}), [pairs[:1], pairs[1:]])
        static = [dict(status=STATUS_PAIRED, cycle=c, target_stroke_mm=x, forward_position_mm=x)
                  for c in (1, 2) for x in (0., 1., 2.)]
        self.assertEqual(display_force_segments({'pairs': static}), [static[:3], static[3:]])
    def test_known_positive_and_negative_shift_both_travel_signs_and_start_ends(self):
        for delta in (-.6,.6):
            for sign in (-1,1):
                for start in ('zero','end'):
                    with self.subTest(delta=delta, sign=sign, start=start):
                        result=auto_align_force(rows(delta,sign,start))
                        self.assertEqual(result['status'],'applied',result['reason'])
                        self.assertAlmostEqual(result['shift_mm'],delta,delta=.015)
                        self.assertAlmostEqual(result['outbound_shift_mm'],delta/2,delta=.01)
                        self.assertAlmostEqual(result['return_shift_mm'],-delta/2,delta=.01)
                        valid=[p for p in result['pairs'] if p['status']==STATUS_PAIRED]
                        self.assertGreater(len(valid),55)
                        for p in valid:
                            self.assertAlmostEqual(p['friction_force_N'],2.,delta=.025)
                            self.assertAlmostEqual(p['cogging_force_N'],waveform(p['aligned_position_mm']),delta=.025)

    def test_zero_shift_keeps_force_difference(self):
        result=auto_align_force(rows(0))
        self.assertEqual(result['status'],'no_shift')
        self.assertEqual(result['shift_mm'],0.)
        self.assertTrue(all(abs(p['friction_force_N']-2.)<1e-9 for p in result['pairs'] if p['status']==STATUS_PAIRED))

    def test_weak_whole_curve_accepts_ruler_positions_without_a_phase_estimate(self):
        from prod_roundtrip_delay import estimate_common_delay
        data = rows(0)
        for r in data:
            if r['direction'] == 'return':
                x = r['position_mm']
                r['force_N'] = waveform(x) * (.15 if x < 10.2 else 3.) - 2.
        original = copy.deepcopy(data)
        result = auto_align_force(data)
        self.assertEqual(data, original)
        self.assertEqual(result['status'], 'measured_position', result['reason'])
        self.assertLess(result['confidence']['after']['correlation'], .75)
        self.assertEqual([result[k] for k in ('shift_mm', 'outbound_shift_mm', 'return_shift_mm')], [0., 0., 0.])
        self.assertEqual(len(result['confidence']['measured_position']['windows']), 2)
        for p in result['pairs']:
            x = p['target_stroke_mm']
            self.assertEqual(p['status'], STATUS_PAIRED)
            self.assertAlmostEqual(p['forward_force_N'], waveform(x) + 2.)
            self.assertAlmostEqual(p['return_force_N'], waveform(x) * (.15 if x < 10.2 else 3.) - 2.)
        timing = estimate_common_delay(data, [], force_alignment=result)
        self.assertEqual(timing['status'], 'unreliable')
        self.assertEqual(timing['delay_s'], 0.)
        self.assertIsNone(timing['force_delay_s'])

        for r in data:
            if r['direction'] == 'return':
                r['position_mm'] += .17
        self.assertEqual(auto_align_force(data)['status'], 'unreliable')

        for r in original:
            if r['direction'] == 'return':
                r['force_N'] *= 1e-6
        self.assertEqual(auto_align_force(original)['status'], 'unreliable')

    def test_ruler_pairing_requires_both_halves_to_support_zero(self):
        data = rows(0)
        for r in data:
            if r['direction'] == 'return':
                x = r['position_mm']
                r['force_N'] = waveform(x) * (.15 if x < 9.6 else 3.) - 2.
        self.assertEqual(auto_align_force(data)['status'], 'unreliable')

    def test_constant_and_linear_curves_have_no_identifiable_phase(self):
        for func in (lambda x:4.,lambda x:.7*x):
            result=auto_align_force(rows(.6,func=func))
            self.assertEqual(result['status'],'no_shift',result['reason'])
            self.assertTrue(any(p['status']==STATUS_PAIRED for p in result['pairs']))

    def test_periodic_ambiguity_is_not_forcibly_aligned(self):
        result=auto_align_force(rows(.3,func=lambda x:math.sin(2*math.pi*x/1.2)))
        self.assertEqual(result['status'],'unreliable',result)
        self.assertEqual(result['shift_mm'],0.)
        self.assertTrue('不唯一' in result['reason'] or '边界' in result['reason'])

    def test_unrelated_noise_is_not_aligned(self):
        data=rows(0);rng=np.random.default_rng(1357)
        for r in data:r['force_N']=float(rng.normal(0,5))
        result=auto_align_force(data)
        self.assertEqual(result['status'],'unreliable')

    def test_search_bound_does_not_accept_boundary_optimum(self):
        result=auto_align_force(rows(1.4))
        self.assertEqual(result['status'],'unreliable')
        self.assertEqual(result['shift_mm'],0.)

    def test_input_is_unchanged_and_estimation_never_rescales_final_force(self):
        data=rows(.6,return_gain=1.7);before=copy.deepcopy(data)
        result=auto_align_force(data)
        self.assertEqual(result['status'],'applied')
        self.assertEqual(data,before)
        for p in result['pairs']:
            for prefix in ('forward','return'):
                sources=p['interpolation_sources'].get(prefix,[])
                if not sources:continue
                values=[float(s['force_N']) for s in sources]
                self.assertGreaterEqual(p[prefix+'_force_N'],min(values)-1e-12)
                self.assertLessEqual(p[prefix+'_force_N'],max(values)+1e-12)
                self.assertEqual(p[prefix+'_raw_force_N'],
                    next(r['force_N'] for r in data if r['direction']==('outbound' if prefix=='forward' else 'return')
                         and abs(r['target_stroke_mm']-p['target_stroke_mm'])<1e-6))

    def test_invalid_removed_index_gap_and_segment_boundaries_never_get_bridged(self):
        for mode in ('invalid','removed','index_gap','segment'):
            data=rows(.5)
            if mode=='invalid':
                data[30]['valid_pair']=False;data[30]['error_reason']='injected failure'
            elif mode=='removed':del data[30]
            elif mode=='index_gap':
                for row in data[31:63]:row['point_index']+=20
            else:
                for row in data[31:63]:row['capture_segment']=1
            result=auto_align_force(data)
            self.assertEqual(result['status'],'applied',(mode,result['reason']))
            saw_gap=False
            for p in result['pairs']:
                if 8.8<p['target_stroke_mm']<10.2 and p['status']!=STATUS_PAIRED:saw_gap=True
                for sources in p['interpolation_sources'].values():
                    self.assertTrue(all(s['point_index']!=31 for s in sources) if mode=='invalid' else True)
                    if len(sources)==2:
                        self.assertEqual(abs(int(sources[0]['point_index'])-int(sources[1]['point_index'])),1)
                        self.assertEqual(str(sources[0]['capture_segment']),str(sources[1]['capture_segment']))
                        self.assertAlmostEqual(abs(sources[0]['target_stroke_mm']-sources[1]['target_stroke_mm']),.3)
            self.assertTrue(saw_gap,mode)

    def test_no_shift_also_refuses_cross_segment_interpolation(self):
        data=rows(0)
        for row in data:
            row['position_mm']+=.06
            if row['target_stroke_mm']>9.3:row['capture_segment']=1
        result=auto_align_force(data)
        self.assertEqual(result['status'],'no_shift')
        p=next(p for p in result['pairs'] if abs(p['target_stroke_mm']-9.6)<1e-6)
        self.assertNotEqual(p['status'],STATUS_PAIRED)

    def test_shifted_edges_are_outside_common_never_extrapolated(self):
        result=auto_align_force(rows(.9))
        self.assertEqual(result['status'],'applied')
        self.assertGreaterEqual(sum(p['status']==STATUS_OUTSIDE_COMMON for p in result['pairs']),2)
        for p in result['pairs']:
            if p['status']!=STATUS_PAIRED:
                self.assertEqual(p['cogging_force_N'],'')
                self.assertEqual(p['friction_force_N'],'')

    def test_less_than_twelve_valid_points_cannot_estimate_phase(self):
        data=rows(.6)
        for row in data:
            if row['target_stroke_mm']>3.3:row['valid_pair']=False
        result=auto_align_force(data)
        self.assertEqual(result['status'],'unreliable')
        self.assertIn('12',result['reason'])


if __name__=='__main__':unittest.main()
