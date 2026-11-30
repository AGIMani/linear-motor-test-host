"""离线对向矢量测试，覆盖同位置取值、倍数、回绕、极性与质量拒绝。"""
from pathlib import Path
import math
import sys
import tempfile
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_force_angle_math import DEFAULTS
from prod_vector_analysis import ANGLES, LEGS, analyze_vector_scan, save_vector_analysis


def fixture(peak_sign=1, coordinate_sign=1):
    c = dict(DEFAULTS, nominal_period_mm=8., force_q_sign=1, peak_sign=peak_sign,
             scale_zero_absolute_mm=15000., scale_coordinate_sign=coordinate_sign)
    rows = []
    for index, angle in enumerate(ANGLES):
        for d, leg in enumerate(LEGS):
            scan_id = 2*index+d+1
            for step in range(251):
                # Noncoincident grids, direction-dependent friction, unequal
                # real currents at the two commands, and a sizeable DC tare.
                x = .052*(step if d == 0 else 250-step) + .0015*index + .009*d
                current = .42 + .07*math.cos(math.radians(angle)) + .018*d
                force = 8.+(.8 if not d else -.8) + 2*3.25*current*math.sin(math.radians(angle-45*x-13))
                rows.append(dict(kind='excited', valid=True, cruise=True, leg=leg,
                    scan_id=scan_id, command_deg=angle, point_index=step, position_mm=x*coordinate_sign,
                    absolute_position_mm=15000.+x, theta_i_deg=angle, current_A=current,
                    net_force_N=force, force_std_N=0.))
    return c, rows


class VectorAnalysisTests(unittest.TestCase):
    def test_opposite_lookup_measured_current_common_position_and_kt_factor(self):
        for sign in (1,-1):
            c, rows = fixture(peak_sign=sign, coordinate_sign=-1)
            result = analyze_vector_scan(rows,c,range(1,17))
            self.assertTrue(result['quality_valid'],result['error'])
            self.assertTrue(result['measurement_complete'])
            self.assertEqual(result['thrust_formula_version'], 2)
            self.assertEqual(result['thrust_fit']['thrust_formula_version'], 2)
            self.assertAlmostEqual(result['fit']['slope_zeroed_deg_per_mm'],-45.,delta=.005)
            points = result['thrust_points']
            self.assertEqual(len(points),8)
            self.assertEqual([p['opposite_deg'] for p in points],[180,225,270,315,0,45,90,135])
            for p in points:
                # The unchanged fixture produces 6.5 N/A and a common +8 N load.
                # Both signed readings are positive, including the reverse vector.
                self.assertGreater(min(p['peak_force_N'], p['opposite_force_N']), 0.)
                force_difference = abs(p['peak_force_N'] - p['opposite_force_N'])
                self.assertAlmostEqual(p['electromagnetic_force_N'], force_difference/2)
                self.assertAlmostEqual(p['kt_N_per_A'], force_difference/(2*p['mean_current_A']))
                self.assertAlmostEqual(p['kt_N_per_A'], 6.5, delta=.002)
                for d in p['legs']:
                    x = -p['position_mm']
                    i = d['peak_current_A']
                    angle = p['command_deg']
                    baseline = 8.+(.8 if d['leg']=='forward' else -.8)
                    expected = baseline+2*3.25*i*math.sin(math.radians(angle-45*x-13))
                    opposite = baseline+2*3.25*d['opposite_current_A']*math.sin(math.radians(angle+180-45*x-13))
                    self.assertAlmostEqual(d['peak_force_N'],expected,delta=.001)
                    self.assertAlmostEqual(d['opposite_force_N'],opposite,delta=.001)
            curve = result['thrust_fit']['curve']
            self.assertAlmostEqual(curve[0]['position_mm'],min(p['position_mm'] for p in points))
            self.assertAlmostEqual(curve[-1]['position_mm'],max(p['position_mm'] for p in points))

    def test_incomplete_return_invalidates_both_directions_of_angular_pair(self):
        c, rows = fixture()
        result = analyze_vector_scan(rows,c,range(1,16))
        self.assertFalse(result['quality_valid'])
        self.assertFalse(result['measurement_complete'])
        self.assertFalse(result['thrust_fit']['valid'])
        self.assertEqual({d['command_deg'] for d in result['thrust_diagnostics']},{135,315})

    def test_unknown_polarity_preserves_all_thrust_results(self):
        c, rows = fixture()
        result = analyze_vector_scan(rows,dict(c,force_q_sign=0),range(1,17))
        self.assertFalse(result['fit']['valid'])
        self.assertTrue(result['thrust_fit']['valid'])
        self.assertFalse(result['quality_valid'])
        self.assertFalse(result['measurement_complete'])

    def test_completed_scan_keeps_angle_fit_without_5deg_residual_gate(self):
        c, rows = fixture()
        # Stable measured 90° vector differs from the mechanical force peak by 12°.
        # With the 5° hard residual cap removed, the linear fit is still produced
        # and reports the true >5° max residual rather than blocking the workflow.
        for r in rows:
            if r['command_deg'] == 90:
                r['theta_i_deg'] += 12.
        result = analyze_vector_scan(rows,c,range(1,17))
        self.assertTrue(result['fit']['valid'], result['fit'].get('reason'))
        self.assertTrue(result['quality_valid'], result['error'])
        self.assertTrue(result['measurement_complete'])
        self.assertTrue(result['thrust_fit']['valid'])
        self.assertGreater(result['fit']['max_abs_error_deg'], 5.)
        self.assertTrue(result['fit']['points_detail'])

    def test_small_motor_short_stroke_with_7_of_8_peaks_and_over_5deg_residual_passes(self):
        from prod_sequence import result_ready
        from prod_report import save_json
        # Small-motor stroke ~11.2 mm effective cruise inside 0..-12.4 mm with 12.4 mm period:
        # one angle's crest falls outside the interior, yielding 7/8 thrust points.
        period = 12.4
        c = dict(DEFAULTS, nominal_period_mm=period, force_q_sign=1, peak_sign=1,
                 scale_zero_absolute_mm=1500., scale_coordinate_sign=1)
        rows = []
        for index, angle in enumerate(ANGLES):
            for d, leg in enumerate(LEGS):
                scan_id = 2*index + d + 1
                for step in range(200):
                    x = -0.6 - 11.2 * (step / 199. if d == 0 else (199 - step) / 199.)
                    # Phase offset chosen so 180° crest lands outside [-11.8, -0.6] (~ -12.15 / +0.25 mm)
                    theta_e = 360. * x / period + 95.
                    # Add a ~7° disturbance on one angle so max residual exceeds 5°
                    theta_i = angle + (7.5 if angle == 90 else 0.)
                    force = 6.5 * 0.5 * math.sin(math.radians(angle - theta_e))
                    rows.append(dict(kind='excited', valid=True, cruise=True, leg=leg,
                        scan_id=scan_id, command_deg=angle, point_index=step, position_mm=x,
                        absolute_position_mm=1500. + x, theta_i_deg=theta_i, current_A=0.5,
                        net_force_N=force, original_force_N=force, cogging_force_N=0.,
                        directional_friction_N=0., force_std_N=0.))
        result = analyze_vector_scan(rows, c, range(1, 17))
        self.assertEqual(len(result['thrust_points']), 7)
        self.assertTrue(result['fit']['valid'], result['fit'].get('reason'))
        self.assertGreater(result['fit']['max_abs_error_deg'], 5.)
        self.assertTrue(result['thrust_fit']['valid'], result['thrust_fit'].get('reason'))
        self.assertTrue(result['measurement_complete'])
        self.assertTrue(result['quality_valid'], result['error'])
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            raw = folder / '自动往返原始数据'
            raw.mkdir()
            save_json(raw / 'result.json', dict(state='completed', complete_scans=list(range(1, 17)),
                                                stop_confirmed=True, shutdown_confirmed=True))
            (raw / 'points.csv').write_text('scan_id\n1\n', encoding='utf-8')
            full = dict(result, force_compensation=dict(state='applied'))
            save_vector_analysis(folder, full, True, rows)
            save_json(folder / '结果.json', full)
            ready, reason = result_ready('elec_alignment', full, folder)
            self.assertTrue(ready, reason)

    def test_zero_current_or_invalid_rows_cannot_create_points(self):
        c, rows = fixture()
        for r in rows:
            if r['command_deg'] == 180:
                r['current_A'] = 0.
            elif r['command_deg'] == 90:
                r['valid'] = False
        result = analyze_vector_scan(rows,c,range(1,17))
        self.assertFalse(result['thrust_fit']['valid'])
        self.assertEqual({d['command_deg'] for d in result['thrust_diagnostics']},{0,90,180,270})

    def test_independent_exports(self):
        c, rows = fixture()
        result = analyze_vector_scan(rows,dict(c,force_q_sign=0),range(1,17))
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            save_vector_analysis(path,result,True,rows)
            for name in ('fit.json','八位置推力系数.csv','八位置去回程峰谷.csv','八位置推力系数拟合.csv',
                         '电角度标定_磁栅.png','位置推力系数.svg','扫描力曲线.png'):
                self.assertGreater((path/name).stat().st_size,0)

    def test_sine_peak_and_trough_resist_top_ripple_and_symmetric_roundtrip_lag(self):
        c, rows = fixture()
        lag_mm = .16  # 0.32 mm round-trip separation (~14.4 deg for an 8 mm period).
        for r in rows:
            x = r['position_mm']
            lag = -lag_mm if r['leg'] == 'forward' else lag_mm
            phase = math.radians(r['command_deg'] - 45*(x + lag) - 13)
            # Add a local sharp off-center spike near the crest and a trough dip,
            # plus a 2nd spatial harmonic, which would pull 5-point local maxima off center.
            crest_spike = 1.1 * math.exp(-((math.sin(phase) - .93) / .08)**2) if math.cos(phase) > 0 else 0.
            ripple = .35 * math.sin(2*phase + .4) + crest_spike
            baseline = 8. + (.8 if r['leg'] == 'forward' else -.8)
            r['net_force_N'] = baseline + 2*3.25*r['current_A']*math.sin(phase) + ripple
        result = analyze_vector_scan(rows, c, range(1, 17))
        self.assertTrue(result['fit']['valid'], result['fit'].get('reason'))
        self.assertLess(result['fit']['rmse_deg'], 1.5)
        self.assertLess(result['fit']['max_abs_error_deg'], 2.5)
        self.assertAlmostEqual(result['fit']['electrical_period_mm'], 8., delta=.05)
        self.assertTrue(result['thrust_fit']['valid'])
        # Peak and trough extracted with opposite peak_sign stay half a period apart.
        from bench_force_angle_math import extract_peaks
        scan1 = [r for r in rows if r['scan_id'] == 1]
        p_max, _ = extract_peaks(scan1, c, period_override=8.)
        p_min, _ = extract_peaks(scan1, dict(c, peak_sign=-c['peak_sign']), period_override=8.)
        self.assertTrue(p_max and p_min)
        delta = min(abs(abs(a['absolute_position_mm'] - b['absolute_position_mm']) - 4.)
                    for a in p_max for b in p_min)
        self.assertLess(delta, 1e-6)


if __name__ == '__main__':
    unittest.main()
