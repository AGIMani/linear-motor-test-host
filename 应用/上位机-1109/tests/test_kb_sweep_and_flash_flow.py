"""Comprehensive unit and integration tests for:
1. Explicit Flash download & readback verification (read_all_flash_verification + HTML report table)
2. Zero unification at Auto-Zero (no pre-Stage-3 re-zeroing)
3. Direct int8 (0.1 mm/code) Group 10 (0x0A) wire LUT + 1 um fine display curve
4. Hall position error plot segmentation (no start/end or out-of-LUT cliff lines)
5. Continuous 3 mm/s round-trip Kx+B B-sweep (kb_b_sweep_v1, IQW1 guarded Iq, adaptive three-stage search, thermal recovery, sim LUT import)
6. Current-to-Hall 9-point collinear-through-0 compensation at middle of main coupling
"""
from contextlib import contextmanager
from itertools import product
import importlib.machinery
import importlib.util
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP / 'tools')]

from prod_config import load_config
from prod_elec_lut_import import build_elec_lut_from_sim, load_sim_elec_angle_table
from prod_kb_sweep import (
    PERIOD_MM,
    SCHEMA as KB_B_SWEEP_SCHEMA,
    kb_sweep_config,
    run_kb_b_sweep,
)
from prod_position_lut import (
    DIRECT_SCHEMA,
    corrected,
    decode_code_wire,
    encode_code_wire,
    ensure_lut_table,
    format_code_initializer,
    lut_table_crc,
    parse_code_initializer,
    valid_table,
)
from prod_position_protocol import (
    PositionCalibrationLink,
    extract_current_comp_groups,
    valid_elec_lut,
)
from prod_recipes import make_recipe
from prod_report import Workpiece, _hall_segmented_curves
from prod_sequence import ORDER, result_ready
from prod_workflow import SimMeasurements, TestJob


PARAMS_TOOL_PATH = Path(r'E:\yfj\DXSS\Linear_Motor_Ctrl_A32-main-V2\LinearMotor\tools\CAN工具\LinearMotor_MotorParams.pyw')
KB_TEST_MOTORS = (('large', 6, -19.0), ('medium', 5, -16.95), ('small', 1, -12.4))


class FakeBoard0x20ELink(PositionCalibrationLink):
    """Deterministic in-memory model of the unified test firmware v1.x.128.29 0x20E handler."""

    def __init__(self, motor_id=3):
        self.motor_id = motor_id
        self.client = SimpleNamespace(_power_cancel=None)
        self.hall_params = (2052.5, 2055.0, 349.5, 356.0)
        self.hall_from_flash = 1
        self.zero_rad = 0.0
        self.zero_from_flash = 0
        self.ram_kb = (0.0, 0.0)
        self.flash_kb = (0.0, 0.0)
        self.kb_from_flash = 0
        self.flash_groups = {g: (0.0,) * 9 for g in (2, 3, 4, 5)}
        self.group_from_flash = {g: 0 for g in (2, 3, 4, 5)}
        self.flash_lut = dict(enable=0, count=0, crc32=0, wire=b'')
        self.lut_session = None
        self.ram_kb_writes = 0
        self.flash_kb_writes = 0
        self.disabled = 0

    def latest_sample(self):
        return SimpleNamespace(
            t=time.monotonic() + 0.05,
            packet=dict(
                telemetry_format='TLM3',
                pos_act=0.0,
                hall_zero_angle_rad=self.zero_rad,
                hall_raw_position_mm=0.0,
            ),
        )

    def disable_and_verify(self, *, limit_A=0.05):
        self.disabled += 1

    def disable_for_ota(self, *, limit_A=0.05, require_pwm=False, release_session=True, allow_legacy_pre_ota=False):
        self.disabled += 1

    @contextmanager
    def _position_exchange(self):
        def exchange(op, group, body=b'', match=None, *, token=0, b5=0, b6=0,
                     expected_len=None, status_index=None, timeout=2.0):
            if group == 6:
                r = bytearray(48)
                r[:8] = bytes((self.motor_id, 2, op, 6, 0, 4, self.hall_from_flash, 1))
                struct.pack_into('<4f', r, 8, *self.hall_params)
                return bytes(r)

            if group == 7:
                r = bytearray(48)
                if op == 3:
                    self.zero_rad = struct.unpack('<f', struct.pack('<f', 0.4321))[0]
                    self.zero_from_flash = 1
                    self.flash_lut = dict(enable=0, count=0, crc32=0, wire=b'')
                elif op == 1:
                    self.zero_rad, = struct.unpack_from('<f', body, 0)
                    self.zero_from_flash = 1
                r[:8] = bytes((self.motor_id, 2, op, 7, 0, 1, self.zero_from_flash, 2))
                struct.pack_into('<f', r, 8, self.zero_rad)
                return bytes(r)

            if group in (2, 3, 4, 5):
                r = bytearray(48)
                if op == 1:
                    vals = struct.unpack_from('<9f', body, 0)
                    self.flash_groups[group] = vals
                    self.group_from_flash[group] = 1
                r[:8] = bytes((self.motor_id, 2, op, group, 0, 9, self.group_from_flash[group], 2))
                struct.pack_into('<9f', r, 8, *self.flash_groups[group])
                return bytes(r)

            if group == 9:
                r = bytearray(48)
                if op == 3:
                    self.ram_kb = struct.unpack_from('<2f', body, 0)
                    self.ram_kb_writes += 1
                    r[:8] = bytes((self.motor_id, 2, 3, 9, 0, 2, self.kb_from_flash, 2))
                    struct.pack_into('<2f', r, 8, *self.ram_kb)
                    return bytes(r)
                if op == 1:
                    self.flash_kb = struct.unpack_from('<2f', body, 0)
                    self.ram_kb = self.flash_kb
                    self.kb_from_flash = 1
                    self.flash_kb_writes += 1
                r[:8] = bytes((self.motor_id, 2, op, 9, 0, 2, self.kb_from_flash, 2))
                struct.pack_into('<2f', r, 8, *self.flash_kb)
                return bytes(r)

            if group == 10:
                if op == 0x10:
                    self.lut_session = dict(token=token, enable=b5, count=b6, next_idx=0, wire=bytearray())
                    return bytes((self.motor_id, 2, 0x10, 10, token, 0, b5, 0))
                if op == 0x11:
                    assert 1 <= b6 <= 56
                    self.lut_session['wire'].extend(body[:b6])
                    self.lut_session['next_idx'] += b6
                    return bytes((self.motor_id, 2, 0x11, 10, token, self.lut_session['next_idx'], b5, 0))
                if op == 0x12:
                    crc32, = struct.unpack_from('<I', body, 0)
                    w = bytes(self.lut_session['wire'])
                    assert crc32 == lut_table_crc(self.lut_session['enable'], self.lut_session['count'], w)
                    self.flash_lut = dict(enable=self.lut_session['enable'], count=self.lut_session['count'], crc32=crc32, wire=w)
                    self.lut_session = None
                    return bytes((self.motor_id, 2, 0x12, 10, token, self.flash_lut['count'], 0, 0))
                if op == 0x13:
                    r = bytearray(12)
                    r[:8] = bytes((self.motor_id, 2, 0x13, 10, token, self.flash_lut['enable'], self.flash_lut['count'], 0))
                    struct.pack_into('<I', r, 8, self.flash_lut['crc32'])
                    return bytes(r)
                if op == 0x14:
                    r = bytearray(64)
                    r[:8] = bytes((self.motor_id, 2, 0x14, 10, token, b5, b6, 0))
                    r[8:8 + b6] = self.flash_lut['wire'][b5:b5 + b6]
                    return bytes(r)
            raise AssertionError(f'Unhandled 0x20E group={group} op={op:#x}')

        yield exchange


class KbSweepAndFlashFlowTests(unittest.TestCase):
    def test_direct_0p1mm_lut_wire_crc_and_interpolation(self):
        self.assertEqual(lut_table_crc(1, 3, encode_code_wire([0, -3, -2])), 0x12E031A8)
        codes = [0] + [round(6 * math.sin(i * 0.08)) for i in range(1, 200)]
        table = ensure_lut_table(dict(
            enable=1,
            count=200,
            zero_rad=0.25,
            codes=codes,
        ))
        self.assertEqual(table['schema'], DIRECT_SCHEMA)
        self.assertTrue(valid_table(table))
        wire = encode_code_wire(table['codes'])
        self.assertEqual(len(wire), 200)
        self.assertEqual(decode_code_wire(1, 200, wire), codes)

        text = format_code_initializer(table)
        self.assertTrue(text.startswith('{0,') and text.endswith('}'))
        self.assertEqual(parse_code_initializer(text), codes)

        mid_raw = -0.35
        expected = mid_raw + 0.5 * (codes[3] + codes[4]) * 0.1
        self.assertAlmostEqual(float(corrected(table, mid_raw)), expected, places=7)
        self.assertAlmostEqual(float(corrected(table, 1.5)), 1.5, places=7)
        self.assertAlmostEqual(float(corrected(table, -25.0)), -25.0, places=7)

    def test_current_comp_middle_main_coupling_9pt_collinear_through_zero(self):
        fits = [
            dict(phase='A', channel='hall_sin', leg='increase', valid=True, k_counts_per_A=-36.0, current_min_A=-3.8, current_max_A=3.6),
            dict(phase='A', channel='hall_sin', leg='decrease', valid=True, k_counts_per_A=-58.0, current_min_A=-3.8, current_max_A=3.6),
            dict(phase='A', channel='hall_sin', leg='increase', valid=True, k_counts_per_A=-47.0, current_min_A=-3.8, current_max_A=3.6),
            dict(phase='B', channel='hall_cos', leg='increase', valid=True, k_counts_per_A=-40.0, current_min_A=-3.5, current_max_A=3.7),
            dict(phase='B', channel='hall_cos', leg='decrease', valid=True, k_counts_per_A=-60.0, current_min_A=-3.5, current_max_A=3.7),
        ]
        groups, details = extract_current_comp_groups(dict(fits=fits))
        self.assertAlmostEqual(details['A']['slope_counts_per_A'], -47.0, places=5)
        self.assertAlmostEqual(details['B']['slope_counts_per_A'], -50.0, places=5)
        for g, expected_k, expected_span in ((2, -47.0, 3.6), (4, -50.0, 3.5)):
            cs, ds = groups[g], groups[g + 1]
            self.assertEqual(len(cs), 9)
            self.assertEqual(len(ds), 9)
            self.assertAlmostEqual(cs[4], 0.0, places=7)
            self.assertAlmostEqual(ds[4], 0.0, places=7)
            self.assertAlmostEqual(cs[0], -expected_span, places=5)
            self.assertAlmostEqual(cs[-1], +expected_span, places=5)
            for c, d in zip(cs, ds):
                self.assertAlmostEqual(d, expected_k * c, places=4)

    def test_hall_plot_breaks_discontinuities_and_masks_out_of_lut(self):
        series = dict(
            direction=['outbound'] * 6,
            position_mm=[0.0, -5.0, -10.0, -19.0, 0.0, -2.0],
            raw_mm=[0.0, -5.2, -10.3, -20.1, 0.0, -2.1],
            corrected_mm=[0.0, -5.0, -10.0, -20.1, 0.0, -2.0],
            joined=[False, True, True, True, False, True],
            hall_seq=[1, 2, 3, 4, 10, 11],
        )
        fitted = [True, True, True, False, True, True]
        xs, before, after = _hall_segmented_curves(series, 'outbound', fitted)
        self.assertTrue(any(math.isnan(v) for v in xs))
        idx_m19 = xs.index(-19.0)
        self.assertTrue(math.isnan(after[idx_m19]))
        self.assertFalse(math.isnan(before[idx_m19]))

    def test_0x20e_groups_2_5_6_7_9_10_protocol_and_read_all_verification(self):
        link = FakeBoard0x20ELink(motor_id=3)
        zero_proof = link.recalculate_position_zero()
        self.assertAlmostEqual(zero_proof['zero_rad'], 0.4321, places=5)
        self.assertEqual(zero_proof['from_flash'], 1)

        codes = [0] + [((i % 7) - 3) for i in range(1, 181)]
        lut = ensure_lut_table(dict(enable=1, count=181, zero_rad=zero_proof['zero_rad'], codes=codes))
        lut_saved = link.save_position_table(lut)
        self.assertEqual(lut_saved['wire_bytes'], 181)
        self.assertEqual(link.read_position_table()['codes'], codes)

        phase_result = dict(fits=[
            dict(phase='A', channel='hall_sin', leg='increase', valid=True,
                 k_counts_per_A=-40.0, current_min_A=-3.2, current_max_A=3.2, target_position_mm=-6.0),
            dict(phase='A', channel='hall_sin', leg='decrease', valid=True,
                 k_counts_per_A=-52.0, current_min_A=-3.2, current_max_A=3.2, target_position_mm=-9.0),
            dict(phase='B', channel='hall_cos', leg='increase', valid=True,
                 k_counts_per_A=-44.0, current_min_A=-3.2, current_max_A=3.2, target_position_mm=-6.0),
        ])
        comp_saved = link.save_current_compensation(phase_result)
        self.assertTrue(comp_saved['verified'])

        rk, rb = link.apply_elec_kb_ram(0.476, 1.12)
        self.assertAlmostEqual(rk, 0.476, places=5)
        self.assertAlmostEqual(rb, 1.12, places=5)
        self.assertEqual(link.flash_kb_writes, 0)

        kb_saved = link.save_elec_kb(0.475999, 1.15)
        self.assertEqual(kb_saved['from_flash'], 1)
        self.assertEqual(link.flash_kb_writes, 1)

        snap = link.read_all_flash_verification()
        self.assertEqual(snap['hall_group6']['from_flash'], 1)
        self.assertEqual(snap['zero_group7']['from_flash'], 1)
        self.assertEqual(snap['lut_group10']['count'], 181)
        self.assertAlmostEqual(snap['comp_groups2_5']['slope_a_counts_per_A'], -46.0, places=4)
        self.assertAlmostEqual(snap['comp_groups2_5']['slope_b_counts_per_A'], -44.0, places=4)
        self.assertAlmostEqual(snap['kb_group9']['b_rad'], 1.15, places=5)

    def test_kb_b_sweep_config_and_sim_elec_lut_import(self):
        from prod_kb_sweep import DEFAULT_COARSE_STEP_DEG, DEFAULT_FINE_STEP_DEG, DEFAULT_MEDIUM_STEP_DEG
        self.assertEqual(PERIOD_MM, {'large': 13.2, 'medium': 14.0, 'small': 12.4})
        self.assertEqual((DEFAULT_COARSE_STEP_DEG, DEFAULT_MEDIUM_STEP_DEG, DEFAULT_FINE_STEP_DEG), (30.0, 5.0, 1.0))
        config = load_config()[0]
        expected_coarse = [float(a) for a in range(0, 360, 30)]
        for profile, node in (('large', 3), ('medium', 2), ('small', 1)):
            r_def = make_recipe(config, profile, node, f'DEF-{profile}', -16.0)
            c_def = kb_sweep_config(r_def, config['bench'], thrust_cfg=config['thrust_test'])
            self.assertEqual(c_def['speed_mm_s'], 3.)
            self.assertEqual(c_def['sweep_mode'], 'three_stage_360')
            self.assertEqual(c_def['coarse_step_deg'], 30.0)
            self.assertEqual(c_def['medium_step_deg'], 5.0)
            self.assertEqual(c_def['fine_step_deg'], 1.0)
            self.assertEqual(c_def['angles_deg'], expected_coarse)
            self.assertEqual(c_def['planned_points'], 30)
            self.assertEqual(c_def['force_sign'], -1)
        recipe = make_recipe(config, 'small', 1, 'SIM-LUT-TEST', -16.0)
        cfg = kb_sweep_config(recipe, config['bench'], thrust_cfg=config['thrust_test'],
                              center_deg=270.0, half_span_deg=6.0, step_deg=2.0, force_sign=-1)
        self.assertEqual(cfg['sweep_mode'], 'window')
        self.assertEqual(cfg['angles_deg'], [264.0, 266.0, 268.0, 270.0, 272.0, 274.0, 276.0])
        self.assertEqual(cfg['force_sign'], -1)
        self.assertAlmostEqual(cfg['a_per_count'], 0.001374, places=6)

        with tempfile.TemporaryDirectory() as tmp:
            sim_csv = Path(tmp) / 'sim_theta.csv'
            k_nom = math.tau / 12.4
            lines = ['pos_mm,theta_deg']
            for i in range(161):
                x = -0.1 * i
                deg = math.degrees(k_nom * x + 0.05 * math.sin(0.5 * x)) % 360.0
                lines.append(f'{x:.2f},{deg:.4f}')
            sim_csv.write_text('\n'.join(lines), encoding='utf-8')
            sim = load_sim_elec_angle_table(sim_csv)
            self.assertEqual(sim['unit'], 'deg')
            lut_info = build_elec_lut_from_sim(sim, k_base_rad_per_mm=k_nom, datum=0x4C550001)
            self.assertTrue(valid_elec_lut(lut_info['table']))
            self.assertEqual(lut_info['count'], 161)
            self.assertLess(lut_info['residual_max_deg'], 5.0)

    def test_report_has_only_angle_sweep_even_for_an_archived_two_panel_png(self):
        import base64
        import re
        from prod_report import _ReportAssets, _vector_section
        from prod_kb_sweep import save_kb_sweep_plot
        scan = [dict(b_deg=angle, forward_mean_N=-7., reverse_mean_N=-9., net_force_N=-8.)
                for angle in (0., 2., 4.)]
        curves = dict(forward=[[0., -4.], [-19., -8.]], reverse=[[-19., -9.], [0., -6.]])
        result = dict(calibration_schema=KB_B_SWEEP_SCHEMA, best_b_deg=2., scan=scan,
                      scan_config=dict(speed_mm_s=3.), best_curves=curves, recipe=dict(serial='angle-only'))
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)/'电角度标定'
            folder.mkdir()
            picture = folder/'B扫参曲线.png'
            save_kb_sweep_plot(picture, scan, scan[1], curves, 3., 'angle-only')
            expected = picture.read_bytes()
            width, height = struct.unpack('>II', expected[16:24])
            self.assertGreater(width, height*2)
            picture.write_bytes(b'old combined picture')
            (folder/'B扫参汇总.csv').write_text('b_deg,forward_mean_N,reverse_mean_N,net_force_N\n'
                                              '0,-7,-9,-8\n2,-7,-9,-8\n4,-7,-9,-8\n', encoding='utf-8')
            for rows in (scan, []):
                html = _vector_section(_ReportAssets(root), folder.name, dict(result, scan=rows))
                images = re.findall(r'(?:src|href)="data:image/png;base64,([^"]+)"', html)
                self.assertEqual(len(images), 2)
                self.assertEqual(base64.b64decode(images[0]), expected)
                self.assertEqual(images[0], images[1])
                models = re.findall(r'type="application/json">([^<]+)</script>',html)
                self.assertEqual(len(models), 2)
                for model in models:
                    panel, = json.loads(model)['panels']
                    self.assertEqual(panel['xlabel'], 'B (°)')
                    self.assertIn('去回程平均净推力', model)
                    self.assertIn('最佳 B = 2°', model)
                self.assertNotIn('去回程净推力—位置曲线', html)
                self.assertNotIn('最佳 B 去程净推力', html)
                self.assertIn('最佳偏置角 B', html)
                self.assertEqual(picture.read_bytes(), b'old combined picture')
            (folder/'B扫参汇总.csv').unlink()
            no_data = _vector_section(_ReportAssets(root), folder.name, dict(result, scan=[]))
            self.assertNotIn('B扫参曲线.png', no_data)
            self.assertNotIn('<img', no_data)
            self.assertIn('最佳偏置角 B', no_data)

    def test_window_resume_and_historical_report(self):
        from prod_kb_sweep import CHECKPOINT_FILE
        from prod_report import _ReportAssets, _vector_section

        config = load_config()[0]
        recipe = make_recipe(config, 'small', 1, 'RESUME-B', 19.0)
        cfg = kb_sweep_config(recipe, config['bench'], center_deg=268, half_span_deg=2, step_deg=2)
        cancel = threading.Event()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = root / '电角度标定'
            with self.assertRaises(InterruptedError):
                run_kb_b_sweep(None, None, recipe, cfg, folder, cancel, simulate=True, on_point=lambda _: cancel.set())
            self.assertFalse((folder / '电角度KB写板回读.json').exists())
            self.assertEqual(json.loads((folder / CHECKPOINT_FILE).read_text(encoding='utf-8'))['speed_mm_s'], 3.)
            cancel.clear()
            new_points = []
            result = run_kb_b_sweep(None, None, recipe, cfg, folder, cancel, resume=True, simulate=True,
                                    on_point=lambda p: new_points.append(p['latest']['b_deg']))
            self.assertEqual(new_points, [268., 270.])
            self.assertEqual(result['best_b_deg'], 268.)
            self.assertLess(result['best_net_force_N'], 0)
            assets = _ReportAssets(root)
            html = _vector_section(assets, folder.name, result)
            self.assertEqual(result['scan_config']['b_reference'], 'candidate_deg')
            self.assertEqual(result['scan_config']['k_reference'], 'fixed_period')
            self.assertIn('K = 2π/P', html)
            self.assertIn('板端位置比例 slope（仅供核对）', html)
            self.assertNotIn('(2π/P)/slope', html)
            self.assertIn('B 由候选角度直接转为弧度', html)
            self.assertNotIn('磁栅零点处的板端位置', html)
            self.assertIn('等效推力系数', html)
            historical = dict(result, scan_config={'b_from_candidate_deg': True}, best_b_board=2.68143820763)
            old_html = _vector_section(assets, folder.name, historical)
            self.assertIn('K = (2π/P)/slope', old_html)
            self.assertIn('B 由候选角度直接转为弧度', old_html)
            self.assertIn('2.68143820763', old_html)
            corrected = dict(result, scan_config={'b_reference': 'ruler_zero'}, best_b_deg=326.,
                             best_b_board=-0.659362256526947, kb_flash_receipt={})
            old_html = _vector_section(assets, folder.name, corrected)
            self.assertIn('磁栅零点处的板端位置', old_html)
            self.assertIn('-0.659362256527', old_html)

    def _simulate_four_stage_report(self):
        self.assertEqual(ORDER, ('hall', 'phase_hall', 'elec_alignment', 'thrust_scan'))
        config = load_config()[0]
        recipe = make_recipe(config, 'large', 3, 'SIM-KB-E2E', -19.0)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session = Workpiece(root, recipe, simulate=True)
            session.data['zero_unification'] = dict(zero_rad=0.0, reference_mm=100.0, from_flash=1, verified=True, timestamp='2026-12-03 11:00:00')
            session.set_origin(100.0, 1)
            engine = SimMeasurements(config, delay=0.0)
            engine.origin_context = [100.0, 1]
            hall_vals = (2056.0, 2065.0, 347.0, 354.0)
            engine.hall_parameters = {('large', 3): hall_vals}

            # 1. Stage 1: Hall LUT & passive force
            hall_dir = session.start('hall')
            hall_job = TestJob(engine, 'hall', recipe, hall_dir, lambda *_: None)
            hall_job.run()
            self.assertEqual(hall_job.state, 'completed', hall_job.error)
            session.complete(hall_job)

            from prod_stage_flash import save_stage_receipt, verify_stage
            simulated_flash = engine.simulated_flash
            def check_flash(task):
                receipt = verify_stage(task, session, recipe, can=None, simulated_flash=simulated_flash)
                save_stage_receipt(session, receipt)
                return receipt

            check_flash('phase_hall')
            # Current -> Hall compensation (Groups 2..5)
            from prod_phase_checkpoint import PhaseHallCheckpoint
            from prod_phase_hall import SimPhaseHallJob, phase_hall_defaults
            p_cfg, p_meta = phase_hall_defaults('large', node=3, travel_mm=recipe['end_mm'], mechanics=config['bench'])
            p_cfg['position_wait_s'] = 0.0
            phase_dir = session.start('phase_hall')
            p_ckpt = PhaseHallCheckpoint(phase_dir, p_cfg, p_meta, dict(reference_mm=100.0, axis_sign=1), True)
            phase_job = SimPhaseHallJob(p_cfg, phase_dir, lambda *_: None, profile_meta=p_meta, checkpoint=p_ckpt)
            phase_job.run()
            self.assertEqual(phase_job.state, 'completed', phase_job.error)
            session.complete(phase_job)

            # Kx+B round-trip B-sweep (kb_b_sweep_v1)
            lut = ensure_lut_table(hall_job.result['position_lut'])
            preflight_flash = check_flash('elec_alignment')
            kb_cfg = kb_sweep_config(
                recipe, config['bench'], thrust_cfg=config['thrust_test'],
                center_deg=150.0, half_span_deg=6.0, step_deg=2.0, force_sign=1,
                preflight_flash=preflight_flash,
            )
            elec_dir = session.start('elec_alignment')
            elec_job = TestJob(engine, 'elec_alignment', recipe, elec_dir, lambda *_: None, vector_config=kb_cfg)
            elec_job.run()
            self.assertEqual(elec_job.state, 'completed', elec_job.error)
            session.complete(elec_job)

            ready, reason = result_ready('elec_alignment', elec_job.result, elec_dir)
            self.assertTrue(ready, reason)
            self.assertEqual(elec_job.result['calibration_schema'], KB_B_SWEEP_SCHEMA)
            self.assertEqual(elec_job.result['best_b_deg'], 150.0)
            self.assertGreater(elec_job.result['best_net_force_N'], 4.0)
            self.assertGreater(elec_job.result['best_kt_N_per_A'], 4.0)
            self.assertTrue(all('kt_N_per_A' in row for row in elec_job.result['scan']))

            # Independent fixed-angle thrust scan
            from unittest.mock import patch
            self.assertTrue(simulated_flash['group9_kb', recipe['motor_id']]['verified'])
            checked = check_flash('thrust_scan')['elec_kb_group9']
            self.assertTrue(checked['verified'])
            self.assertTrue(checked['reused'])
            thrust_dir = session.start('thrust_scan')
            thrust_job = TestJob(engine, 'thrust_scan', recipe, thrust_dir, lambda *_: None)
            with patch('prod_vector_scan._wait_simulated_angle'):
                thrust_job.run()
            self.assertEqual(thrust_job.state, 'completed', thrust_job.error)
            session.complete(thrust_job)
            ready, reason = result_ready('thrust_scan', thrust_job.result, thrust_dir)
            self.assertTrue(ready, reason)
            self.assertEqual(thrust_job.result['scan_config']['angles_deg'], [0, 30, 60, 90])

            html_path = session.report_path()
            self.assertTrue(html_path.is_file())
            html_text = html_path.read_text(encoding='utf-8')
            self.assertIn('推力系数测量', html_text)
            self.assertIn('板端 Flash 参数下发与回读校验汇总', html_text)
            self.assertIn('电角度标定（Kx+B 往返扫参', html_text)
            self.assertIn('板端斜率 K_board', html_text)
            self.assertIn('等效推力系数', html_text)
            self.assertIn('过零主耦合中间直线九点补偿表', html_text)
            return html_text, elec_job.result, lut

    def test_simulated_four_stage_report(self):
        self._simulate_four_stage_report()

    def test_report_marks_adc_rebase_away_from_zero_pending_until_resynchronization(self):
        from prod_report import _flash_verification_html
        with tempfile.TemporaryDirectory() as folder:
            info = dict(zero_unification=dict(zero_rad=.1), position_datum=dict(zero_rad=.3, adc_rebase_at_mm=-1.7))
            pending = _flash_verification_html(folder, info)
            self.assertIn('待回工件零点同步', pending)
            self.assertIn('-1.7000 mm', pending)
            self.assertNotIn('自动设零时已写入 Flash 并回读确认', pending)
            info['position_datum'] = dict(zero_rad=.2)
            info.pop('zero_unification')
            synchronized = _flash_verification_html(folder, info)
            self.assertNotIn('待回工件零点同步', synchronized)
            self.assertIn('+0.200000 rad', synchronized)

    @unittest.skipUnless(PARAMS_TOOL_PATH.is_file(), '未安装外部 LinearMotor_MotorParams.pyw 互操作工具')
    def test_simulated_four_stage_report_round_trips_into_motor_params_tool(self):
        html_text, result, lut = self._simulate_four_stage_report()
        loader = importlib.machinery.SourceFileLoader('motor_params_tool', str(PARAMS_TOOL_PATH))
        spec = importlib.util.spec_from_loader(loader.name, loader)
        mod = importlib.util.module_from_spec(spec)
        loader.exec_module(mod)

        doc, _caption, _details, _skipped = mod.production_report_parameters(html_text)
        imp_node, imp_groups = mod.parse_parameter_document(doc)
        imp_lut = mod.parse_parameter_lut(doc)
        self.assertEqual(imp_node, 3)
        self.assertEqual(set(imp_groups), {2, 3, 4, 5, 6, 7, 9})
        self.assertAlmostEqual(imp_groups[9][0], result['best_k_board'], places=5)
        self.assertAlmostEqual(imp_groups[9][1], result['best_b_board'], places=5)
        self.assertIsNotNone(imp_lut)
        self.assertEqual(imp_lut['enable'], lut['enable'])
        self.assertEqual(imp_lut['count'], lut['count'])
        self.assertEqual(imp_lut['crc32'], lut['crc32'])
        self.assertEqual(imp_lut['codes'], lut['codes'])

    def test_real_kb_sweep_uses_candidate_despite_ruler_offset_and_writes_flash(self):
        for profile, node, travel in KB_TEST_MOTORS:
            with self.subTest(profile=profile):
                self._check_kb_sweep_with_thermal_retries(profile, node, travel)

    def _check_kb_sweep_with_thermal_retries(self, profile, node, travel):
        """Exercise IQW1, 0 A baseline, direct board B, thermal retries and Group 9 readback."""
        from unittest.mock import patch
        from bench_stepper import Mechanics
        from prod_kb_sweep import _KbSweepMotion
        from prod_protocol import MotorCtrlClient

        config = load_config()[0]
        recipe = make_recipe(config, profile, node, 'REAL-KB-ROUNDTRIP', travel)
        a_per_count = float(config['thrust_test']['a_per_count'])
        true_b_deg = 330.0  # Physical phase at the ruler origin in the simulated motor.
        board_slope = {'large': .98, 'medium': 1.01079559, 'small': 1.03}[profile]
        nominal_k = math.tau / PERIOD_MM[profile]
        expected_k = struct.unpack('<f', struct.pack('<f', nominal_k))[0]
        board_offset = 0.13857512
        clock = SimpleNamespace(now=1000.0)
        state = SimpleNamespace(
            iq_ref_counts=0.0,
            ram_k=0.5,
            ram_b=0.125,
            flash_k=0.5,
            flash_b=0.125,
            kb_from_flash=1,
            temp_c=36., trips=0, attempts=[],
            iqw1_frames=0,
            off_frames=0,
            op3_count=0,
            op1_count=0,
            history=[],
            scale_readings=[],
            stepper_readings=[],
            force_readings=[],
        )

        class FakeBus:
            def send(self, msg):
                arb = msg.arbitration_id
                data = bytes(msg.data)
                if arb == 0x207:
                    if len(data) == 16 and data[12:16] == b'IQW1' and data[1] == 1:
                        state.iqw1_frames += 1
                        state.iq_ref_counts = struct.unpack_from('<f', data, 2)[0]
                    elif data[1] == 0:
                        state.off_frames += 1
                        state.iq_ref_counts = 0.0

        fake_can_mod = SimpleNamespace(
            CanMessage=lambda arb, data: SimpleNamespace(arbitration_id=arb, data=bytes(data))
        )
        client = MotorCtrlClient(FakeBus(), node)

        class RealPathCanLink(PositionCalibrationLink):
            def __init__(self):
                self.motor_id = node
                self.channel = '0'
                self.client = client

            def check(self, *, max_age_s=1.0):
                return None

            def disable_and_verify(self, *, limit_A=0.05):
                state.iq_ref_counts = 0.0

            def disable_for_ota(self, *, limit_A=0.05, require_pwm=False, release_session=True,
                                allow_legacy_pre_ota=False, expected_connection=None, thermal_pause=False):
                state.iq_ref_counts = 0.0
                if release_session:
                    self.client.end_power_session()
                if thermal_pause:
                    assert expected_connection == (id(self.client), node, self.channel)
                    return dict(pwm=dict(fault_flags=2 if state.temp_c > 60 else 0,
                                         fault_sequence=state.trips, last_fault_flags=2))

            def read_control_parameters(self, timeout=1.0, cancel=None):
                return dict(
                    node_id=node, current_limit_A=3.0, source='Flash',
                    power_off_temp_C=85.0, recover_temp_C=60.0,
                    power_off_confirm_ms=200, recover_confirm_ms=200,
                )

            def latest_sample(self):
                if state.trips and state.iq_ref_counts == 0 and state.temp_c > 38.:
                    state.temp_c -= 10.
                return SimpleNamespace(
                    t=clock.now,
                    packet=dict(
                        telemetry_format='TLM3',
                        pos_act=0.0,
                        iq_ref=state.iq_ref_counts,
                        iq_meas=state.iq_ref_counts,
                        id_meas=0.0,
                        mcu_temperature_c=state.temp_c,
                        hall_zero_angle_rad=0.5,
                        hall_raw_position_mm=0.0,
                    ),
                )

            def history(self):
                return list(state.history)

            @contextmanager
            def _position_exchange(self):
                def exchange(op, group, body=b'', match=None, *, token=0, b5=0, b6=0,
                             expected_len=None, status_index=None, timeout=2.0):
                    if group == 7 and op == 0:
                        r = bytearray(48)
                        r[:8] = bytes((node, 2, 0, 7, 0, 1, 1, 2))
                        struct.pack_into('<f', r, 8, 0.5)
                        return bytes(r)
                    if group == 10 and op == 0x13:
                        r = bytearray(12)
                        r[:8] = bytes((node, 2, 0x13, 10, token, 1, 200, 0))
                        struct.pack_into('<I', r, 8, 0x12345678)
                        return bytes(r)
                    if group == 9:
                        r = bytearray(48)
                        if op == 3:
                            state.ram_k, state.ram_b = struct.unpack_from('<2f', body, 0)
                            state.op3_count += 1
                            r[:8] = bytes((node, 2, 3, 9, 0, 2, state.kb_from_flash, 2))
                            struct.pack_into('<2f', r, 8, state.ram_k, state.ram_b)
                            return bytes(r)
                        if op == 1:
                            state.flash_k, state.flash_b = struct.unpack_from('<2f', body, 0)
                            state.ram_k, state.ram_b = state.flash_k, state.flash_b
                            state.kb_from_flash = 1
                            state.op1_count += 1
                        r[:8] = bytes((node, 2, op, 9, 0, 2, state.kb_from_flash, 2))
                        struct.pack_into('<2f', r, 8, state.flash_k, state.flash_b)
                        return bytes(r)
                    raise RuntimeError(f'unsupported group {group}')
                yield exchange

        class FakeService:
            pause_owner = None

            def error_totals(self):
                return {}

            def stop_motion(self, *, reason='', pause_owner=None):
                self.pause_owner = pause_owner
                return SimpleNamespace(result=lambda *_: None)

            def resume_after_pause(self, owner, cancel, reference):
                assert owner is self.pause_owner and owner is not None
                assert not cancel.is_set() and reference == (1497.0, 1)
                self.pause_owner = None

            def raw_readings_window(self, role, start, end):
                src = {'scale': state.scale_readings, 'stepper': state.stepper_readings, 'force': state.force_readings}[role]
                return [s for s in src if start <= s.t <= end]

        class FakeBench:
            reference_mm = 1497.0
            axis_sign = 1
            service = FakeService()

            def prepare_motion(self, speed_mm_s, allow_lower_start_stop=True):
                state.requested_speed = speed_mm_s
                return Mechanics(**config['bench']['mechanics']), float(speed_mm_s)

        def fake_run_round_trip(motion_self, cycle, label, b_deg, powered, on_status):
            if powered:
                self.assertIsNone(motion_self.service.pause_owner)
                state.attempts.append(b_deg)
                wanted = math.remainder(math.radians(b_deg), math.tau)
                expected_b = struct.unpack('<f', struct.pack('<f', wanted))[0]
                self.assertEqual(state.ram_k, expected_k)
                self.assertEqual(state.ram_b, expected_b)
                runner = motion_self.runner
                state.iq_ref_counts = runner.counts
                runner.excitation_started = clock.now - 1.0
                with patch('bench_travel.ManualMove.check', return_value={}):
                    runner.active_b_deg, runner.active_leg = b_deg, 'forward'
                    runner.check()
                    if b_deg == 210. and state.trips < 2:
                        state.trips += 1
                        state.temp_c = 100.
                        state.iq_ref_counts = 0.
                        runner.check()
                        self.fail('thermal trip was not detected')
                runner.excitation_started = None
            else:
                state.iq_ref_counts = 0.0

            segs = []
            for leg, direction, x0, x1 in (('forward', 'outbound', 0.0, travel),
                                           ('reverse', 'return', travel, 0.0)):
                t_start = clock.now
                dt = 0.02
                n = round(abs(x1-x0) / (motion_self.cfg['actual_speed_mm_s'] * dt))
                iq_cnt = motion_self.runner.counts if powered else 0.0
                iq_a = iq_cnt * a_per_count
                mech = motion_self.runner.mechanics
                vel_rps = ((x1 - x0) / (n * dt)) * mech.direction / mech.mm_per_rev
                eff_b_deg = math.degrees(state.ram_b + state.ram_k * board_offset)
                em = (+5.4 * iq_a * math.cos(math.radians(eff_b_deg - true_b_deg))) if powered else 0.0
                for i in range(n + 1):
                    t = t_start + i * dt
                    u = i / n
                    x = x0 + (x1 - x0) * u
                    board_x = board_slope * x + board_offset
                    state.scale_readings.append(SimpleNamespace(
                        seq=len(state.scale_readings) + 1, t=t, value=x,
                        absolute_mm=1497.0 + x, reference_mm=1497.0, coordinate_sign=1, accepted=True,
                    ))
                    state.stepper_readings.append(SimpleNamespace(
                        seq=len(state.stepper_readings) + 1, t=t, value=x,
                        position=x * mech.direction / mech.mm_per_rev * mech.pulses_per_rev,
                        speed_rps=vel_rps, state=3, alarm=0, accepted=True,
                    ))
                    state.history.append(SimpleNamespace(
                        t=t,
                        packet=dict(
                            telemetry_format='TLM3',
                            pos_act=board_x,
                            iq_ref=iq_cnt,
                            iq_meas=iq_cnt,
                            id_meas=0.0,
                            mcu_temperature_c=state.temp_c,
                        ),
                    ))
                    if 25 <= i <= n - 5 and i % 5 == 0:
                        tf = t_start + (i + 0.5) * dt
                        xf = x0 + (x1 - x0) * ((i + 0.5) / n)
                        cog_fric = 1.1 * math.sin(math.tau * xf / 13.2) + (0.6 if leg == 'forward' else -0.6)
                        f_val = cog_fric + em
                        state.force_readings.append(SimpleNamespace(
                            seq=len(state.force_readings) + 1, host_s=tf, t=tf,
                            raw=int(round(f_val * 1000)), unit='N', value=f_val, accepted=True,
                        ))
                t_end = t_start + n * dt
                segs.append(dict(cycle=cycle, direction=direction, leg=leg, start_t=t_start, end_t=t_end))
                clock.now = t_end + 0.5
            if powered:
                motion_self.can.disable_for_ota(require_pwm=True, release_session=False)
            return segs

        cfg = kb_sweep_config(
            recipe, config['bench'], thrust_cfg=config['thrust_test'], force_sign=1,
        )
        can_link = RealPathCanLink()
        bench = FakeBench()
        cancel = threading.Event()
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / '电角度标定'
            with patch.dict(sys.modules, {'hcanbus_fd': fake_can_mod}), \
                 patch('prod_kb_sweep.time.monotonic', side_effect=lambda: clock.now), \
                 patch.object(_KbSweepMotion, 'run_round_trip', autospec=True, side_effect=fake_run_round_trip), \
                 patch('bench_travel.ManualMove.arrive', return_value=None), \
                 patch('bench_stepper.wait_stopped', return_value=None):
                def advance_wait(dt):
                    clock.now += float(dt)
                    return False
                cancel.wait = advance_wait
                result = run_kb_b_sweep(bench, can_link, recipe, cfg, folder, cancel)

            self.assertEqual(result['calibration_schema'], KB_B_SWEEP_SCHEMA)
            self.assertEqual(result['best_b_deg'], 326.)
            self.assertEqual({row['stage'] for row in result['scan']}, {'coarse', 'medium', 'fine'})
            self.assertGreater(result['best_net_force_N'], 5.2)
            self.assertAlmostEqual(result['best_kt_N_per_A'], 5.4, delta=.1)
            self.assertAlmostEqual(result['board_mm_per_ruler_mm'], board_slope, places=4)
            self.assertAlmostEqual(result['board_at_ruler_zero_mm'], board_offset, places=6)
            self.assertEqual(result['k_board_rad_per_mm'], nominal_k)
            self.assertEqual(state.flash_k, expected_k)
            self.assertEqual(result['kb_flash_receipt']['k_rad_per_mm'], expected_k)
            stale = dict(result, best_k_board=nominal_k/board_slope)
            ready, reason = result_ready('elec_alignment', stale, folder)
            self.assertFalse(ready)
            self.assertIn('重新测量实验 3', reason)
            for row in result['scan']:
                self.assertEqual(row['k_board_rad_per_mm'], expected_k)
                signed_rad = math.remainder(math.radians(row['b_deg']), math.tau)
                self.assertEqual(row['b_board_rad'], struct.unpack('<f', struct.pack('<f', signed_rad))[0])
            self.assertEqual(result['best_b_board'], struct.unpack('<f', struct.pack('<f', math.radians(-34.)))[0])
            self.assertIsNone(result['scan_config']['temperature_limit_C'])
            self.assertEqual([p['b_deg'] for p in result['thermal_pauses']], [210., 210.])
            completed = [row['b_deg'] for row in sorted(result['scan'], key=lambda row: row['trial_order'])]
            self.assertEqual(completed.count(210.), 1)
            interrupted = completed.index(210.)
            self.assertEqual(state.attempts, completed[:interrupted] + [210., 210.] + completed[interrupted:])
            self.assertEqual((state.requested_speed, result['actual_speed_mm_s']), (3., 3.))
            self.assertGreaterEqual(state.iqw1_frames, 5)
            self.assertGreater(state.op3_count, 1)
            self.assertEqual(state.op1_count, 1)
            self.assertEqual((state.flash_k, state.flash_b), (result['best_k_board'], result['best_b_board']))
            self.assertEqual((state.ram_k, state.ram_b), (state.flash_k, state.flash_b))
            self.assertTrue(result['kb_flash_receipt']['verified'])
            self.assertTrue((folder / '电角度KB写板回读.json').is_file())
            ready, reason = result_ready('elec_alignment', result, folder)
            self.assertTrue(ready, reason)
            self.assertFalse(result_ready('elec_alignment', dict(result, kb_flash_receipt={}), folder)[0])

    def test_thermal_pause_only_resumes_its_own_confirmed_stop_for_each_motor_size(self):
        from concurrent.futures import Future
        from unittest.mock import Mock, patch
        from bench_rs485 import Endpoint
        from bench_stepper import MotionBench
        from prod_kb_sweep import ThermalProtectionTrip, _KbSweepMotion

        config = load_config()[0]
        events = ('cooled', 'temperature peak', 'operator', 'second stop', 'overcurrent', 'unknown trip', 'new origin')
        for (profile, node, travel), event in product(KB_TEST_MOTORS, events):
            with self.subTest(profile=profile, event=event), tempfile.TemporaryDirectory() as folder:
                endpoints = [Endpoint('stepper', 'MOTOR', 19200, 1, .01, status_register=108),
                             Endpoint('scale', 'SCALE', 19200, 2, .01), Endpoint('force', 'FORCE', 19200, 3, .01)]
                service = MotionBench(endpoints)
                service.running = True
                service.motion_inhibit.clear()
                scale = SimpleNamespace(reference_mm=100., coordinate_sign=1)
                service._guard_check = Mock(return_value=dict(stepper=SimpleNamespace(state=2, speed_rps=0.), scale=scale))
                ack = Future()
                ack.set_result(b'ack')
                service.submit = Mock(return_value=ack)
                cancel = threading.Event()
                clock = SimpleNamespace(now=10.)
                packet = dict(telemetry_format='TLM3', iq_ref=0., mcu_temperature_c=70.)
                can = Mock(motor_id=node, channel='0')
                can.latest_sample.return_value = SimpleNamespace(packet=packet)
                can.latest_pwm_snapshot.return_value = SimpleNamespace(fault_sequence=9, fault_history_present=True)
                can.history.return_value = [SimpleNamespace(t=10.3 if event == 'temperature peak' else 8.,
                    packet=dict(telemetry_format='TLM3', mcu_temperature_c=85.1))]
                recipe = make_recipe(config, profile, node, 'THERMAL-PAUSE', travel)
                cfg = kb_sweep_config(recipe, config['bench'], thrust_cfg=config['thrust_test'])
                cfg.update(power_off_temp_C=85., recover_temp_C=60., recover_confirm_ms=200,
                           scale_reference_mm=100., scale_coordinate_sign=1)
                motion = _KbSweepMotion(SimpleNamespace(service=service), can, None, cfg, folder, cancel)
                motion.runner.counts = 700.
                def verify_off(**options):
                    self.assertTrue(service.motion_inhibit.is_set())
                    self.assertTrue(options['thermal_pause'] and options['require_pwm'])
                    self.assertFalse(options['release_session'])
                    self.assertEqual(options['expected_connection'], (id(can.client), node, can.channel))
                    flags = 2 if clock.now < 13.8 else 0
                    history = 3 if event == 'overcurrent' else 2
                    if event in ('unknown trip', 'temperature peak'):
                        return dict(pwm=dict(fault_flags=0, fault_sequence=9, last_fault_flags=0))
                    return dict(pwm=dict(fault_flags=flags, fault_sequence=10, last_fault_flags=history))
                can.disable_for_ota.side_effect = verify_off
                def advance(dt):
                    self.assertTrue(service.motion_inhibit.is_set())
                    clock.now += dt
                    packet['mcu_temperature_c'] = 63. if 11.3 < clock.now < 12.1 else 57.2
                    if event == 'operator': cancel.set()
                    if event == 'second stop': service.stop_motion(fast=True, reason='独立急停')
                    if event == 'new origin': scale.reference_mm = 101.
                cancel.wait = advance
                def settle(*args):
                    clock.now += .6
                    motion.runner.check()
                motion.runner.wait = settle
                arrivals = []
                def arrive(target, **kwargs):
                    motion.runner.check()  # The actual ManualMove.check enforces the stop latch.
                    arrivals.append((target, clock.now))
                motion.runner.arrive = arrive
                with patch('prod_kb_sweep.time.monotonic', side_effect=lambda:clock.now), patch('bench_stepper.wait_stopped'):
                    with self.assertRaises(ThermalProtectionTrip) as caught:
                        motion.run_round_trip(8, 'B=210°', 210., True, lambda _:None)
                    can.disable_for_ota.assert_not_called()  # The handler stops the stepper and verifies both bridges OFF.
                    if event in ('cooled', 'temperature peak'):
                        motion.wait_thermal_recovery(caught.exception, lambda _:None)
                        self.assertFalse(service.motion_inhibit.is_set())
                        self.assertGreaterEqual(arrivals[-1][1], 13.8 if event == 'cooled' else 13.3)
                        packet['iq_ref'] = motion.runner.counts
                        can.disable_for_ota.side_effect = None
                        segs = motion.run_round_trip(8, 'B=210°', 210., True, lambda _:None)
                        self.assertEqual([(s['cycle'], s['leg']) for s in segs], [(8, 'forward'), (8, 'reverse')])
                        self.assertEqual([x for x, _ in arrivals], [0., 0., 0., travel, 0.])
                    else:
                        with self.assertRaises((RuntimeError, InterruptedError)) as stopped:
                            motion.wait_thermal_recovery(caught.exception, lambda _:None)
                        if event == 'unknown trip':
                            self.assertIn('未确认温度保护', str(stopped.exception))
                        self.assertTrue(service.motion_inhibit.is_set())
                        self.assertEqual(len(arrivals), 1)
                        can.client.send_guarded_iq.assert_not_called()

    def test_thermal_off_feedback_still_requires_off_currents_and_rejects_other_faults(self):
        from test_legacy_ota_preflight import WireLink, telemetry
        from prod_devices import DeviceError
        for fault, current in ((2, 0), (3, 0), (2, 100)):
            with self.subTest(fault=fault, current=current):
                link = WireLink(telemetry('TLM3'), pwc=True, fault=fault, raw_current=current)
                opts = dict(require_pwm=True, release_session=False, thermal_pause=True,
                            expected_connection=(id(link.can.client), link.can.motor_id, link.can.channel))
                if fault == 2 and current == 0:
                    off = link.check(**opts)
                    self.assertEqual(off['pwm']['fault_flags'], 2)
                    self.assertTrue(off['output_disabled_verified'])
                    self.assertFalse(off['ota_precheck_passed'])
                    with self.assertRaises(DeviceError):
                        link.check(require_pwm=True)
                else:
                    with self.assertRaises(DeviceError):
                        link.check(**opts)

    def test_slope_corrected_or_mixed_k_checkpoint_cannot_resume(self):
        from prod_kb_sweep import CHECKPOINT_FILE, LegacyBoardBCheckpoint, resume_sweep_options
        cfg = dict(speed_mm_s=3., iq_A=1., period_mm=14., b_reference='candidate_deg')
        old = dict(cfg, schema=KB_B_SWEEP_SCHEMA, simulated=False, k_board=math.tau/14./1.01,
                   scan_rows=[dict(b_deg=0., b_board_rad=0., k_board_rad_per_mm=.444)])
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            checkpoint = folder / CHECKPOINT_FILE
            def check(data, error, message):
                original = json.dumps(data)
                checkpoint.write_text(original, encoding='utf8')
                with self.assertRaisesRegex(error, message):
                    run_kb_b_sweep(None, None, {}, cfg, folder, threading.Event(), resume=True)
                self.assertEqual(checkpoint.read_text(encoding='utf8'), original)
            check(old, LegacyBoardBCheckpoint, '固定电周期')
            self.assertEqual(resume_sweep_options(folder), {})
            tagged = dict(old, k_reference='fixed_period')
            check(tagged, ValueError, '断点中的 K')
            check(dict(tagged, k_board=math.tau/14.), ValueError, '已测角度的板端 K')

    def test_ruler_corrected_checkpoint_cannot_mix_with_direct_angles(self):
        from prod_kb_sweep import CHECKPOINT_FILE, LegacyBoardBCheckpoint, load_sweep_checkpoint, resume_sweep_options
        cfg = dict(angles_deg=[326.], speed_mm_s=3., force_sign=-1, use_sim_lut=False, b_reference='candidate_deg',
                   k_reference='fixed_period', period_mm=13.2)
        old = dict(cfg, schema=KB_B_SWEEP_SCHEMA, simulated=False, k_board=math.tau/13.2)
        k = struct.unpack('<f', struct.pack('<f', old['k_board']))[0]
        old.update(b_reference='ruler_zero', scan_rows=[dict(b_deg=326., b_board_rad=-0.659362256526947,
                                                          k_board_rad_per_mm=k)])
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            checkpoint = folder / CHECKPOINT_FILE
            original = json.dumps(old)
            checkpoint.write_text(original, encoding='utf-8')
            self.assertEqual(resume_sweep_options(folder), {})
            with self.assertRaisesRegex(LegacyBoardBCheckpoint, '重新按候选角标定'):
                run_kb_b_sweep(None, None, {}, cfg, folder, threading.Event(), resume=True)
            self.assertEqual(checkpoint.read_text(encoding='utf-8'), original)
            checkpoint.write_text(json.dumps(dict(old, b_reference='candidate_deg')), encoding='utf8')
            with self.assertRaisesRegex(ValueError, '板端 B 与候选角的弧度值不符'):
                load_sweep_checkpoint(folder, cfg, simulated=False)

    def test_speed_mismatch_is_rejected_before_board_access_and_old_records_are_preserved(self):
        from prod_kb_sweep import CHECKPOINT_FILE, load_sweep_checkpoint
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            cfg = dict(angles_deg=[153.], speed_mm_s=3., force_sign=-1, use_sim_lut=False)
            cp = dict(schema=KB_B_SWEEP_SCHEMA, simulated=False, angles_deg=[153.], force_sign=-1, scan_rows=[])
            for old in (cp, dict(cp, speed_mm_s=1.)):
                text = json.dumps(old)
                (folder/CHECKPOINT_FILE).write_text(text, encoding='utf8')
                with self.assertRaisesRegex(ValueError, '1.*mm/s.*3 mm/s'):
                    run_kb_b_sweep(None, None, {}, cfg, folder, threading.Event(), resume=True)
                self.assertEqual((folder/CHECKPOINT_FILE).read_text(encoding='utf8'), text)
            current = dict(cfg, b_reference='candidate_deg', k_reference='fixed_period', period_mm=13.2)
            (folder/CHECKPOINT_FILE).write_text(json.dumps(dict(cp, k_board=math.tau/13.2, **current)), encoding='utf8')
            self.assertIsNotNone(load_sweep_checkpoint(folder, current, simulated=False))

    def test_electrical_angle_page_opens_on_progress_and_uses_builtin_steps(self):
        import os
        runtime_tcl = APP.parents[1] / 'runtime' / 'tcl'
        if not os.environ.get('TCL_LIBRARY') and (runtime_tcl / 'tcl8.6').is_dir():
            os.environ['TCL_LIBRARY'] = str(runtime_tcl / 'tcl8.6')
        if not os.environ.get('TK_LIBRARY') and (runtime_tcl / 'tk8.6').is_dir():
            os.environ['TK_LIBRARY'] = str(runtime_tcl / 'tk8.6')

        from prod_app import ProductionApp

        results = tempfile.TemporaryDirectory()
        self.addCleanup(results.cleanup)
        app = ProductionApp(simulate=True, results=Path(results.name))
        try:
            app.withdraw()
            app.show_page('elec_alignment')
            app.update_idletasks()
            page = app.pages['elec_alignment']
            ev = app.views['elec_alignment']
            status_row, progress, result_label, tabs = page.pack_slaves()
            self.assertEqual(str(status_row.winfo_children()[0].cget('textvariable')), str(ev['status']))
            self.assertIs(progress, ev['progress'])
            self.assertEqual(str(result_label.cget('textvariable')), str(ev['result']))
            self.assertIs(tabs, ev['vector_tabs'])
            self.assertIn('elec_alignment', app.sequence_cards)
            widgets = [page]
            while widgets:
                widget = widgets.pop()
                self.assertNotIn(widget.winfo_class(), ('TEntry', 'TCombobox', 'TCheckbutton', 'TButton'))
                widgets.extend(widget.winfo_children())

            app.serial.set('UI-STEPS-1203')
            for label in ('大电机', '中电机', '小电机'):
                app.profile.set(label)
                app.update_idletasks()
                cfg = kb_sweep_config(app.recipe(), app.config_data['bench'])
                self.assertEqual(cfg['sweep_mode'], 'three_stage_360')
                self.assertEqual([cfg[key] for key in ('coarse_step_deg', 'medium_step_deg', 'fine_step_deg')], [30., 5., 1.])
                self.assertEqual(cfg['speed_mm_s'], 3.)
                self.assertFalse(cfg['use_sim_lut'])

            # Opening an older report and starting a fresh sweep must switch the table and tabs back.
            from prod_vector_view import draw_kb_sweep_live, draw_kb_sweep_result
            table = ev['vector_table']
            chart_tab = ev['force_chart'].master
            self.assertEqual(str(ev['vector_tabs'].tab(chart_tab, 'state')), 'hidden')
            row = dict(b_deg=153., forward_mean_N=4., reverse_mean_N=4., net_force_N=4.,
                       iq_A=1., k_board_rad_per_mm=.45, b_board_rad=2.67)
            draw_kb_sweep_result(app, dict(best_b_deg=153., best_net_force_N=4.,
                                           scan=[dict(row, kt_N_per_A=4.)]))
            self.assertEqual(str(ev['vector_tabs'].tab(chart_tab, 'state')), 'normal')
            self.assertEqual(table.heading('实测 Iq (A)', 'text'), '推力系数 (N/A)')
            draw_kb_sweep_live(app, dict(scan=[row], latest=row))
            self.assertEqual(str(ev['vector_tabs'].tab(chart_tab, 'state')), 'hidden')
            self.assertEqual(table.heading('实测 Iq (A)', 'text'), '实测 Iq (A)')

        finally:
            app.destroy()

    def test_resuming_restores_an_existing_scan_plan_without_controls(self):
        from prod_kb_sweep import CHECKPOINT_FILE, load_sweep_checkpoint, resume_sweep_options
        config = load_config()[0]
        recipe = make_recipe(config, 'medium', 5, 'HIDDEN-RESUME', -16.95)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            self.assertEqual(resume_sweep_options(folder), {})
            for options in (dict(coarse_step_deg=45., medium_step_deg=7.5, fine_step_deg=1.5),
                            dict(center_deg=184., half_span_deg=4., step_deg=2.)):
                cfg = kb_sweep_config(recipe, config['bench'], **options)
                checkpoint = dict(cfg, schema=KB_B_SWEEP_SCHEMA, simulated=True, scan_rows=[],
                                  k_board=math.tau/cfg['period_mm'])
                (folder / CHECKPOINT_FILE).write_text(json.dumps(checkpoint), encoding='utf8')
                restored = kb_sweep_config(recipe, config['bench'], **resume_sweep_options(folder))
                self.assertEqual(load_sweep_checkpoint(folder, restored, simulated=True), checkpoint)
                self.assertEqual(restored['angles_deg'], cfg['angles_deg'])
                self.assertEqual(restored['speed_mm_s'], 3.)

    def test_three_stage_360_coarse_medium_fine_sweep_wrap_and_resume(self):
        config = load_config()[0]
        recipe = make_recipe(config, 'medium', 5, 'THREE-STAGE-WRAP', -16.95)
        cfg = kb_sweep_config(recipe, config['bench'], thrust_cfg=config['thrust_test'])
        self.assertEqual(cfg['force_sign'], -1)
        cfg['sim_true_b_deg'] = 357.0  # Near 0°/360° wrap-around boundary!

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / '电角度标定'
            cancel = threading.Event()
            seen_first = []

            def on_point_stop_mid(pt):
                seen_first.append(pt['latest']['b_deg'])
                # Stop mid-way through Stage 2 (12 coarse + 4 medium = 16 points)
                if len(seen_first) >= 16:
                    cancel.set()

            with self.assertRaises(InterruptedError):
                run_kb_b_sweep(
                    None, None, recipe, cfg, folder, cancel,
                    resume=False, simulate=True, simulated_origin=(100.0, 1),
                    on_point=on_point_stop_mid,
                )
            self.assertEqual(len(seen_first), 16)
            self.assertEqual(seen_first[:12], [float(a) for a in range(0, 360, 30)])
            # Around 0° coarse best, Stage 2 wraps into 335, 340, 345, 350...
            self.assertEqual(seen_first[12:16], [335.0, 340.0, 345.0, 350.0])

            # Resume from checkpoint: must measure only the remaining 14 angles without repeats!
            cancel2 = threading.Event()
            seen_resumed = []
            result = run_kb_b_sweep(
                None, None, recipe, cfg, folder, cancel2,
                resume=True, simulate=True, simulated_origin=(100.0, 1),
                on_point=lambda pt: seen_resumed.append((pt['latest']['stage'], pt['latest']['b_deg'])),
            )
            self.assertEqual(len(seen_resumed), 14)
            self.assertEqual([b for st, b in seen_resumed if st == 'medium'],
                             [355.0, 5.0, 10.0, 15.0, 20.0, 25.0])
            self.assertEqual([b for st, b in seen_resumed if st == 'fine'],
                             [351.0, 352.0, 353.0, 354.0, 356.0, 357.0, 358.0, 359.0])
            self.assertEqual(result['sweep_mode'], 'three_stage_360')
            self.assertEqual(result['coarse_best_b_deg'], 0.0)
            self.assertEqual(result['medium_best_b_deg'], 355.0)
            self.assertEqual(result['best_b_deg'], 357.0)
            self.assertLess(result['best_net_force_N'], -4.8)
            self.assertEqual(len(result['scan']), 30)
            # Final scan rows must be sorted ascending by b_deg for clean plots/tables.
            bs = [r['b_deg'] for r in result['scan']]
            self.assertEqual(bs, sorted(bs))
            self.assertEqual(len(set(bs)), 30)
            ready, reason = result_ready('elec_alignment', result, folder)
            self.assertTrue(ready, reason)

    def test_hall_fit_failure_not_masked_by_sampling_coverage(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            # When hall_fitted is explicitly False, surface the real Hall error rather than a false speed prompt.
            failed_hall = dict(
                hall_fitted=False,
                sampling_coverage=dict(sufficient=False, hall_recorded=0, hall_planned=112),
                notes=['霍尔位置标定失败：查表后的板端位置出现回折，请检查工件零点、磁栅方向和原始配对'],
            )
            ready, msg = result_ready('hall', failed_hall, folder)
            self.assertFalse(ready)
            self.assertIn('查表后的板端位置出现回折', msg)
            self.assertNotIn('降低速度', msg)

            # Genuine sampling shortage (hall_fitted not False) still reports continuous sampling shortage.
            sparse_only = dict(sampling_coverage=dict(sufficient=False))
            ready2, msg2 = result_ready('hall', sparse_only, folder)
            self.assertFalse(ready2)
            self.assertIn('数据不足', msg2)

    def test_folded_stroke_can_fit_group10_without_host_adc_model(self):
        import csv
        from prod_position_lut import datum_for_zero, make_result

        zero_rad = 1.5
        datum = datum_for_zero(zero_rad)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            # The return leg folds near the far end; the outbound fine knots stay ordered.
            rows = []
            seq = 1
            t = 0.0
            for direction, xs in (
                ('outbound', [-i * 0.05 for i in range(340)]),
                ('return', [-16.95 + i * 0.05 for i in range(340)]),
            ):
                for truth in xs:
                    if direction == 'outbound' or truth >= -15.6:
                        raw = truth * 1.0 - 0.15 * math.sin(truth * 0.4)
                        if truth == 0.0:
                            raw = 0.0
                    else:
                        # Fold back smoothly after rail-end extremum
                        apex_raw = -15.6 - 0.15 * math.sin(-15.6 * 0.4)
                        raw = apex_raw + 0.18 * (-15.6 - truth)
                    rows.append(dict(direction=direction, raw_mm=f'{raw:.6f}', truth_mm=f'{truth:.6f}',
                                     t=f'{t:.4f}', seq=str(seq)))
                    seq += 1
                    t += 0.02
            with (folder / 'position_lut_samples.csv').open('w', encoding='utf-8-sig', newline='') as f:
                w = csv.DictWriter(f, fieldnames=['direction', 'raw_mm', 'truth_mm', 't', 'seq'])
                w.writeheader()
                w.writerows(rows)

            metadata = dict(
                simulated=True,
                config=dict(
                    start_mm=0.0,
                    end_mm=-16.95,
                    step_mm=0.3,
                    position_datum=datum,
                    position_zero_rad=zero_rad,
                ),
            )
            settings = dict(passive_current_limit_counts=30.0)
            for size, node in (('中电机', 5), ('大电机', 3), ('小电机', 2)):
                with self.subTest(size=size):
                    result=make_result(folder, metadata, dict(motor_size=size, motor_id=node), settings)
                    self.assertIn('alignment_range',result['position_lut'])
                    self.assertNotIn('host_adc_path',result)
                    self.assertEqual(len(result['series']['position_mm']),len(rows))

    def test_electrical_angle_stationary_window_uses_point_one_for_new_and_resumed_runs(self):
        from unittest.mock import Mock, patch
        from bench_static_capture import StaticCapture
        from prod_kb_sweep import run_kb_b_sweep, kb_sweep_config

        config, _ = load_config()
        recipe = make_recipe(config, 'small', 1, 'KB-WINDOW', -12.4, small_firmware=True)
        cfg = kb_sweep_config(recipe, config['bench'])
        self.assertEqual(cfg['arrival_mm'], .1)
        with tempfile.TemporaryDirectory() as folder:
            for resume in (False, True):
                with patch('prod_kb_sweep._simulate_kb_sweep') as simulate:
                    run_kb_b_sweep(None, None, recipe, dict(cfg, arrival_mm=.05), folder,
                                   threading.Event(), simulate=True, resume=resume)
                    actual_cfg = simulate.call_args.args[1]
                    self.assertEqual(actual_cfg['arrival_mm'], .1)
                    self.assertEqual(simulate.call_args.kwargs['resume'], resume)
                runner = Mock(config=actual_cfg, _motion_since=None)
                for offset in (.057, -.057, .100000000001, -.1, .101, -.101, float('nan')):
                    with self.subTest(offset=offset, resume=resume):
                        runner.check.return_value = dict(
                            stepper=SimpleNamespace(state=2, alarm=0, speed_rps=0.),
                            scale=SimpleNamespace(value=offset))
                        with patch('bench_static_capture.time.monotonic', side_effect=[0., .01, .015, .03]):
                            if abs(offset) <= .100000001:
                                StaticCapture.wait(runner, .02, target=0.)
                            else:
                                with self.assertRaisesRegex(RuntimeError, '±0.100 mm'):
                                    StaticCapture.wait(runner, .02, target=0.)

    def test_kb_sweep_arrival_correction_and_resume_with_existing_arrivals_csv(self):
        from unittest.mock import patch
        from bench_stepper import Mechanics
        from prod_kb_sweep import _KbSweepMotion, _pair_stroke, kb_sweep_config

        config, _ = load_config()
        recipe = make_recipe(config, 'medium', 5, 'MEDIUM-SHORTFALL', -16.95, small_firmware=False)
        cfg = kb_sweep_config(recipe, config['bench'], thrust_cfg=config.get('thrust_test'))
        self.assertTrue(cfg['allow_arrival_correction'])

        mech = Mechanics(**config['bench']['mechanics'])
        c = dict(cfg, actual_speed_mm_s=1.0, scale_reference_mm=15905.356, scale_coordinate_sign=1)

        class Clock:
            now = 100.0

        clock = Clock()
        moves = []

        class FakeService:
            motion_inhibit = threading.Event()
            pos_mm = 0.0
            motor_pulse = 0
            seq = 0

            def error_totals(self):
                return {}

            def _guard_check(self):
                clock.now += 0.05
                self.seq += 1
                scale = SimpleNamespace(
                    seq=self.seq, t=clock.now, value=self.pos_mm,
                    reference_mm=15905.356, coordinate_sign=1,
                    accepted=True, filter_state='accepted',
                )
                stepper = SimpleNamespace(
                    seq=self.seq, t=clock.now, state=2, alarm=0,
                    speed_rps=0.0, position=self.motor_pulse, target=self.motor_pulse,
                )
                return {'scale': scale, 'stepper': stepper}

            def move_pulses(self, pulses, mechanics, start_mm, arrival_mm):
                moves.append(pulses)
                self.motor_pulse += pulses
                delta_mm = pulses * mechanics.mm_per_rev / mechanics.pulses_per_rev * mechanics.direction
                # First outbound move falls 0.129 mm short (-16.821 instead of -16.950),
                # matching the real bench shortfall; subsequent correction jog reaches target.
                if len(moves) == 1:
                    self.pos_mm = -16.821
                else:
                    self.pos_mm = start_mm + delta_mm
                clock.now += 0.2

        class FakeCan:
            motor_id = 5
            channel = '0'
            client = object()

            def check(self, max_age_s=0.6):
                pass

        service = FakeService()
        bench = SimpleNamespace(service=service)
        cancel = threading.Event()

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / '电角度标定'
            folder.mkdir()
            # Pre-seed position_arrivals.csv as left behind by a paused attempt before clicking 继续.
            (folder / 'position_arrivals.csv').write_text(
                'host_s,target_mm,start_mm,end_mm,commanded_pulses,motor_start_pulse,motor_end_pulse,remaining_mm,correction_index\n'
                '1.0,-16.95,0.0,-16.821,11300,0,11300,-0.129,0\n',
                encoding='utf-8-sig',
            )
            with patch('prod_kb_sweep.time.monotonic', side_effect=lambda: clock.now), \
                 patch('bench_travel.time.monotonic', side_effect=lambda: clock.now), \
                 patch('bench_travel.time.sleep', side_effect=lambda _dt: None), \
                 patch.object(cancel, 'wait', side_effect=lambda _dt: False):
                motion = _KbSweepMotion(bench, FakeCan(), mech, c, folder, cancel)
                try:
                    segs = motion.run_round_trip(0, '0 A 基线', None, powered=False, on_status=lambda _: None)
                finally:
                    motion.close()

            # Outbound took 2 moves (main move + automatic arrival correction) + 1 return move.
            self.assertGreaterEqual(len(moves), 3)
            self.assertAlmostEqual(service.pos_mm, 0.0, delta=0.05)
            self.assertIn('correction_start_t', segs[0])
            # Verify arrival log appended cleanly rather than raising FileExistsError.
            arrival_lines = (folder / 'position_arrivals.csv').read_text(encoding='utf-8-sig').splitlines()
            self.assertGreaterEqual(len(arrival_lines), 5)
            # Verify force sample after correction_start_t is tagged endpoint_correction (cruise=False).
            t_corr = segs[0]['correction_start_t'] + 0.01
            dummy_force = SimpleNamespace(t=t_corr, host_s=t_corr, value=-2.0, raw=-2000, unit='N', seq=1)
            dummy_scales = [
                SimpleNamespace(t=t_corr - 0.02, value=-16.82, absolute_mm=15905.356 - 16.82,
                                accepted=True, reference_mm=15905.356, coordinate_sign=1, seq=1),
                SimpleNamespace(t=t_corr + 0.02, value=-16.95, absolute_mm=15905.356 - 16.95,
                                accepted=True, reference_mm=15905.356, coordinate_sign=1, seq=2),
            ]
            dummy_motors = [
                SimpleNamespace(t=t_corr - 0.02, state=3, alarm=0, speed_rps=0.16, position=11300, seq=1),
                SimpleNamespace(t=t_corr + 0.02, state=3, alarm=0, speed_rps=0.16, position=11386, seq=2),
            ]
            dummy_can = [
                SimpleNamespace(t=t_corr - 0.02, packet=dict(telemetry_format='TLM3', id_meas=0.0, iq_meas=0.0, iq_ref=0.0, pos_act=-16.82, mcu_temperature_c=30.0)),
                SimpleNamespace(t=t_corr + 0.02, packet=dict(telemetry_format='TLM3', id_meas=0.0, iq_meas=0.0, iq_ref=0.0, pos_act=-16.95, mcu_temperature_c=30.0)),
            ]
            row = _pair_stroke(dummy_force, dummy_scales, dummy_motors, dummy_can, segs[0], c, mech, None, None, 0.0)
            self.assertFalse(row['cruise'])
            self.assertEqual(row['phase'], 'endpoint_correction')


if __name__ == '__main__':
    unittest.main()
