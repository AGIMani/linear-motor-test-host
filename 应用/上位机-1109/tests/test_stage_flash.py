"""Offline stage transitions using the real 0x20E serializer and an in-memory board."""
import math
import json
import csv
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]

from prod_position_lut import ensure_lut_table
from prod_position_protocol import elec_lut_crc
from prod_stage_flash import save_stage_receipt, verify_stage
from test_kb_sweep_and_flash_flow import FakeBoard0x20ELink


class StageFlashTests(unittest.TestCase):
    def setUp(self):
        self.can = FakeBoard0x20ELink()
        self.can.zero_from_flash = 1
        self.can.read_elec_lut = Mock(return_value=dict(enabled=False))
        self.recipe = dict(serial='大测试', profile='large', motor_id=3, start_mm=0., end_mm=-19.,
                           settings={'current_zero_limit_A': .05})
        self.table = ensure_lut_table(dict(enable=1, count=4, zero_rad=0., codes=[0, 1, -1, 0]))
        self.results = {
            'hall': dict(position_lut=self.table),
            'phase_hall': dict(fits=[dict(phase=phase, channel=channel, leg='increase', valid=True,
                k_counts_per_A=-40., current_min_A=-3., current_max_A=3., target_position_mm=-9.)
                for phase, channel in [('A', 'hall_sin'), ('B', 'hall_cos')]]),
            'elec_alignment': dict(calibration_schema='kb_b_sweep_v1', measurement_complete=True, recipe=self.recipe,
                best_b_deg=155., best_k_board=0.475844531, best_b_board=2.6814382076263428,
                position_datum=self.table['datum'],
                position_lut_count=self.table['count'], position_lut_crc=self.table['crc32'])}
        self.records = {k: dict(state='completed', started='test-'+k, result=v) for k,v in self.results.items()}
        self.session = SimpleNamespace(simulate=False, data={'serial': '大测试', 'measurements':self.records},
                                       recipe_for=lambda _task: self.recipe)

    def run_gate(self, task):
        return verify_stage(task, self.session, self.recipe, can=self.can, simulated_flash=None)

    def test_medium_phase_scan_verifies_scale_reference_without_writing_group10(self):
        from prod_report import workpiece_flash_rows
        from prod_stage_flash import save_manual_readback

        self.recipe.update(serial='中1', profile='medium', motor_size='中电机', motor_id=2, end_mm=.2)
        self.can.motor_id = 2
        self.session.data.update(serial='中1', recipe=self.recipe, simulated=False)
        points = [0., .1, .2]
        adc = [[1600, 2100], [1610, 2103], [1620, 2104]]
        datum = self.table['datum']
        hall = dict(hall_fitted=True, simulated=False, recipe=dict(self.recipe), profile={'motor_size': '中电机'},
                    host_adc_path=dict(version=1, step_mm=.1, datum=datum, zero_rad=0., node=2,
                                       position_mm=points, adc=adc, outbound_counts=[1]*3),
                    comparison_frame={'datum': datum}, validation_stroke_mm=[0., .2],
                    series=dict(position_mm=points+points[::-1], corrected_mm=points+points[::-1],
                                direction=['outbound']*3+['return']*3, adc=adc+adc[::-1]),
                    metrics={'return_validation': {'after': {'rmse_mm': 0., 'max_abs_mm': 0.}}})
        self.records['hall'].update(result=hall, started='2026-12-04T12:00:00')
        with patch.object(self.can, 'save_position_table') as write, patch.object(self.can, 'read_position_table') as read:
            receipt = self.run_gate('phase_hall')
            self.assertEqual(receipt['phase_hall_scale_reference']['source_started'], self.records['hall']['started'])
            self.assertEqual(receipt['phase_hall_scale_reference']['position_source'], 'magnetic_scale')
            self.assertEqual(receipt['zero_unification']['datum'], datum)
            self.assertNotIn('position_lut_group10', receipt)
            with tempfile.TemporaryDirectory() as folder:
                self.session.folder = Path(folder)
                save_stage_receipt(self.session, receipt)
                row = workpiece_flash_rows(folder, self.session.data)['lut']
                self.assertIn('磁栅定位', row[1])
                self.assertIn('零点已核对', row[2])
                save_manual_readback(self.session, dict(node=2, simulated=False, zero_group7=receipt['zero_unification']))
                self.assertIn('磁栅定位', workpiece_flash_rows(folder, self.session.data)['lut'][1])
            with self.assertRaisesRegex(ValueError, '一维位置表'):
                self.run_gate('elec_alignment')
            self.can.zero_rad = .3
            with self.assertRaisesRegex(ValueError, '零点'):
                self.run_gate('phase_hall')
            self.can.zero_rad = 0.
            hall['series']['corrected_mm'][-1] += .1
            with self.assertRaisesRegex(ValueError, '实测回程'):
                self.run_gate('phase_hall')
            hall['series']['corrected_mm'][-1] -= .1
            self.recipe.update(profile='small', motor_size='小电机')
            with self.assertRaisesRegex(ValueError, '一维位置表'):
                self.run_gate('phase_hall')
            write.assert_not_called()
            read.assert_not_called()

    def test_folded_hall_uses_the_same_limited_table_on_retry_and_for_following_motion(self):
        for profile, size, node, travel, pitch in (
                ('large', '大电机', 3, -19., 13.), ('medium', '中电机', 2, -16.95, 17.),
                ('small', '小电机', 2, -12.4, 12.4)):
            for ambiguous in (False, True):
                with self.subTest(profile=profile, ambiguous=ambiguous):
                    self._check_folded_hall(profile, size, node, travel, pitch, ambiguous)

    def _check_folded_hall(self, profile, size, node, travel, pitch, ambiguous):
        from threading import Event
        from prod_calibration import analyze_capture
        from prod_config import load_config
        from prod_kb_sweep import kb_sweep_config, run_kb_b_sweep
        from prod_sequence import result_ready
        from prod_vector_scan import vector_scan_config
        from test_hall_adc_path import AdcPathTests

        self.recipe.update(serial='FOLD-TEST', profile=profile, motor_size=size, motor_id=node,
                           end_mm=travel, nominal_pitch_mm=pitch)
        self.recipe['settings']['passive_current_limit_counts'] = 30
        self.session.simulate = True
        self.session.data.update(serial=self.recipe['serial'], recipe=self.recipe, simulated=True)
        with tempfile.TemporaryDirectory() as folder:
            self.session.folder = Path(folder)
            raw = self.session.folder/'hall'/'原始数据'
            raw.mkdir(parents=True)
            meta = AdcPathTests().make_capture(raw, sign=-1, ambiguous=ambiguous)
            meta['config'].update(can_motor_id=node, motor_size=size, end_mm=travel,
                                  position_zero_rad=0., position_datum=self.table['datum'])
            meta['hall_position'] = {'profile': {'motor_size': size}}
            (raw/'config.json').write_text(json.dumps(meta), encoding='utf8')
            (raw/'result.json').write_text('{"state":"completed","planned_points":2}', encoding='utf8')
            (raw/'hall_step_points.csv').write_text(
                'point_index,direction,magnetic_relative_mm,hall_count\n1,outbound,0,5\n2,return,0,5\n', encoding='utf8')
            (raw/'point_hall_samples.csv').write_text('point_index,sin_raw,cos_raw\n' +
                '1,1500,2100\n'*5 + '2,1500,2100\n'*5, encoding='utf8')
            samples = raw/'position_lut_samples.csv'
            with samples.open(encoding='utf8', newline='') as stream:
                rows = list(csv.DictReader(stream))
            def write_samples():
                with samples.open('w', encoding='utf8', newline='') as stream:
                    writer = csv.DictWriter(stream, fieldnames=rows[0])
                    writer.writeheader()
                    writer.writerows(rows)
            for row in rows:
                for key in ('raw_mm', 'truth_mm'):
                    row[key] = abs(travel)/2 * float(row[key])
            write_samples()
            hall = analyze_capture(raw, 'hall', self.recipe['settings'])
            hall.update(hall_fitted=True, recipe=self.recipe, simulated=True)
            self.records['hall'].update(folder='hall', result=hall)
            flash = {}
            zero = dict(datum=self.table['datum'], zero_rad=0., from_flash=1)
            def gate(stage):
                return verify_stage(stage, self.session, self.recipe, can=None, simulated_flash=flash, zero_receipt=zero)
            phase = gate('phase_hall')
            self.assertIn('position_lut_group10' if ambiguous else 'phase_hall_scale_reference', phase)
            proof = gate('elec_alignment')
            self.assertEqual(proof['position_lut_group10']['reused'], ambiguous)
            self.assertTrue(gate('elec_alignment')['position_lut_group10']['reused'])
            table = hall['position_lut' if ambiguous else 'alignment_position_lut']
            self.assertEqual(flash['group10_lut', node]['codes'], table['codes'])
            board = FakeBoard0x20ELink(node)
            board.zero_from_flash = 1
            self.assertTrue(board.save_position_table(table, verify_zero=True)['verified'])
            self.assertEqual(board.read_position_table()['codes'], table['codes'])
            bench = load_config()[0]['bench']
            cfg = kb_sweep_config(self.recipe, bench, preflight_flash=proof)
            self.assertEqual([cfg['start_mm'], cfg['end_mm']], table['alignment_range']['stroke_mm'])
            self.assertTrue(.58*abs(travel) < abs(cfg['end_mm']) < .70*abs(travel))
            self.assertEqual(self.recipe['end_mm'], travel)
            with self.assertRaisesRegex(ValueError, '不匹配'):
                kb_sweep_config(self.recipe, bench, preflight_flash=dict(proof, profile='small' if profile != 'small' else 'medium'))
            if profile == 'medium':
                legacy = {k:v for k,v in proof.items() if k != 'profile'}
                self.assertEqual(kb_sweep_config(self.recipe, bench, preflight_flash=legacy)['end_mm'], cfg['end_mm'])
            angle_folder = self.session.folder/'angle'
            sweep = run_kb_b_sweep(None, None, self.recipe, cfg, angle_folder, Event(), simulate=True)
            self.assertEqual(result_ready('elec_alignment', sweep, angle_folder), (True, ''))
            self.assertTrue(sweep['force_preview'])
            self.assertTrue(all(cfg['end_mm'] <= p['position_mm'] <= 0 for p in sweep['force_preview']))
            self.records['elec_alignment']['result'] = sweep
            next_proof = gate('thrust_scan')
            next_cfg = vector_scan_config(self.recipe, bench, task='thrust_scan', preflight_flash=next_proof)
            self.assertEqual(next_cfg['end_mm'], cfg['end_mm'])
            sweep['scan_config'] = dict(cfg, end_mm=travel)
            with self.assertRaisesRegex(ValueError, '实际扫描行程'):
                gate('thrust_scan')
            rows[70]['raw_mm'] += .01
            write_samples()
            with self.assertRaisesRegex(ValueError, '重放不一致'):
                gate('elec_alignment')

    def test_three_ordered_gates_and_group9_independent_readback(self):
        with patch.object(self.can, 'save_position_table', wraps=self.can.save_position_table) as write_table:
            step2 = self.run_gate('phase_hall')
            self.assertFalse(step2['position_lut_group10']['reused'])
            self.assertFalse(any(self.can.group_from_flash.values()))
            self.assertEqual(self.can.flash_kb_writes, 0)
            step3 = self.run_gate('elec_alignment')
            self.assertTrue(step3['position_lut_group10']['reused'])
            self.assertTrue(all(self.can.group_from_flash.values()))
            self.assertIn('current_comp_groups2_5', step3)
            self.assertEqual(self.can.flash_kb_writes, 0)
            write_table.assert_called_once()
        with patch.object(self.can, 'read_elec_kb', wraps=self.can.read_elec_kb) as reads:
            step4 = self.run_gate('thrust_scan')
            self.assertEqual(reads.call_count, 2)
            self.assertFalse(step4['elec_kb_group9']['reused'])
            self.assertEqual(step4['elec_kb_group9']['source_started'], 'test-elec_alignment')
            self.assertTrue(self.run_gate('thrust_scan')['elec_kb_group9']['reused'])
            self.assertEqual(reads.call_count, 3)
            self.assertEqual(self.can.flash_kb_writes, 1)
        with tempfile.TemporaryDirectory() as tmp:
            self.session.folder=Path(tmp)
            self.assertEqual(step2['position_lut_group10']['before_stage2_at'], step2['timestamp'])
            step3['position_lut_group10']['timestamp'] = 'later verification'
            save_stage_receipt(self.session, step2)
            save_stage_receipt(self.session, step3)
            self.assertEqual(step3['position_lut_group10']['before_stage2_at'], step2['timestamp'])
            self.assertEqual(step3['position_lut_group10']['timestamp'], 'later verification')
            self.records['phase_hall']['started']='replacement'
            save_stage_receipt(self.session, step4)
            self.assertEqual(step4['position_lut_group10']['before_stage2_at'], step2['timestamp'])
            self.assertNotIn('current_comp_groups2_5', step4)

    def test_only_unpersisted_or_changed_current_groups_are_written_on_retry(self):
        self.run_gate('phase_hall')
        with patch.object(self.can, '_save_float_group', wraps=self.can._save_float_group) as writes:
            self.assertEqual(self.run_gate('elec_alignment')['current_comp_groups2_5']['written_groups'], [2,3,4,5])
            writes.reset_mock()
            self.assertTrue(self.run_gate('elec_alignment')['current_comp_groups2_5']['reused'])
            writes.assert_not_called()
            self.can.group_from_flash[3] = 0
            self.can.flash_groups[5] = (1.,)*9
            self.assertEqual(self.run_gate('elec_alignment')['current_comp_groups2_5']['written_groups'], [3,5])
            self.assertEqual(writes.call_count, 2)

    def test_stage_four_reuses_the_measured_ruler_corrected_group9_value(self):
        self.run_gate('phase_hall')
        record = self.results['elec_alignment']
        old_b = record['best_b_board']
        self.can.flash_kb = struct.unpack('<2f', struct.pack('<2f', record['best_k_board'], old_b))
        self.can.kb_from_flash = 1
        receipt = self.run_gate('thrust_scan')['elec_kb_group9']
        expected = struct.unpack('<2f', struct.pack('<2f', record['best_k_board'], old_b))
        self.assertTrue(receipt['reused'])
        self.assertEqual(self.can.flash_kb, expected)
        self.assertEqual((receipt['candidate_b_deg'], receipt['b_rad']), (155., expected[1]))
        self.assertEqual(record['best_b_board'], old_b)
        self.assertTrue(self.run_gate('thrust_scan')['elec_kb_group9']['reused'])
        self.assertEqual(self.can.flash_kb_writes, 0)

    def test_wrong_zero_and_missing_output_block_before_flash_write(self):
        self.can.zero_rad=0.4
        with self.assertRaisesRegex(ValueError, '零点'):
            self.run_gate('phase_hall')
        self.assertEqual(self.can.flash_lut['count'],0)
        self.can.zero_rad=0.
        self.records['elec_alignment']['state']='failed'
        with self.assertRaisesRegex(ValueError, '已完成'):
            self.run_gate('thrust_scan')
        self.assertEqual(self.can.flash_kb_writes,0)

    def test_recalibrated_inputs_cannot_reuse_old_electrical_angle(self):
        self.run_gate('phase_hall')
        preflight = self.run_gate('elec_alignment')
        self.results['elec_alignment']['preflight_flash'] = preflight
        self.results['phase_hall']['fits'][0]['k_counts_per_A'] = 25.
        with self.assertRaisesRegex(ValueError, '电流补偿'):
            self.run_gate('thrust_scan')
        self.assertEqual(self.can.flash_kb_writes,0)

    def test_group9_and_optional_lut_readback_failure_blocks_entry(self):
        self.run_gate('phase_hall')
        with patch.object(self.can, 'read_elec_kb', return_value={'from_flash':0}):
            with self.assertRaisesRegex(ValueError, '独立回读'):
                self.run_gate('thrust_scan')
        lut=dict(datum=self.table['datum'], first_index=0, delta_01mrad=[0,1,-1])
        lut['crc32']=elec_lut_crc(lut)
        self.results['elec_alignment']['elec_angle_lut']=lut
        self.can.save_elec_lut=Mock()
        with self.assertRaisesRegex(ValueError, '残差表'):
            self.run_gate('thrust_scan')
        self.can.save_elec_lut.assert_called_once()
        self.can.read_elec_lut.return_value=dict(datum=lut['datum'],first_index=0,count=3,crc32=lut['crc32'],
                                                  enabled=True,from_flash=True)
        self.assertTrue(self.run_gate('thrust_scan')['elec_kb_group9']['elec_lut']['reused'])
        self.can.save_elec_lut.assert_called_once()

    def test_disabled_calibration_lut_switches_off_active_residuals(self):
        self.run_gate('phase_hall')
        self.can.set_elec_lut_enable_ram=Mock()
        self.can.read_elec_lut.side_effect=[dict(enabled=True), dict(enabled=False)]
        self.assertFalse(self.run_gate('thrust_scan')['elec_kb_group9']['elec_lut']['enabled'])
        self.can.set_elec_lut_enable_ram.assert_called_once_with(False)
