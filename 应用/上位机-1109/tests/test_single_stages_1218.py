"""Single-run Flash gates using the protocol emulator, without a motor."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import test_stage_flash as fixture
from prod_phase_resume import phase_comp_source, phase_origin_task
from prod_stage_flash import save_stage_receipt, cos
from prod_report import SUMMARY_DIR
from prod_sequence import SequenceController


class SingleStagesTests(unittest.TestCase):
    def make(self, profile='large'):
        f = fixture.StageFlashTests()
        f.setUp()
        f.recipe['profile'] = profile
        f.session.data['recipe'] = f.recipe
        f.records['phase_hall']['standalone'] = True
        f.results['phase_hall']['state'] = 'completed'
        return f

    def test_every_profile_writes_only_comp_and_verifies_all_points(self):
        for profile in ('large', 'medium', 'small'):
            with self.subTest(profile=profile):
                f = self.make(profile)
                f.records.pop('hall')
                f.records.pop('elec_alignment')
                with patch.object(f.can, 'save_position_table') as lut:
                    r = f.run_gate('phase_comp')
                    comp = r['current_comp_groups2_5']
                    self.assertEqual(comp['written_groups'], [2, 3, 4, 5])
                    self.assertTrue(comp['verified'])
                    self.assertEqual([len(v) for v in comp['groups'].values()], [9]*4)
                    self.assertTrue(f.run_gate('phase_comp')['current_comp_groups2_5']['reused'])
                    f.can.group_from_flash[3] = 0
                    f.can.flash_groups[4] = (0.5,)*9
                    self.assertEqual(f.run_gate('phase_comp')['current_comp_groups2_5']['written_groups'], [3, 4])
                    self.assertEqual(f.can.flash_kb_writes, 0)
                    lut.assert_not_called()
                    self.assertNotIn(cos.KEY, r)

    def test_incomplete_or_unsafe_capture_is_never_written(self):
        for change in ({'state': 'stopped'}, {'stop_errors': ['未停止']}, {'fits': []}):
            f = self.make()
            f.results['phase_hall'].update(change)
            with patch.object(f.can, 'save_current_compensation') as write, self.assertRaises(ValueError):
                f.run_gate('phase_comp')
            write.assert_not_called()

    def test_bad_readback_cannot_be_marked_complete(self):
        f = self.make()
        for proof in (dict(verified=False), dict(verified=True, groups={2:[0.]*9})):
            with patch.object(f.can, 'save_current_compensation', return_value=proof):
                with self.assertRaisesRegex(ValueError, '独立回读'):
                    f.run_gate('phase_comp')

    def test_retry_only_rechecks_and_stays_on_selected_task(self):
        flow = SequenceController()
        flow.start_single('phase_hall', completed=['hall','elec_alignment','thrust_scan'])
        token = flow.begin_task()
        self.assertEqual(flow.finish('phase_hall', 'completed', token=token), 'verify_comp')
        flow.phase = 'error'
        flow.retry_current(restart=True)
        self.assertEqual(flow.stage_task, 'phase_comp')
        with self.assertRaises(RuntimeError):
            flow.begin_task()
        self.assertEqual(flow.finish_single_check('phase_hall'), 'completed')
        self.assertIsNone(flow.current)
        self.assertTrue(all(s == 'done' for s in flow.states.values()))
        with self.assertRaises(RuntimeError):
            flow.finish_single_check('phase_hall')

    def test_single_comp_preserves_original_receipts_but_cannot_authorize_them(self):
        f = self.make()
        with tempfile.TemporaryDirectory() as d:
            f.session.folder = Path(d)
            save_stage_receipt(f.session, f.run_gate('elec_alignment'))
            save_stage_receipt(f.session, f.run_gate('thrust_scan'))
            path = Path(d)/SUMMARY_DIR/'参数下发Flash校验.json'
            prior = json.loads(path.read_text('utf-8-sig'))
            f.records['phase_hall']['started'] = 'new phase'
            data = copy.deepcopy(f.records)
            receipt = f.run_gate('phase_comp')
            save_stage_receipt(f.session, receipt)
            saved = json.loads(path.read_text('utf-8-sig'))
            for key in ('position_lut_group10', 'elec_kb_group9', 'zero_unification'):
                self.assertEqual(saved[key], prior[key])
                self.assertNotIn(key, receipt)
            self.assertEqual(saved['current_comp_groups2_5']['source_started'], 'new phase')
            self.assertEqual(f.records, data)

    def test_phase_pending_is_bound_to_values_and_original_origin(self):
        f = self.make()
        source = phase_comp_source(f.records['phase_hall'])
        f.results['phase_hall']['fits'][0]['k_counts_per_A'] *= 2
        self.assertNotEqual(source, phase_comp_source(f.records['phase_hall']))
        with tempfile.TemporaryDirectory() as d:
            f.session.folder = Path(d)
            (Path(d)/'流程状态.json').write_text(json.dumps(dict(current='phase_hall', single_task='phase_hall',
                single_phase_pending=True, simulated=False)), 'utf-8')
            self.assertEqual(phase_origin_task(f.session, None), 'phase_hall')
