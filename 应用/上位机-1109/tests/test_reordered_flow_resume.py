"""Compatibility of saved three-stage and thrust-second workpieces with the current order."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]

from prod_continue import prepare_continue
from prod_report import CATEGORY
from prod_sequence import SequenceController


class ReorderedFlowResumeTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.recipe = dict(serial='saved', profile='large', motor_id=3,
                           start_mm=0., end_mm=-19., settings={})
        self.records = {}
        self.session = SimpleNamespace(folder=self.folder, layout=2, simulate=False,
            data=dict(serial='saved', recipe=self.recipe, measurements=self.records),
            recipe_for=lambda task: self.recipe)
        # Capture validators have their own acquisition fixtures. Here their
        # responses determine which stages the continuation may reuse.
        patcher = patch('prod_continue._completed')
        self.validated = patcher.start()
        self.addCleanup(patcher.stop)

    def record(self, task, state):
        (self.folder/CATEGORY[task]).mkdir()
        self.records[task] = dict(folder=CATEGORY[task], state=state)

    def plan(self, task):
        return prepare_continue(self.session, self.recipe, task, False)

    def test_three_stage_workpiece_resumes_angle_then_offers_thrust(self):
        self.record('hall', 'completed')
        self.record('phase_hall', 'completed')
        self.record('elec_alignment', 'failed')
        plan = self.plan('elec_alignment')
        self.assertEqual(plan['completed'], {'hall', 'phase_hall'})
        self.assertTrue(plan['resume'])
        flow = SequenceController()
        flow.continue_at('elec_alignment', plan['completed'])
        flow.finish('elec_alignment', 'completed', token=flow.begin_task())
        self.assertEqual(flow.current, 'thrust_scan')

    def test_thrust_from_old_second_slot_is_skipped_once_validated(self):
        self.record('hall', 'completed')
        self.record('thrust_scan', 'completed')
        plan = self.plan('phase_hall')
        self.assertFalse(plan['resume'])
        self.assertEqual({call.args[1] for call in self.validated.call_args_list},
                         {'hall', 'thrust_scan'})
        flow = SequenceController()
        flow.continue_at('phase_hall', plan['completed'])
        flow.finish('phase_hall', 'completed', token=flow.begin_task())
        self.assertEqual(flow.current, 'elec_alignment')
        flow.finish('elec_alignment', 'completed', token=flow.begin_task())
        self.assertEqual(flow.phase, 'completed')

    def test_stopped_second_slot_keeps_checkpoint_until_last_stage(self):
        self.record('hall', 'completed')
        self.record('thrust_scan', 'stopped')
        with self.assertRaisesRegex(ValueError, '电流对霍尔影响'):
            self.plan('thrust_scan')
        plan = self.plan('phase_hall')
        self.assertFalse(plan['resume'])
        self.assertEqual(plan['completed'], {'hall'})
        self.record('phase_hall', 'completed')
        self.record('elec_alignment', 'completed')
        plan = self.plan('thrust_scan')
        self.assertTrue(plan['resume'])
        self.assertEqual(plan['completed'], {'hall', 'phase_hall', 'elec_alignment'})
        self.assertEqual(self.records['thrust_scan']['state'], 'stopped')


if __name__ == '__main__':
    unittest.main()
