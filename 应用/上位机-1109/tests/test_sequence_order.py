"""Sequence and saved-result checks for the four automatic production nodes."""
import copy
import json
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
from prod_sequence import AUTO_TASKS, ORDER, SequenceController


class SequenceOrderTests(unittest.TestCase):
    def test_four_automatic_nodes_finish_in_order(self):
        flow = SequenceController()
        self.assertEqual(ORDER, ('hall', 'phase_hall', 'elec_alignment', 'thrust_scan'))
        self.assertEqual(AUTO_TASKS, ORDER)
        self.assertEqual(flow.start(), 'start_next')
        for task in ORDER:
            self.assertEqual((flow.current, flow.phase), (task, 'waiting'))
            self.assertEqual(flow.finish(task, 'completed', token=flow.begin_task()),
                             'completed' if task == ORDER[-1] else 'start_next')
        self.assertTrue(all(v == 'done' for v in flow.states.values()))

    def test_single_node_does_not_advance(self):
        for task in ORDER:
            flow = SequenceController()
            flow.start_single(task)
            action = flow.finish(task, 'completed', token=flow.begin_task())
            if task == 'hall':
                self.assertEqual(action, 'verify_hall')
                self.assertTrue(flow.single_hall_pending)
                self.assertEqual(flow.current, 'hall')
                self.assertEqual(flow.states['hall'], 'active')
                action = flow.finish_hall_check()
            elif task == 'phase_hall':
                self.assertEqual(action, 'verify_comp')
                self.assertTrue(flow.single_phase_pending)
                self.assertEqual(flow.stage_task, 'phase_comp')
                with self.assertRaises(RuntimeError):
                    flow.begin_task()
                action = flow.finish_single_check(task)
            self.assertEqual(action, 'completed')
            self.assertEqual([key for key,value in flow.states.items() if value == 'done'], [task])

    def test_continue_requires_previous_nodes(self):
        flow = SequenceController()
        for task in ORDER[1:]:
            with self.assertRaisesRegex(ValueError, '前序'):
                flow.continue_at(task)
        flow.continue_at('phase_hall', completed={'hall'})
        flow.finish('phase_hall', 'completed', token=flow.begin_task())
        self.assertEqual(flow.current, 'elec_alignment')
        self.assertNotIn('thrust', flow.states)

    def test_stale_terminal_event_is_ignored_even_if_node_is_reused(self):
        flow = SequenceController()
        flow.start()
        stale = flow.begin_task()
        flow.cancel()
        flow.start()
        fresh = flow.begin_task()
        self.assertGreater(fresh, stale)
        self.assertEqual(flow.finish('hall', 'completed', token=stale), 'ignore')
        self.assertEqual(flow.finish('hall', 'completed', token=fresh), 'start_next')
        self.assertEqual(flow.current, 'phase_hall')

    def test_protection_and_missing_exports_stop_at_first_node(self):
        for state, ready in [('failed', True), ('completed', False)]:
            flow = SequenceController()
            flow.start()
            self.assertEqual(flow.finish(ORDER[0], state, ready=ready, retryable=False, token=flow.begin_task()), 'error')
            self.assertEqual((flow.current, flow.states['phase_hall']), (ORDER[0], 'pending'))
            self.assertEqual(flow.retry_current(restart=True), 'start_next')

    def test_retryable_final_stage_retains_its_retry_budget(self):
        flow = SequenceController(max_retries=1)
        flow.continue_at('thrust_scan', completed=ORDER[:-1])
        self.assertEqual(flow.finish('thrust_scan', 'failed', token=flow.begin_task()), 'retry')
        self.assertEqual(flow.finish('thrust_scan', 'failed', token=flow.begin_task()), 'error')
        self.assertEqual(flow.retry_current(restart=True), 'start_next')
        self.assertEqual(flow.retries['thrust_scan'], 0)


class ContinueOrderTests(unittest.TestCase):
    recipe = dict(serial='order-test',profile='medium',motor_id=2,start_mm=0.,end_mm=-16.95)

    def session(self, root):
        recipe = copy.deepcopy(self.recipe)
        return SimpleNamespace(folder=Path(root),layout=2,simulate=True,
            data=dict(serial=recipe['serial'],recipe=recipe,measurements={}),
            recipe_for=lambda task:copy.deepcopy(recipe))

    def test_fresh_sequence_starts_at_first_node_and_single_nodes_are_independent(self):
        self.assertEqual(prepare_continue(None,self.recipe,ORDER[0],True)['completed'],set())
        for task in ORDER[1:]:
            with self.assertRaises(ValueError):
                prepare_continue(None,self.recipe,task,True)
            self.assertFalse(prepare_continue(None,self.recipe,task,True,single=True)['resume'])

    def test_old_completed_attraction_round_is_rejected_as_completed_alignment(self):
        with tempfile.TemporaryDirectory() as root:
            session = self.session(root)
            category = CATEGORY['elec_alignment']
            path = Path(root)/category
            (path/'历史轮次').mkdir(parents=True)
            (path/'结果.json').write_text(json.dumps(dict(calibration_schema='scale_electrical_alignment_v1')), encoding='utf8')
            session.data['measurements']['elec_alignment'] = dict(state='completed',folder=category,latest_round='历史轮次')
            with self.assertRaises(ValueError):
                prepare_continue(session,self.recipe,'elec_alignment',True,single=True)
            with self.assertRaises(ValueError):
                prepare_continue(session,self.recipe,'elec_alignment',True)

    def test_saved_exports_validated_for_each_reused_node(self):
        with tempfile.TemporaryDirectory() as root:
            session = self.session(root)
            for task in ORDER:
                session.data['measurements'][task] = dict(state='completed')
            with patch('prod_continue._completed') as check:
                plan = prepare_continue(session,self.recipe,ORDER[-1],True)
            self.assertEqual(plan['completed'],set(ORDER))
            self.assertEqual([call.args[1] for call in check.call_args_list],list(ORDER))

    def test_pending_vector_does_not_block_resuming_its_hall_baseline(self):
        with tempfile.TemporaryDirectory() as root:
            session = self.session(root)
            hall_folder = Path(root)/CATEGORY['hall']
            hall_folder.mkdir()
            session.data['measurements'] = {
                'hall': dict(state='stopped', folder=hall_folder.name),
                'elec_alignment': dict(state='completed', folder=CATEGORY['elec_alignment'])}
            with patch('prod_continue._completed', side_effect=ValueError('待校正')), \
                 patch('prod_continue._hall_resume', return_value=[1, 2, 3, 4]):
                plan = prepare_continue(session, self.recipe, 'hall', True)
            self.assertTrue(plan['resume'])
            self.assertNotIn('elec_alignment', plan['completed'])

    def test_interrupted_vector_scan_resumes_by_starting_a_full_new_round(self):
        with tempfile.TemporaryDirectory() as root:
            session = self.session(root)
            task = 'elec_alignment'
            folder = Path(root)/CATEGORY[task]
            folder.mkdir()
            session.data['measurements'][task] = dict(state='running', folder=folder.name)
            plan = prepare_continue(session,self.recipe,task,True,single=True)
            self.assertTrue(plan['resume'])
            self.assertEqual(plan['stopped_tasks'], [task])
            self.assertNotIn(task,plan['completed'])


if __name__ == '__main__':
    unittest.main()
