"""Legacy thrust shutdown compatibility and production scan failure handling."""
from functools import partial
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_sequence import SequenceController
from prod_sequence_ui import SequencePanel

ZERO_ERROR = '关闭后零电流未确认，请检查电源和 CAN；本轮中止'
CAN_ERROR = 'CAN 遥测已过期（超过 1 s 没有新帧），请检查总线与被测电机供电；关闭驱动：'+ZERO_ERROR


class Variable:
    def __init__(self, value=''):self.value = value
    def set(self, value):self.value = value
    def get(self):return self.value


class OriginalThrustTests(unittest.TestCase):
    def test_old_thrust_cannot_be_launched_or_continued_from_current_cards(self):
        from prod_sequence import ORDER
        from prod_recipes import TASKS
        self.assertNotIn('thrust',ORDER)
        self.assertNotIn('thrust',TASKS)
        for method in ('start_single','continue_at'):
            with self.subTest(method=method):
                controller=SequenceController()
                with self.assertRaises(ValueError):
                    getattr(controller,method)('thrust')
                self.assertFalse(controller.active)
                self.assertIsNone(controller.current)

    def test_shutdown_and_can_errors_stop_combined_experiment_on_first_failure(self):
        for single in (True,False):
            for error in (ZERO_ERROR,CAN_ERROR):
                with self.subTest(single=single,error=error):
                    flow=SequenceController()
                    if single:
                        flow.start_single('elec_alignment')
                    else:
                        flow.start()
                        for stage in ('hall', 'phase_hall'):
                            self.assertEqual(flow.current, stage)
                            self.assertEqual(flow.finish(stage, 'completed', token=flow.begin_task(stage)), 'start_next')
                        self.assertEqual(flow.current, 'elec_alignment')
                    token=flow.begin_task('elec_alignment')
                    h=NS(sequence=flow,fault_latched=False,sequence_due=0.,sequence_resume=False,
                         sequence_status=Variable(),_sequence_save_state=Mock(),_sequence_render=Mock(),
                         _sequence_invalidate_firmware_check=Mock(),_sequence_launch=Mock())
                    with patch('prod_sequence_ui.messagebox.showerror') as popup:
                        SequencePanel._sequence_finished(h,'elec_alignment','failed',error,token,retryable=False)
                    self.assertEqual(popup.call_args.args[1],error)
                    self.assertEqual(flow.phase,'error')
                    self.assertEqual(flow.retries['elec_alignment'],0)
                    h._sequence_launch.assert_not_called()
                    with self.assertRaises(RuntimeError):
                        flow.begin_task()

    def test_current_hall_worker_keeps_its_sampling_retry_budget_and_checkpoint(self):
        flow=SequenceController()
        flow.start_single('phase_hall')
        for expected in ('retry','retry','retry','error'):
            token=flow.begin_task()
            self.assertEqual(flow.finish('phase_hall','failed','采样不足',token=token,retryable=True),expected)
        self.assertEqual(flow.retries['phase_hall'],3)
        recipe={'serial':'103','profile':'large','motor_id':3}
        h=NS(sequence=flow,busy=False,closing=False,fault_latched=False,sequence_recipe=recipe,recipe=lambda:dict(recipe),
             sequence_channel='0',channel=Variable('0'),sequence_remeasure_pending=None,
             session=NS(data={'measurements':{'phase_hall':{'state':'failed'}}}),sequence_ota_attempt_id=None,
             workpiece_ready=Variable(True),bench_connected=lambda:True,sequence_power=Variable(False),
             sequence_status=Variable(),_sequence_invalidate_firmware_check=Mock(),show_page=Mock(),
             _sequence_save_state=Mock(),_sequence_render=Mock(),start_test=Mock())
        h._authorize_measurement=partial(SequencePanel._authorize_measurement,h)
        SequencePanel._resume_paused_sequence(h)
        self.assertEqual(flow.phase,'waiting')
        self.assertTrue(h.sequence_resume)
        h._sequence_invalidate_firmware_check.assert_called_once()
        h.start_test.assert_not_called()

    def test_original_shutdown_sends_off_once_and_waits_three_seconds(self):
        from bench_dut_safety import OFF_COMMANDS
        from prod_thrust import ThrustRun
        from prod_thrust_diagnostics import ThrustDiagnosticError
        run = object.__new__(ThrustRun)
        run.client = NS(motor_id=3);run.send = Mock()
        run.config = {'a_per_count':.001374};run.hall_history = lambda:[]
        clock = NS(now=100.)
        with patch('prod_thrust.time.monotonic', side_effect=lambda:clock.now), \
             patch('prod_thrust.time.sleep', side_effect=lambda dt:setattr(clock,'now',clock.now+dt)):
            with self.assertRaises(ThrustDiagnosticError) as failure:run.shutdown_and_verify()
        self.assertEqual(str(failure.exception), ZERO_ERROR)
        self.assertFalse(failure.exception.retryable)
        self.assertLess(clock.now-100., 3.04)
        self.assertEqual([(c.args[0],c.args[1:]) for c in run.send.call_args_list], list(OFF_COMMANDS))


if __name__ == '__main__':
    unittest.main()
