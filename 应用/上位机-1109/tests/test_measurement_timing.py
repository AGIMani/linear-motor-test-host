"""Production cards measure each worker attempt, including stop and save, independently of Tk delivery."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_app import ProductionApp
from prod_report import Workpiece
from prod_sequence import ORDER
from prod_timing import clock_text, prepare_timed_resume, saved_time


class TimerTests(unittest.TestCase):
    def test_worker_boundary_stop_resume_and_history(self):
        panel = ProductionApp(simulate=True)
        try:
            for callback in panel.tk.call('after', 'info'):
                panel.tk.call('after', 'cancel', callback)
            panel.geometry('1100x740+0+0')
            panel.show_page('sequence')
            panel.update()
            panel.update_idletasks()
            self.assertEqual(tuple(panel.sequence_timers), ORDER)
            for task in ORDER:
                title = panel.sequence_nodes[task]
                timer = next(w for w in title.master.winfo_children() if str(w.cget('textvariable')) == str(panel.sequence_timers[task]))
                self.assertGreater(timer.winfo_width(), 45)
                self.assertGreaterEqual(timer.winfo_rootx(), title.winfo_rootx()+title.winfo_width()-1)
                self.assertLessEqual(timer.winfo_rootx()+timer.winfo_width(), panel.sequence_cards[task].winfo_rootx()+panel.sequence_cards[task].winfo_width())

            session = NS(data={'measurements':{k:{} for k in ORDER}}, _save_measurement_change=Mock())
            panel.session = session
            for i, task in enumerate(ORDER):
                record = session.data['measurements'][task]
                job = NS(task=task, state='stopped', result={}, error='操作者停止')
                panel._stopwatch_start(task, job)
                self.assertEqual(panel.sequence_timers[task].get(), '00:00:00')
                panel.after_cancel(panel._stopwatch_after.pop(task))
                job.measurement_started = 100.
                with patch('prod_timing.time.monotonic', return_value=102.9+i):
                    panel._stopwatch_update(task)
                self.assertEqual(panel.sequence_timers[task].get(), clock_text(2+i))
                job.measurement_finished = 104.25+i
                with patch('prod_timing.time.monotonic', return_value=8000.):
                    panel._stopwatch_stop(task)
                    Workpiece.complete(session, job)
                self.assertEqual(saved_time(record), (4.25+i, ''))
                self.assertEqual(panel.sequence_timers[task].get(), clock_text(4+i))
                prepare_timed_resume(record)
                resumed = NS(task=task, state='completed', result={}, error='', measurement_started=10000., measurement_finished=10005.)
                panel._stopwatch_start(task, resumed)
                panel._stopwatch_stop(task)
                Workpiece.complete(session, resumed)
                Workpiece.complete(session, resumed)
                self.assertEqual(saved_time(record), (9.25+i, ''))
            self.assertEqual([v.get() for v in panel.sequence_timers.values()], [clock_text(9+i) for i in range(4)])
        finally:
            panel.destroy()

    def test_old_records_never_turn_unknown_pauses_into_measurement_time(self):
        record = dict(state='completed', attempts=1, started='2026-12-03T11:00:00', finished='2026-12-03T11:01:03')
        self.assertEqual(clock_text(*saved_time(record)), '≈00:01:03')
        record['attempts'] = 3
        self.assertEqual(clock_text(*saved_time(record)), '—')
        prepare_timed_resume(record)
        self.assertEqual(clock_text(*saved_time(record)), '≥00:00:00')
