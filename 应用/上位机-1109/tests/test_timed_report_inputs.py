"""A sweep's compensation report must use only that sweep's captures."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_report import _report_force_alignment


class TimedReportInputTests(unittest.TestCase):
    def test_missing_speed_cannot_be_replaced_by_an_old_capture(self):
        workpiece = Path('example')
        passes = [dict(requested_mm_s=v, actual_mm_s=v) for v in (.5, 1., 3.)]
        active = dict(folder='六参数数据', result=dict(speed_sweep=dict(run_id='new', runs=passes)))
        data = dict(measurements=dict(hall=active))
        picked = [dict(p, source=folder, sweep_id=identifier) for p, folder, identifier in
                  zip(passes, ('slow', 'old', 'fast'), ('new', 'old', 'new'))]
        with patch('prod_report.speed_comparison.collect_runs', return_value=picked), patch(
                'prod_timed_compensation.build_timed_compensation',
                side_effect=[dict(status='applied', delay_s=.021), dict(status='applied', delay_s=.078)]
        ) as compute:
            html = _report_force_alignment(workpiece, {'serial':'example'}, False, data)
        self.assertEqual([c.args[0] for c in compute.call_args_list],
                         [workpiece/'slow', workpiece/'fast'])
        payload = json.loads(html.split('id="force-alignment-data">',1)[1].split('</script>',1)[0])
        self.assertEqual([r.get('delay_s') for r in payload['runs']], [.021, None, .078])
        self.assertIn('本轮', payload['runs'][1]['reason'])


    def test_force_pairs_do_not_depend_on_hall_delay_replay(self):
        root = Path('example')
        source = dict(target_stroke_mm=-1., status='已配对', forward_force_N=-3.,
                      return_force_N=7., cogging_force_N=2., friction_force_N=-5.)
        raw = dict(source, forward_force_N=-1., cogging_force_N=3., friction_force_N=-4.)
        run = dict(source='hall', requested_mm_s=1., actual_mm_s=1.02, pairs=[source], raw_pairs=[raw],
                   alignment=dict(status='applied', outbound_shift_mm=.15, return_shift_mm=-.15))
        data = dict(measurements=dict(hall=dict(folder='hall', result={})))
        for status in ('unreliable', 'applied'):
            old = dict(status=status, delay_s=None if status == 'unreliable' else .01,
                       pairs=[dict(x=-1.,valid=True,cogging=200.)],raw_pairs=[])
            with self.subTest(status=status), patch('prod_timed_compensation.build_timed_compensation',return_value=old):
                html = _report_force_alignment(root,dict(serial='X'),False,data,runs=[run])
                snapshot = json.loads(html.split('id="force-alignment-data">',1)[1].split('</script>',1)[0])['runs'][0]
                self.assertEqual(snapshot['force_alignment'],run['alignment'])
                self.assertEqual(snapshot['pairs'][0]['cogging'],2.)
                self.assertEqual(snapshot['pairs'][0]['friction'],-5.)
                self.assertEqual(snapshot['raw_pairs'][0]['cogging'],3.)
                self.assertEqual(snapshot['delay_s'],old['delay_s'])


if __name__ == '__main__':
    unittest.main()
