"""Offline checks for per-current position-drift skips, resume and reporting."""
from pathlib import Path
import copy
import csv
import json
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_analysis import fit_thrust
from prod_checkpoint import ThrustCheckpoint, thrust_level_completed, thrust_result
from prod_continue import _thrust_resume
from prod_report import export_measurement, write_thrust_positions


def measured(current):
    return dict(iq_set_A=current, iq_A=current, force_N=2.+10.*current,
                baseline_force_N=2., delta_force_N=10.*current, baseline_iq_A=0.,
                position_mm=0., baseline_method='per_current', valid=True, note='')


def skipped(current):
    return dict(iq_set_A=current, iq_A='', force_N='', baseline_force_N='',
                delta_force_N='', baseline_iq_A='', baseline_method='per_current',
                valid=False, skipped=True, skip_reason='position_drift',
                shutdown_verified=True, off_state='已收到新鲜零电流遥测',
                note='台架偏离已确认位置；已跳过本档', requested_position_mm=0.,
                confirmed_position_mm=0., position_mm=.06, deviation_mm=.06,
                tolerance_mm=.05)


RECIPE = dict(end_mm=-19., iq_levels_A=[0.,1.,2.,3.], settings={})
CONTEXT = dict(reference_mm=100., axis_sign=1, mechanics={'mm_per_rev':6.},
               config={'arrival_mm':.05, 'sample_s':1.})


class ThrustSkipRecordsTests(unittest.TestCase):
    def test_only_explicit_verified_skips_are_prefix_entries(self):
        self.assertTrue(thrust_level_completed(measured(0.)))
        self.assertTrue(thrust_level_completed(skipped(1.)))
        for replacement in (dict(shutdown_verified=False), dict(valid=True), dict(note=''),
                            dict(off_state=''), dict(skip_reason='CAN'), dict(force_N=0.),
                            dict(position_mm=float('nan')), dict(deviation_mm=.01),
                            dict(confirmed_position_mm=.1), dict(skipped=False)):
            with self.subTest(replacement=replacement):
                row=skipped(1.); row.update(replacement)
                self.assertFalse(thrust_level_completed(row))

    def test_skip_and_later_current_survive_checkpoint_and_continue_checks(self):
        with tempfile.TemporaryDirectory() as directory:
            checkpoint=ThrustCheckpoint(directory, RECIPE, CONTEXT)
            levels=[measured(0.), skipped(1.), measured(2.)]
            checkpoint.commit(0, levels, 0., '已关闭')
            reloaded=ThrustCheckpoint(directory, RECIPE, CONTEXT, resume=True)
            self.assertEqual(reloaded.position(0)['levels'], levels)
            self.assertEqual(reloaded.partial_result()['skipped_count'],1)
            session=NS(origin_for=lambda task:dict(reference_mm=100.,axis_sign=1))
            _thrust_resume(session, Path(directory), RECIPE, False)
            corrupt=copy.deepcopy(reloaded.data)
            corrupt['positions'][0]['levels'][1]['shutdown_verified']=False
            reloaded.file.write_text(json.dumps(corrupt),encoding='utf-8')
            with self.assertRaises(ValueError):
                _thrust_resume(session, Path(directory), RECIPE, False)
            with self.assertRaises(ValueError):
                ThrustCheckpoint(directory, RECIPE, CONTEXT, resume=True)

    def test_missing_or_out_of_order_current_cannot_be_committed(self):
        with tempfile.TemporaryDirectory() as directory:
            checkpoint=ThrustCheckpoint(directory, RECIPE, CONTEXT)
            with self.assertRaises(ValueError):
                checkpoint.commit(0,[measured(0.),skipped(2.)],0.,'已关闭')
            with self.assertRaises(ValueError):
                checkpoint.commit(0,[dict(measured(0.), valid=False)],0.,'已关闭')

    def test_only_requested_tolerance_change_migrates_and_retains_prior_rows(self):
        old=copy.deepcopy(CONTEXT); old['config']['arrival_mm']=.03
        with tempfile.TemporaryDirectory() as directory:
            checkpoint=ThrustCheckpoint(directory, RECIPE, old)
            checkpoint.commit(0,[measured(0.)],0.,'已关闭')
            resumed=ThrustCheckpoint(directory, RECIPE, CONTEXT, resume=True)
            self.assertEqual(resumed.position(0)['levels'],[measured(0.)])
            update=resumed.data['config_updates'][0]
            self.assertEqual(update['previous_context'],old)
            self.assertEqual((update['previous_mm'],update['current_mm']),(.03,.05))
            again=ThrustCheckpoint(directory, RECIPE, CONTEXT, resume=True)
            self.assertEqual(len(again.data['config_updates']),1)

    def test_tolerance_migration_rejects_other_changes_and_does_not_write(self):
        old=copy.deepcopy(CONTEXT); old['config']['arrival_mm']=.03
        for mutate in (lambda c:c.update(reference_mm=101.),
                       lambda c:c['config'].update(sample_s=2.),
                       lambda c:c['config'].update(arrival_mm=.06),
                       lambda c:c['mechanics'].update(mm_per_rev=8.)):
            with self.subTest(mutate=mutate), tempfile.TemporaryDirectory() as directory:
                checkpoint=ThrustCheckpoint(directory,RECIPE,old)
                before=checkpoint.file.read_bytes()
                modified=copy.deepcopy(CONTEXT); mutate(modified)
                with self.assertRaises(ValueError):
                    ThrustCheckpoint(directory,RECIPE,modified,resume=True)
                self.assertEqual(checkpoint.file.read_bytes(),before)

    def test_skips_do_not_enter_fit_or_claim_complete_quality(self):
        levels=[measured(0.),skipped(1.),measured(2.),measured(3.)]
        fit=fit_thrust(levels,min_points=4)
        self.assertEqual(fit['points'],3)
        self.assertAlmostEqual(fit['kt_N_per_A'],10.)
        self.assertFalse(fit['valid'])
        position=dict(name='位置1',target_mm=0.,position_mm=0.,levels=levels,
                      completed=True,kt=fit)
        result=thrust_result([position])
        self.assertEqual(result['skipped_count'],1)
        self.assertFalse(result['quality_valid'])
        self.assertEqual(result['skipped_levels'][0]['iq_set_A'],1.)
        self.assertIn('跳过',result['notes'][0])

    def test_export_keeps_skip_reason_and_renders_partial_or_all_skipped_position(self):
        for levels in ([measured(0.),skipped(1.),measured(2.),measured(3.)],
                       [skipped(current) for current in RECIPE['iq_levels_A']]):
            with self.subTest(levels=levels), tempfile.TemporaryDirectory() as directory:
                folder=Path(directory)
                position=dict(name='位置1',target_mm=0.,position_mm=0.,levels=levels,
                              completed=True,kt=fit_thrust(levels,min_points=4))
                result=thrust_result([position])
                with patch('prod_report.plot_result'):
                    export_measurement(folder,'thrust',result,RECIPE,False)
                write_thrust_positions(folder,[position])
                for relative in ('八位置电流档位.csv','位置1/电流档位.csv'):
                    with (folder/relative).open(encoding='utf-8-sig',newline='') as stream:
                        rows=list(csv.DictReader(stream))
                    self.assertEqual(len(rows),4)
                    self.assertEqual(rows[1]['已跳过'],'True')
                    self.assertEqual(rows[1]['实测电流A'],'')
                    self.assertIn('台架偏离',rows[1]['原因'])
                    self.assertTrue(rows[1]['关闭确认'])
                self.assertGreater((folder/'位置1/曲线.png').stat().st_size,0)


if __name__ == '__main__':
    unittest.main()
