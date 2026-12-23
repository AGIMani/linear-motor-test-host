"""Offline checks for the 1218 experiment 1 -> 2 handoff and position recovery."""
import sys
import unittest
import zlib
from functools import partial
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]

import prod_board_position as board
import prod_cos_lut as cos
import prod_phase_resume as recovery
import test_phase_position_wait as scan
import test_position_1218 as feedback
import test_sequence_ui_order as ui
from prod_phase_checkpoint import PhaseHallCheckpoint
from prod_phase_hall import SimPhaseHallJob, phase_hall_defaults
from prod_position_lut import ensure_lut_table
from prod_report import SUMMARY_DIR, Workpiece, save_json
from prod_sequence_ui import SequencePanel, full_flow_recipe

PHASE = 'phase_hall'
SIZES = ('large', 'medium', 'small')


class ResumePhaseTests(unittest.TestCase):
    def harness(self, size, *, passed=True):
        f = feedback.FeedbackTests()
        f.setUp()
        self.addCleanup(f.doCleanups)
        if size == 'medium':
            f.capture(fmt=b'HLP2')
        else:
            f.use_group10_only(size)
        f.recipe['settings']['current_zero_limit_A'] = .05
        f.recipe = full_flow_recipe(f.recipe)
        node = f.recipe['motor_id']
        table = ensure_lut_table(dict(enable=1, count=4, zero_rad=0., codes=[0, 1, -1, 0]))
        params = [2054., 2010., 378., 375.]
        f.result.update(position_lut=table, recipe=f.recipe, profile=dict(zip(
            ('sin_offset', 'cos_offset', 'sin_amplitude', 'cos_amplitude'), params)))
        if size == 'medium':
            values = list(range(200, 231))
            f.result['position_cos_lut'].update(values=values, crc32=zlib.crc32(cos.encode(values)))
        f.config.update(position_datum=table['datum'])
        f.proof.update(board.identity(f.result))
        save_json(f.folder/'config.json', dict(simulated=False, config=f.config))
        h, _ = f._retest_flow()
        h.sequence_elec_flash = None
        h.sequence_resume = False
        h.session.data.update(serial=f.recipe['serial'], recipe=f.recipe)
        rec = h.session.data['measurements']['hall']
        origin = dict(reference_mm=0., axis_sign=1)
        datum = dict(origin, node=node, datum=table['datum'], zero_rad=0., from_flash=1)
        rec.update(origin=origin, position_datum=datum)
        h.session.origin_for = lambda task: h.session.data['measurements'][task]['origin']
        h.bench = NS(**origin, service=NS(stop_unconfirmed=False), position_datum=datum)
        h.can.motor_id = node
        h.can.position_info.return_value = dict(datum)
        h.can.read_hall_parameters.return_value = (params, 1)
        h.can.read_position_table.return_value = dict(table, from_flash=1)
        if size == 'medium':
            h.can.ensure_cos_table.return_value = dict(f.result['position_cos_lut'], verified=True,
                reused=True, present=True, usable=True, version=1, motor=1, count=31, wire_bytes=124)
        if passed:
            f.result[board.CHECK] = f.analyze()
        save_json(f.folder/'cal'/'原始数据'/'config.json', dict(simulated=False, config=f.config))
        save_json(f.folder/'cal'/'结果.json', f.result)

        def background(action, done):
            try:
                receipt = action()
            except Exception as error:
                done(None, str(error))
            else:
                done(receipt, None)
        h._background = background
        return h, rec

    def tick(self, h):
        table = h.session.data['measurements']['hall']['result'].get('position_cos_lut')
        with patch.object(cos, 'expected', return_value=table), patch('prod_workflow.TestJob') as worker:
            SequencePanel._sequence_tick(h)
            SequencePanel._sequence_tick(h)
        h.can.save_position_table.assert_not_called()
        h.can.save_position_zero.assert_not_called()
        if h.can.ensure_cos_table.called:
            h.can.ensure_cos_table.assert_called_once_with(table, read_only=True)
        return worker

    def test_each_motor_rechecks_flash_without_repeating_passed_travel(self):
        for size in SIZES:
            with self.subTest(size=size):
                h, _ = self.harness(size)
                self.tick(h).assert_not_called()
                h._sequence_fail.assert_not_called()
                h.can.disable_and_verify.assert_called_once_with(limit_A=.05)
                h.can.read_hall_parameters.assert_called_once_with(retries=board.HALL_READ_RETRIES)
                h.can.position_info.assert_called_once()
                h.can.read_position_table.assert_called_once()
                self.assertEqual(h.can.ensure_cos_table.called, size == 'medium')
                self.assertTrue(h.sequence_elec_flash[1]['board_reused'])
                h._sequence_launch.assert_called_once_with(PHASE)

    def test_failed_or_interrupted_retest_only_repeats_travel(self):
        for size in SIZES:
            for failure in ('timeout', 'power', 'no_effect'):
                with self.subTest(size=size, failure=failure):
                    h, rec = self.harness(size, passed=failure == 'no_effect')
                    if failure == 'timeout':
                        rec['result']['board_check_error'] = '组 6 超时'
                    elif failure == 'power':
                        proof = dict(verified=True, source_started=rec['started'])
                        save_json(h.session.folder/SUMMARY_DIR/'参数下发Flash校验.json',
                                  dict(position_lut_group10=proof))
                    else:
                        rec['result'][board.CHECK]['effect_observed'] = False
                    worker = self.tick(h)
                    h._sequence_fail.assert_not_called()
                    worker.return_value.start.assert_called_once()
                    self.assertTrue(h.sequence_elec_flash[1]['position_read_only'])
                    h._sequence_launch.assert_not_called()

    def test_changed_parameters_or_incomplete_evidence_cannot_start_motion(self):
        for changed in ('group6', 'timeout', 'group7', 'group10', 'group13', 'origin', 'frames',
                        'stroke', 'source', 'unconfirmed_stop', 'permission'):
            with self.subTest(changed=changed):
                h, rec = self.harness('medium')
                proof = rec['result'][board.CHECK]
                if changed == 'group6':
                    h.can.read_hall_parameters.return_value = ([1, 2, 3, 4], 1)
                elif changed == 'timeout':
                    h.can.read_hall_parameters.side_effect = TimeoutError()
                elif changed == 'group7':
                    h.can.position_info.return_value.update(datum=-1)
                elif changed == 'group10':
                    h.can.read_position_table.return_value.update(codes=[0, 1, 0, 0])
                elif changed == 'group13':
                    h.can.ensure_cos_table.return_value.update(values=list(range(201, 232)))
                elif changed == 'origin':
                    h.bench.reference_mm = 10.
                elif changed == 'frames':
                    proof['series']['position_mm'].pop()
                elif changed == 'stroke':
                    proof['stroke'] = [0, -14]
                elif changed == 'source':
                    proof['source_started'] = 'another'
                elif changed == 'unconfirmed_stop':
                    h.bench.service.stop_unconfirmed = True
                else:
                    h.sequence_power.get.return_value = False
                self.tick(h).assert_not_called()
                h._sequence_launch.assert_not_called()
                h._sequence_fail.assert_called_once()

    def test_replacing_hall_calibration_disallows_old_phase_checkpoint(self):
        h, rec = self.harness('large')
        source = recovery.hall_source(rec)
        saved = dict(hall_source=source)
        phase = dict(origin=rec['origin'], hall_source=source, state='running')
        h.session.data['measurements'][PHASE] = phase
        self.assertFalse(recovery.pending_handoff(h.session, saved))
        recovery.check_phase_source(h.session)
        rec['started'] = 'new'
        with self.assertRaises(ValueError):
            recovery.check_phase_source(h.session)
        with self.assertRaises(ValueError):
            recovery.pending_handoff(h.session, saved)
        self.assertTrue(recovery.pending_handoff(h.session, dict(hall_source=recovery.hall_source(rec))))

    def test_restore_before_continue_never_writes_changed_board_zero(self):
        from prod_app import ProductionApp
        for pending in (True, False):
            with self.subTest(pending=pending):
                h, hall = self.harness('small')
                if not pending:
                    h.session.data['measurements'][PHASE] = dict(origin=hall['origin'], state='stopped',
                        hall_source=recovery.hall_source(hall), position_datum=hall['position_datum'])
                save_json(h.session.folder/'流程状态.json', dict(current=PHASE, simulated=False,
                    hall_source=recovery.hall_source(hall), remeasure_pending=PHASE if pending else None))
                h.sequence.cancel()
                h.sequence_restore_task = None
                h._recorded_origin_context = partial(ProductionApp._recorded_origin_context, h)
                h._prepare_auto_zero_firmware = Mock()
                h.sequence_firmware_cycle = 1
                h.move_status = Mock()
                h._absolute_position = Mock(return_value=0.)
                h._set_zero_status = Mock()
                h._restore_recorded_hall_setup = Mock(return_value='')
                h.bench.service = Mock()
                h.bench.mechanics = Mock()
                h.can.position_info.return_value.update(zero_rad=1.)
                with patch('bench_stepper.wait_stopped'), patch('bench_travel.stable_scale'), \
                     patch('prod_motion_origin.restore_motion_origin'):
                    ProductionApp.restore_origin(h)
                    h.can.position_info.assert_not_called()
                    h._prepare_auto_zero_firmware.assert_called_once()
                    context = h._prepare_auto_zero_firmware.call_args.kwargs['restore']
                    ProductionApp._run_verified_restore_origin(h, context)
                h.can.position_info.assert_called_once()
                h.can.save_position_zero.assert_not_called()
                self.assertIn('组 7', h.notify.call_args.args[0])
                self.assertFalse(h._set_zero_status.call_args.kwargs['ready'])

    def test_legacy_stopped_checkpoint_checks_origin_and_calibration_date(self):
        h, hall = self.harness('large')
        phase = dict(origin=hall['origin'], started='t1', state='stopped', position_datum=hall['position_datum'])
        h.session.data['measurements'][PHASE] = phase
        recovery.check_phase_source(h.session)
        phase.update(started='old')
        with self.assertRaises(ValueError):
            recovery.check_phase_source(h.session)
        phase.update(started='t1', origin=dict(reference_mm=1., axis_sign=1))
        with self.assertRaises(ValueError):
            recovery.check_phase_source(h.session)

    def paused(self, size):
        h, hall = self.harness(size)
        old = h.session
        h = ui.SequenceUiOrderTests().start_harness()
        h.recipe = lambda: old.data['recipe']
        h._sequence_saved_run = partial(SequencePanel._sequence_saved_run, h)
        h._show_saved_measurements = Mock()
        h.zero_ready = True
        h.positioning = NS(**hall['origin'])
        h.simulate = True
        # Only record identity and checkpoint files are under test here.
        # Leave rendering and capture outside the simulated restart.
        with patch.object(Workpiece, 'write_html'):
            session = Workpiece(old.folder, h.recipe(), simulate=True)
        session.write_html = Mock()
        session.data.update(origin=hall['origin'])
        hall['folder'] = '位置补偿表数据'
        session.data['measurements']['hall'] = hall
        session.save()
        h._existing_serial_folder.return_value = session.folder
        save_json(session.folder/hall['folder']/'结果.json', hall['result'])
        save_json(session.folder/'流程状态.json', dict(current=PHASE, phase='waiting', single_task=None,
            simulated=True, recipe=h.recipe(), remeasure_pending=PHASE, hall_source=recovery.hall_source(hall)))
        return h, session

    def click(self, h):
        with patch('prod_continue._completed') as done, \
             patch('prod_workflow.spatial_hall_result', side_effect=lambda data, *a, **kw: data), \
             patch('prod_sequence_ui.messagebox.showwarning') as warning:
            SequencePanel.continue_experiment(h, PHASE)
        self.assertFalse(warning.called, warning.call_args)
        self.assertEqual([c.args[1] for c in done.call_args_list], ['hall'])
        self.assertEqual(h.sequence.current, PHASE)
        self.assertEqual(h.sequence.states['hall'], 'done')
        self.assertEqual(h.sequence.phase, 'waiting')
        self.assertTrue(h.sequence_power.get())

    def test_reopen_before_first_position_keeps_handoff_and_ignores_previous_run(self):
        for size in SIZES:
            with self.subTest(size=size):
                h, session = self.paused(size)
                session.data['measurements'][PHASE] = dict(state='completed', started='old',
                    folder='电流影响霍尔', hall_source={'started': 'old'})
                session.save()
                h.saved_result_views = {PHASE: dict(completed=True)}
                self.click(h)
                self.assertFalse(h.sequence_resume)
                self.assertEqual(h.sequence_remeasure_pending, PHASE)
                self.assertEqual(h.sequence_restore_task, 'hall')
                self.assertFalse(h.sequence_authorized)

    def simulate(self, cp, cfg, meta, interrupt=False):
        seen = []
        def emit(kind, row):
            if kind == 'phase_point':
                seen.append(row['position_index'])
                if interrupt and seen[-1] == 3:
                    job.cancel.set()
        job = SimPhaseHallJob(cfg, cp.folder, emit, profile_meta=meta, checkpoint=cp)
        job.cancel = scan.ClockEvent()
        with patch('bench_phase_hall_fit.export_fits'), patch('bench_phase_hall_plot.export_plots'):
            job.run()
        self.assertEqual(job.state, 'stopped' if interrupt else 'completed', job.error)
        return seen

    def test_power_loss_mid_third_position_keeps_both_completed_positions(self):
        for size in SIZES:
            with self.subTest(size=size):
                h, session = self.paused(size)
                session.data['measurements']['elec_alignment'] = dict(state='completed', folder='电角度标定',
                    recipe=dict(h.recipe(), end_mm=-5.))
                folder = session.start(PHASE)
                cfg, meta = phase_hall_defaults(size, node=h.recipe()['motor_id'], travel_mm=h.recipe()['end_mm'])
                origin = dict(session.origin_for(PHASE), mechanics=None)
                cp = PhaseHallCheckpoint(folder, cfg, meta, origin, simulated=True)
                self.simulate(cp, cfg, meta, interrupt=True)
                self.assertEqual(cp.next_position, 3)
                self.assertEqual(len(cp.rows), 104)
                # Disk still says 'running' and the flow marker still says 'pending'.
                self.click(h)
                self.assertTrue(h.sequence_resume)
                self.assertFalse(h.sequence_follow_saved)
                self.assertEqual(h.session.data['measurements'][PHASE]['state'], 'stopped')
                self.assertIn('第 3/', h.sequence_status.get())
                resumed = PhaseHallCheckpoint(folder, cfg, meta, origin, simulated=True, resume=True)
                seen = self.simulate(resumed, cfg, meta)
                self.assertEqual(min(seen), 3)
                self.assertEqual(resumed.rows[:104], cp.rows)
                self.assertEqual(len(resumed.rows), 52*len(cfg['positions_mm']))
                # Power cut after the last commit must not re-run any positions.
                from prod_continue import prepare_continue
                with patch('prod_continue._completed'):
                    plan = prepare_continue(h.session, h.recipe(), PHASE, True)
                self.assertEqual(plan['next_position'], len(cfg['positions_mm']) + 1)
                final = PhaseHallCheckpoint(folder, cfg, meta, origin, simulated=True, resume=True)
                self.assertEqual(self.simulate(final, cfg, meta), [])

    def test_same_session_error_requires_fresh_checks_and_uses_checkpoint(self):
        for size in SIZES:
            with self.subTest(size=size):
                h, hall = self.harness(size)
                h.session.data['measurements'][PHASE] = dict(origin=hall['origin'],
                    state='failed', hall_source=recovery.hall_source(hall))
                h.sequence.phase = 'error'
                h.sequence_remeasure_pending = None
                h.sequence_ota_attempt_id = None
                h.channel = ui.Variable('0')
                h.sequence_channel = '0'
                h.sequence_elec_flash = ('scope', dict(board_checked=True))
                h._authorize_measurement = partial(SequencePanel._authorize_measurement, h)
                h._resume_paused_sequence = partial(SequencePanel._resume_paused_sequence, h)
                with patch('prod_sequence_ui.messagebox.showwarning') as warning:
                    SequencePanel.continue_experiment(h, PHASE)
                warning.assert_not_called()
                self.assertTrue(h.sequence_resume)
                self.assertIsNone(h.sequence_elec_flash)
                self.tick(h).assert_not_called()
                h._sequence_launch.assert_called_once_with(PHASE)


if __name__ == '__main__':
    unittest.main()
