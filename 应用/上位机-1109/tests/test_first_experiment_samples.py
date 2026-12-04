"""Experiment 1 keeps native force samples and recovers incomplete passive Hall frames."""
from concurrent.futures import Future
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import time
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from bench_static_capture import HallSample
from bench_telemetry import PassiveCurrentExceeded, decode_telemetry
from prod_analysis import located_force, roundtrip_pairs
from prod_devices import CanLink, DeviceError
from prod_dynamic_sampling import coverage
from prod_position_lut import make_result
import test_dynamic_capture as capture_fixtures
import test_position_lut as lut_fixtures


def packet(iq=0., ia=0):
    raw = bytearray(64)
    struct.pack_into('<f', raw, 8, iq)
    struct.pack_into('<f', raw, 16, .31)
    struct.pack_into('<i', raw, 24, ia)
    struct.pack_into('<2H', raw, 44, 2056, 2419)
    raw[20:22], raw[60:] = b'L1', b'TLM3'
    return bytes(raw)


class FirstExperimentTests(unittest.TestCase):
    def test_same_position_pairs_and_ninety_percent_require_real_samples(self):
        rows = [dict(point_index=i+1, direction=leg, cycle=1, target_stroke_mm=i*.3,
                     position_mm=i*.3, force_N=value, valid_pair=False, fresh_force='True',
                     position_verified='True', force_samples=1, acquisition_mode='continuous_position_trigger')
                for leg, value in [('outbound', 4.), ('return', 2.)] for i in range(10)]
        def assess():
            pairs = roundtrip_pairs(rows)
            n = sum(p['status'] == '已配对' for p in pairs)
            result = coverage(rows, 10, {'counts': {'paired': n}},
                              {'hall_fitted': True, 'hall_recorded_points': 18, 'series': {'position_mm': [0]*100}})
            return pairs, result
        pairs, report = assess()
        self.assertTrue(report['sufficient'])
        self.assertEqual((pairs[3]['cogging_force_N'], pairs[3]['friction_force_N']), (3., 1.))
        rows[2]['position_verified'] = 'False'
        self.assertTrue(assess()[1]['sufficient'])  # 9/10 measured in this leg.
        rows[3]['fresh_force'] = 'False'
        self.assertFalse(assess()[1]['sufficient'])
        self.assertFalse(located_force(dict(rows[1], position_mm=float('nan'))))
        self.assertFalse(located_force(dict(rows[1], force_samples=2)))
        legacy = dict(rows[1], error_reason='读力位置已越过下一测点')
        del legacy['position_verified']
        self.assertFalse(located_force(legacy))
        legacy['error_reason'] = '磁栅实测速度偏离设定速度，非确认匀速段'
        self.assertTrue(located_force(legacy))
        rows[2]['position_verified'] = rows[3]['fresh_force'] = 'True'
        self.assertFalse(coverage(rows, 10, {'counts': {'paired': 10}},
            {'hall_fitted': True, 'hall_recorded_points': 17, 'series': {'position_mm': [0]*100}})['sufficient'])

    def test_saved_dense_frame_count_is_replaced_by_actual_triggers_at_handoff(self):
        from prod_sequence import result_ready
        from prod_workflow import review_saved_hall_coverage
        import copy
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            raw = folder/'原始数据'
            raw.mkdir()
            (raw/'hall_step_points.csv').write_text('point_index\n' + '\n'.join(map(str, range(1, 18))), encoding='utf-8')
            result = dict(acquisition_mode='continuous_position_trigger', quality_valid=True,
                sampling_coverage=dict(sufficient=True, minimum_fraction=.9, planned_per_leg=10,
                    force_valid_per_leg={'outbound':10, 'return':10}, valid_pairs=10, pair_denominator=10,
                    hall_recorded=3869, hall_planned=20))
            original = copy.deepcopy(result)
            fixed = review_saved_hall_coverage(folder, result)
            self.assertEqual(result, original)
            self.assertEqual(fixed['sampling_coverage']['hall_recorded'], 17)
            self.assertFalse(fixed['sampling_coverage']['sufficient'])
            self.assertIn('数据不足', result_ready('hall', result, folder)[1])
            with (raw/'hall_step_points.csv').open('a', encoding='utf-8') as handle:
                handle.write('\n18\n18\n')
            fixed = review_saved_hall_coverage(folder, result)
            self.assertEqual(fixed['sampling_coverage']['hall_recorded'], 18)
            self.assertTrue(fixed['sampling_coverage']['sufficient'])
            self.assertIs(review_saved_hall_coverage(folder, fixed), fixed)
            missing = dict(result, acquisition_mode='continuous_position_trigger', hall_planned_points=20)
            missing.pop('sampling_coverage')
            self.assertFalse(review_saved_hall_coverage(folder, missing)['sampling_coverage']['sufficient'])
            self.assertFalse(result_ready('hall', missing, folder)[0])

    def test_missing_current_is_visible_only_in_the_passive_can_stream(self):
        bad = packet(math.nan)
        with self.assertRaises(ValueError):
            decode_telemetry(bad)
        link = CanLink({'can': {'motor_id': 3}})
        stop = threading.Event()
        batches = iter([[(0x303, False, payload) for payload in (packet(), bad, packet())], []])
        def read_batch(_):
            batch = next(batches)
            if not batch:
                stop.set()
            return batch
        link._rx_loop(SimpleNamespace(take_rx_batch=read_batch), stop, 3)
        self.assertEqual([h.seq for h in link.hall_history()], [1, 2])
        passive = link.passive_hall_history()
        self.assertEqual([h.seq for h in passive], [1, 2, 3])
        self.assertTrue(math.isnan(passive[1].iq_meas))
        self.assertEqual(link.rx_count, 2)
        self.assertEqual(link.bad_frames, 1)

    def test_preflight_waits_for_missing_current_but_trips_on_overcurrent(self):
        link = CanLink({'can': {'motor_id': 3}})
        link.bus = link.client = object()
        link.thread = SimpleNamespace(is_alive=lambda: True)
        now = time.monotonic()
        link.latest = SimpleNamespace(t=now-5,packet=decode_telemetry(packet()))
        link._partial_passive_sample = SimpleNamespace(t=now,packet=decode_telemetry(packet(math.nan), allow_missing_passive_current=True))
        def complete(_):
            link.latest = SimpleNamespace(t=time.monotonic(),packet=decode_telemetry(packet()))
            link._partial_passive_sample = None
        with patch('prod_devices.time.sleep', side_effect=complete) as wait:
            self.assertIs(link.check_passive_hall(), link.latest)
            wait.assert_called_once()
        link._partial_passive_sample = SimpleNamespace(t=now,packet=decode_telemetry(packet(math.nan,31), allow_missing_passive_current=True))
        with patch('prod_devices.time.sleep') as wait, self.assertRaisesRegex(DeviceError,'ia_counts'):
            link.check_passive_hall()
        wait.assert_not_called()
        link._partial_passive_sample.packet['ia_counts'] = 0
        with patch('prod_devices.time.monotonic',side_effect=[now,now+.121,now+.121]), self.assertRaisesRegex(DeviceError,'缺测'):
            link.check_passive_hall()

    def test_same_window_replacement_keeps_original_force_and_marks_timeouts(self):
        for recovered in (True, False):
            with self.subTest(recovered=recovered), tempfile.TemporaryDirectory() as temp:
                run, service, event, force, scales = capture_fixtures.CruiseQualificationTests().fixture(Path(temp))
                run.config['position_datum'] = 0x4C550001
                service.histories['scale'] = scales
                future = Future()
                future.set_result(force)
                event['future'] = future
                run._events.append(event)
                missing = HallSample(force.t,1100.1,2056,2419,.31,packet(math.nan).hex(),
                                     20,'TLM3',0.,0.,math.nan,0.,0,0)
                run.calculated.append((missing, dict(source_hall_position_mm=.31)))
                try:
                    with patch('prod_dynamic_capture.time.monotonic',return_value=force.t+.1):
                        run._process_events()
                        self.assertFalse(run.force_rows)
                        later = replace(missing, t=force.t+(.02 if recovered else .25), seq=21,
                                        iq_meas=0., raw_hex=packet().hex())
                        run.calculated.append((later, dict(source_hall_position_mm=.32)))
                        run._process_events(final=True)
                    self.assertEqual(len(run.force_rows),1)
                    row = run.force_rows[0]
                    self.assertEqual((row['force_N'],row['force_mono_s'],row['force_seq']),
                                     (force.value,force.t,force.seq))
                    self.assertTrue(located_force(row))
                    self.assertEqual(run.current_retests[0]['source_seq'],21 if recovered else None)
                    self.assertEqual(bool(run.rows),recovered)
                    with (Path(temp)/'force_points.csv').open(encoding='utf-8-sig',newline='') as f:
                        saved = list(csv.DictReader(f))
                    self.assertEqual(saved[0]['missing_current_seq'], '20')
                    run.force_rows = saved
                    self.assertEqual(run.current_retests[0]['source_seq'],21 if recovered else None)
                    if recovered:
                        self.assertAlmostEqual(run.preview_samples[0]['board_raw_position_mm'],.31)
                    else:
                        self.assertIn('时间窗',row['hall_error'])
                finally:
                    for handle in run.files.values():
                        handle.close()

    def test_overcurrent_between_triggers_is_reported_immediately(self):
        with tempfile.TemporaryDirectory() as temp:
            run, service, event, force, scales = capture_fixtures.CruiseQualificationTests().fixture(Path(temp))
            try:
                hall = HallSample(force.t,1100.1,2056,2419,.31,packet(math.nan,31).hex(),
                                  21,'TLM3',0.,0.,math.nan,0.,31,0)
                run.calculated.append((hall, {}))
                with self.assertRaises(PassiveCurrentExceeded):
                    run._process_events()
            finally:
                for handle in run.files.values():
                    handle.close()

    def test_position_table_uses_only_complete_real_frames(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            lut_fixtures.PositionTableTests().run_capture(folder,1)
            path = folder/'raw_hall.csv'
            with path.open(encoding='utf-8-sig', newline='') as f:
                rows = list(csv.DictReader(f))
            raw = bytearray.fromhex(rows[5]['raw_hex'])
            struct.pack_into('<f',raw,8,math.nan)
            def recompute():
                rows[5]['raw_hex'] = raw.hex()
                lut_fixtures.write_rows(path,rows)
                cfg = json.loads((folder/'config.json').read_text())
                return make_result(folder,cfg,{},dict(passive_current_limit_counts=30))
            result = recompute()
            self.assertTrue(result['quality_valid'])
            self.assertNotIn(int(rows[5]['seq']),result['series']['hall_seq'])
            struct.pack_into('<i',raw,24,-31)
            with self.assertRaises(PassiveCurrentExceeded):
                recompute()

