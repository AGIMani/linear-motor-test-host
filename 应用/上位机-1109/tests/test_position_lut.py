"""Exercise Hall/scale pairing, validation and the public table protocol without hardware."""
from contextlib import contextmanager
import csv
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_position_lut import TAG, corrected, make_result, table_crc, valid_table
from prod_position_protocol import PositionCalibrationLink
from bench_telemetry import decode_telemetry


def write_rows(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class PositionTableTests(unittest.TestCase):
    def run_capture(self, folder, sign, *, marker=b'L1', gap=False):
        cfg = dict(position_datum=TAG+1, position_zero_rad=0., pair_gap_s=.045, start_mm=0.,
                   end_mm=sign*1.1, scale_reference_mm=103.2, coordinate_sign=sign, can_motor_id=3)
        meta = dict(config=cfg, capture_segment=0)
        (folder/'config.json').write_text(json.dumps(meta))
        (folder/'hall_step_points.csv').write_text('direction,end_mono_s,capture_segment\n')
        segments, halls, scales = [], [], []
        for leg, direction in enumerate(('outbound', 'return')):
            base = 1.+leg*2.
            segments.append(dict(direction=direction, start_mono_s=base, end_mono_s=base+1.))
            for j in range(-1, 52):
                t = j*.02
                if gap and .35 < t < .65: continue
                x = sign*(t if leg == 0 else 1.-t)
                scales.append(dict(seq=j+2+leg*60, t=base+t, value=1.1*x, reference_mm=103.2,
                                   coordinate_sign=sign, accepted=True, filter_state='accepted'))
            for j in range(101):
                t = j*.01
                x = sign*(t if leg == 0 else 1.-t)
                b = bytearray(64)
                struct.pack_into('<f', b, 4, 12.+x)  # An old applied correction must be ignored.
                struct.pack_into('<f', b, 16, x)
                b[20:22], b[60:] = marker, b'TLM3'
                halls.append(dict(seq=len(halls)+1, t=base+t, raw_hex=b.hex()))
        (folder/'segments.json').write_text(json.dumps(segments))
        write_rows(folder/'raw_hall.csv', halls)
        write_rows(folder/'raw_scale.csv', scales)
        return make_result(folder, meta, {}, dict(passive_current_limit_counts=30))

    def test_actual_frame_pairing_signed_grid_and_independent_return(self):
        for sign in (1, -1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as temp:
                result = self.run_capture(Path(temp), sign)
                lut = result['position_lut']
                self.assertTrue(result['quality_valid'])
                self.assertTrue(valid_table(lut))
                self.assertEqual(len(lut['offset_um']), 11)
                self.assertEqual(lut['offset_um'][-lut['first_index']], 0)
                self.assertLess(result['metrics']['return_validation']['after']['max_abs_mm'], .005)
                self.assertAlmostEqual(float(corrected(lut, sign*.55)), sign*.605, delta=.002)
                self.assertEqual(result['series']['hall_seq'][0], 1)
                packet = bytes.fromhex(next(csv.DictReader((Path(temp)/'raw_hall.csv').read_text().splitlines()))['raw_hex'])
                self.assertEqual(decode_telemetry(packet)['hall_raw_position_mm'], 0.)

    def test_missing_samples_and_legacy_telemetry_are_rejected(self):
        for opts, error in ((dict(gap=True), '缺少同步测量'), (dict(marker=b'\0\0'), '原始霍尔位置标识')):
            with self.subTest(opts=opts), tempfile.TemporaryDirectory() as temp:
                with self.assertRaisesRegex(ValueError, error):
                    self.run_capture(Path(temp), 1, **opts)


class WireLink(PositionCalibrationLink):
    def __init__(self, layout):
        self.layout = layout
        self.datum = TAG+2
        self.zero = .25
        self.active = (0, 0, 0)
        self.motor_id = 5
        self.chunks = []
        self.operations = []
        self.disabled = 0

    def latest_sample(self):
        return SimpleNamespace(t=time.monotonic(), packet=dict(telemetry_format=self.layout, pos_act=0.,
            hall_zero_angle_rad=self.zero, hall_raw_position_mm=0.))

    def disable_and_verify(self, *, limit_A):
        assert self.layout == 'TLM3'
        self.disabled += 1

    def disable_for_ota(self, *, limit_A, allow_legacy_pre_ota):
        assert self.layout == 'legacy24' and allow_legacy_pre_ota
        self.disabled += 1

    @contextmanager
    def _position_exchange(self):
        def wire(op, group, body=b'', match=None):
            self.operations.append((group, op))
            r = bytearray(48)
            r[:4] = bytes((5,2,op,group))
            r[7] = 1
            if group == 7 and op == 3:
                self.datum += 1
                self.zero = 0.
                self.active = (0,0,0)
                raise TimeoutError('lost zero ACK')
            crc, first, count = self.active
            if body:
                assert self.disabled and len(body) == 40 and group == 10
                crc, generation, index, n = struct.unpack_from('<IIhH', body)
                assert generation == self.datum
                if op == 4:
                    self.pending = (crc,index,n)
                    self.chunks = []
                if op == 5:
                    assert 0 < n <= 14 and index == len(self.chunks)
                    self.chunks.extend(struct.unpack_from(f'<{n}h', body, 12))
                if op == 6:
                    assert len(self.chunks) == self.pending[2]
                    self.active = self.pending
                    raise TimeoutError('lost commit ACK')
            struct.pack_into('<IIhHH', r, 8, crc, self.datum, first, count, len(self.chunks))
            struct.pack_into('<f', r, 24, self.zero)
            assert match is None or match(r)
            return r
        yield wire


class PositionWriteButtonTests(unittest.TestCase):
    def test_only_the_selected_measured_workpiece_can_write_and_save_its_readback(self):
        from prod_app import ProductionApp

        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)/'位置补偿表数据'
            folder.mkdir()
            recipe = dict(serial='大工件', motor_id=3, profile='large', settings={})
            table = dict(datum=TAG+2, zero_rad=0., step_mm=.1, first_index=0, offset_um=[0,1,2])
            table['crc32'] = table_crc(table)
            proof = dict(datum=table['datum'], zero_rad=0., crc32=table['crc32'], count=3, first_index=0)
            record = dict(folder=folder.name, state='completed')
            result = dict(simulated=False, hall_quality_valid=True, hall_fitted=True,
                          position_lut=table, recipe=recipe)
            app = Mock(busy=False, closing=False, simulate=False)
            app.recipe.return_value = app.session.recipe_for.return_value = recipe
            app.session.folder = folder.parent
            app.session.data = dict(measurements=dict(hall=record))
            app.workpiece_ready.get.return_value = True
            app.can.motor_id = 3
            app.can.save_position_table.return_value = proof
            app._background.side_effect = lambda action, done: done(action(), None)
            file = folder/'结果.json'
            readback = folder/'位置补偿表写板回读.json'
            with patch('bench_stepper.wait_stopped') as stopped:
                for change in [dict(simulated=True), dict(hall_quality_valid=False),
                               dict(recipe=dict(recipe,motor_id=4)), dict(recipe=dict(recipe,serial='另一工件'))]:
                    file.write_text(json.dumps(dict(result, **change)), encoding='utf-8')
                    ProductionApp.save_workpiece_lut(app)
                    app.can.save_position_table.assert_not_called()
                    self.assertFalse(readback.exists())
                file.write_text(json.dumps(result), encoding='utf-8')
                ProductionApp.save_workpiece_lut(app)
            stopped.assert_called_once_with(app.bench.service)
            app.can.save_position_table.assert_called_once_with(table)
            self.assertEqual(json.loads(readback.read_text(encoding='utf-8-sig')), dict(proof, serial='大工件', node=3))


class PositionProtocolTests(unittest.TestCase):
    def test_lost_replies_resolve_by_readback_and_tables_stay_bound_to_origin(self):
        for layout in ('legacy24', 'TLM3'):
            with self.subTest(layout=layout):
                link = WireLink(layout)
                proof = link.recalculate_position_zero()
                self.assertEqual(proof, dict(datum=TAG+3, zero_rad=0., node=5))
                self.assertEqual(link.operations.count((7,3)),1)
                table = dict(datum=proof['datum'], zero_rad=0., step_mm=.1, first_index=-15,
                             offset_um=list(range(-15,16)))
                table['crc32'] = table_crc(table)
                saved = link.save_position_table(table)
                self.assertEqual(saved['count'],31)
                self.assertEqual(link.chunks, table['offset_um'])
                self.assertEqual(link.operations.count((10,5)),3)
                self.assertEqual(link.save_position_table(table), saved)
                self.assertEqual(link.operations.count((10,6)),1)
                link.recalculate_position_zero()
                with self.assertRaisesRegex(ValueError,'零点已改变'):
                    link.save_position_table(table)


if __name__ == '__main__':
    unittest.main()
