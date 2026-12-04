"""Exercise Hall/scale pairing, direct 0.1 mm/code int8 LUT, and 0x20E Group 10 protocol without hardware."""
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

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_position_lut import (
    DIRECT_SCHEMA,
    TAG,
    corrected,
    corrected_wire,
    datum_for_zero,
    encode_code_wire,
    ensure_lut_table,
    format_code_initializer,
    lut_table_crc,
    make_result,
    valid_table,
)
from prod_position_protocol import PositionCalibrationLink
from bench_telemetry import decode_telemetry


def write_rows(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class PositionTableTests(unittest.TestCase):
    def test_official_0x20e_protocol_crc_example_and_user_rounding_example(self):
        # 0x20E protocol doc example: enable=1, count=3, codes=[0, -3, -2] -> bytes 01 03 00 FD FE -> CRC32 0x12E031A8.
        wire = encode_code_wire([0, -3, -2])
        self.assertEqual(wire, bytes.fromhex('00 FD FE'))
        self.assertEqual(lut_table_crc(1, 3, wire), 0x12E031A8)
        # User example: raw=1.2 mm, truth=1.4 mm -> diff=+0.2 mm -> code=2 -> corrected=1.2 + 0.1*2 = 1.4 mm.
        codes = [0] * 13
        codes[12] = round((1.4 - 1.2) / 0.1)
        self.assertEqual(codes[12], 2)
        tbl = ensure_lut_table(dict(enable=2, codes=codes, zero_rad=0.0))
        self.assertAlmostEqual(float(corrected(tbl, 1.2)), 1.4, places=6)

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
                self.assertEqual(lut['schema'], DIRECT_SCHEMA)
                self.assertEqual(lut['enable'], 2 if sign > 0 else 1)
                self.assertEqual(lut['count'], 11)
                self.assertEqual(len(lut['codes']), 11)
                self.assertEqual(lut['codes'][0], 0)
                self.assertEqual(lut['codes'][-1], sign * 1)
                self.assertTrue(format_code_initializer(lut).startswith('{0'))
                # Fine 1 um display curve eliminates 0.1 mm quantization sawtooth while wire codes stay 0.1 mm/code int8.
                self.assertIn('fine_offset_um', lut)
                self.assertEqual(len(lut['fine_offset_um']), 11)
                self.assertEqual(lut['fine_offset_um'][0], 0)
                self.assertAlmostEqual(lut['fine_offset_um'][3], sign * 30, delta=2)
                self.assertEqual(lut['codes'][3], 0)
                self.assertLess(result['metrics']['outbound']['after']['rmse_mm'], .005)
                self.assertLess(result['metrics']['return_validation']['after']['max_abs_mm'], .005)
                self.assertAlmostEqual(float(corrected(lut, sign*.55)), sign*.605, delta=.002)
                self.assertAlmostEqual(float(corrected_wire(lut, sign*.55)), sign*.60, delta=.055)
                self.assertIn('firmware_lut_metrics', result)
                self.assertEqual(result['series']['hall_seq'][0], 1)
                self.assertTrue(all(result['series']['fit_mask']))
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
        self.zero = .25
        self.zero_calls = 0
        self.motor_id = 5
        self.flash_lut = dict(enable=0, count=0, crc32=0, wire=b'')
        self.session = None
        self.operations = []
        self.disabled = 0
        self.lost_commit_once = False

    def latest_sample(self):
        return SimpleNamespace(t=time.monotonic() + .05, packet=dict(
            telemetry_format=self.layout, pos_act=0.,
            hall_zero_angle_rad=self.zero, hall_raw_position_mm=0.))

    def disable_and_verify(self, *, limit_A):
        assert self.layout == 'TLM3'
        self.disabled += 1

    def disable_for_ota(self, *, limit_A, allow_legacy_pre_ota):
        assert self.layout == 'legacy24' and allow_legacy_pre_ota
        self.disabled += 1

    @contextmanager
    def _position_exchange(self):
        def wire(op, group, body=b'', match=None, *, token=0, b5=0, b6=0,
                 expected_len=None, status_index=None, timeout=2.0):
            self.operations.append((group, op))
            if group == 7:
                r = bytearray(48)
                r[:8] = bytes((self.motor_id, 2, op, 7, 0, 1, 1, 2))
                if op == 3:
                    self.zero_calls += 1
                    self.zero = struct.unpack('<f', struct.pack('<f', 0.125 * self.zero_calls))[0]
                    self.flash_lut = dict(enable=0, count=0, crc32=0, wire=b'')
                    if self.zero_calls == 1:
                        raise TimeoutError('lost zero ACK')
                elif op == 1:
                    self.zero, = struct.unpack_from('<f', body, 0)
                struct.pack_into('<f', r, 8, self.zero)
                assert match is None or match(r)
                return bytes(r)
            assert group == 10 and op >= 0x10
            if op == 0x10:
                assert self.disabled
                self.session = dict(token=token, enable=b5, count=b6, next_idx=0, wire=bytearray())
                return bytes((self.motor_id, 2, 0x10, 10, token, 0, b5, 0))
            if op == 0x11:
                assert self.session and self.session['token'] == token and b5 == self.session['next_idx']
                assert 1 <= b6 <= 56
                self.session['wire'].extend(body[:b6])
                self.session['next_idx'] += b6
                return bytes((self.motor_id, 2, 0x11, 10, token, self.session['next_idx'], b5, 0))
            if op == 0x12:
                assert self.session and self.session['token'] == token
                assert self.session['next_idx'] == self.session['count']
                crc32, = struct.unpack_from('<I', body, 0)
                w = bytes(self.session['wire'])
                assert crc32 == lut_table_crc(self.session['enable'], self.session['count'], w)
                self.flash_lut = dict(enable=self.session['enable'], count=self.session['count'], crc32=crc32, wire=w)
                self.session = None
                if not self.lost_commit_once:
                    self.lost_commit_once = True
                    raise TimeoutError('lost commit ACK')
                return bytes((self.motor_id, 2, 0x12, 10, token, self.flash_lut['count'], 0, 0))
            if op == 0x13:
                r = bytearray(12)
                r[:8] = bytes((self.motor_id, 2, 0x13, 10, token, self.flash_lut['enable'], self.flash_lut['count'], 0))
                struct.pack_into('<I', r, 8, self.flash_lut['crc32'])
                return bytes(r)
            if op == 0x14:
                r = bytearray(64)
                r[:8] = bytes((self.motor_id, 2, 0x14, 10, token, b5, b6, 0))
                r[8:8 + b6] = self.flash_lut['wire'][b5:b5 + b6]
                return bytes(r)
            raise AssertionError(f'unexpected op {op:#x}')
        yield wire


class PositionProtocolTests(unittest.TestCase):
    def test_restore_saved_zero_off_origin_still_checks_flash_and_fresh_telemetry(self):
        from unittest.mock import patch

        link = WireLink('TLM3')
        def sample(offset, echoed=None):
            return SimpleNamespace(t=time.monotonic()+.05, packet=dict(
                telemetry_format='TLM3', pos_act=offset, hall_raw_position_mm=offset,
                hall_zero_angle_rad=link.zero if echoed is None else echoed))
        with patch.object(link, 'latest_sample', side_effect=lambda: sample(-2.)):
            proof = link.save_position_zero(.3, tolerance=.1, verify_at_zero=False)
            self.assertEqual(proof['from_flash'], 1)
            self.assertEqual(link.operations, [(7, 1), (7, 0)])
            self.assertFalse(link._verify_tlm_zero(.3, 'TLM3', tolerance=.1, timeout=.005))
        with patch.object(link, 'latest_sample', side_effect=lambda: sample(-2., echoed=.4)):
            self.assertFalse(link._verify_tlm_zero(.3, 'TLM3', at_zero=False, timeout=.005))
        with patch.object(link, 'latest_sample', side_effect=lambda: sample(.100000000001)):
            self.assertTrue(link._verify_tlm_zero(.3, 'TLM3', tolerance=.1, timeout=.02))

    def test_lost_replies_resolve_by_readback_and_tables_stay_bound_to_origin(self):
        for layout in ('legacy24', 'TLM3'):
            with self.subTest(layout=layout):
                link = WireLink(layout)
                proof = link.recalculate_position_zero()
                self.assertEqual(proof, dict(datum=datum_for_zero(0.125), zero_rad=0.125, from_flash=1, node=5, verified=True))
                self.assertEqual(link.operations.count((7, 3)), 1)
                # 120 points -> 3 segments (56 + 56 + 8 points = 120 wire bytes)
                codes = [0] + [(i % 7) - 3 for i in range(1, 120)]
                table = ensure_lut_table(dict(
                    enable=1,
                    count=120,
                    zero_rad=proof['zero_rad'],
                    datum=proof['datum'],
                    codes=codes,
                ))
                saved = link.save_position_table(table)
                self.assertEqual(saved['count'], 120)
                self.assertEqual(saved['wire_bytes'], 120)
                self.assertEqual(link.operations.count((10, 0x11)), 3)
                self.assertEqual(link.operations.count((10, 0x12)), 1)
                readback = link.read_position_table()
                self.assertEqual(readback['codes'], codes)
                self.assertEqual(readback['offset_um'], [c * 100 for c in codes])
                link.recalculate_position_zero()
                with self.assertRaisesRegex(ValueError, '零点已改变'):
                    link.save_position_table(table)


if __name__ == '__main__':
    unittest.main()
