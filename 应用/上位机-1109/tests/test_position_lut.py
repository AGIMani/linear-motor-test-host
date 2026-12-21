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
    _center_offsets,
    _outbound_knots,
    check_outbound_nodes,
    corrected,
    corrected_wire,
    datum_for_zero,
    encode_code_wire,
    ensure_lut_table,
    format_code_initializer,
    knot_raw_mm,
    lut_table_crc,
    make_result,
    parse_code_initializer,
    valid_table,
)
from prod_calibration import PositionNodeError, WeakHallSignalError
from prod_position_protocol import PositionCalibrationLink
from bench_telemetry import decode_telemetry


def write_rows(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


# Uneven Hall coverage at .2 and .3 mimics a step over both centers on the go leg.
REPAIRABLE_STEP = [(0., 0.), (.055, .1051), (.072, .1221), (.100, .130),
                   (.161, .258), (.162, .259), (.163, .260), (.180, .261),
                   (.339, .269), (.341, .270), (.342, .271), (.400, .400)]


def insert_repairable_step(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    replaced = 0
    output = []
    for row in rows:
        if row['direction'] == 'outbound' and abs(float(row['raw_mm'])) < .45:
            if replaced == len(REPAIRABLE_STEP):
                continue
            x, y = REPAIRABLE_STEP[replaced]
            row.update(raw_mm=-x, truth_mm=-y)
            replaced += 1
        output.append(row)
    assert replaced == len(REPAIRABLE_STEP)
    write_rows(path, output)


class PositionTableTests(unittest.TestCase):
    def test_medium_full_stroke_diagnoses_the_measured_channel_and_preserves_zero_check(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            cfg = dict(start_mm=0., end_mm=-17., motor_size='中电机', can_motor_id=2,
                       hall_parameters=[2100., 2100., 320., 310.], position_datum=TAG+1, position_zero_rad=0.)
            rows = []
            for leg, points in [('outbound', range(171)), ('return', range(170, -1, -1))]:
                for i in points:
                    rows.append(dict(direction=leg, truth_mm=-i/10, raw_mm=-i/10, sin_raw=1800+2*i,
                                     cos_raw=3224+i%5 if leg == 'outbound' else 1900+i,
                                     t=len(rows)*.01, seq=len(rows)+1))
            file = folder/'position_lut_samples.csv'
            write_rows(file, rows)
            args = (folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30))
            with self.assertRaisesRegex(WeakHallSignalError, 'Cos 半峰峰值 2 '):
                make_result(*args)
            with self.assertRaisesRegex(WeakHallSignalError, 'Cos 半峰峰值 2 '):
                check_outbound_nodes(folder, cfg, 30, simulated=True)

            for row in rows:
                row['cos_raw'] = 2000+row['truth_mm']*20
            write_rows(file, rows)
            self.assertTrue(valid_table(make_result(*args)['position_lut']))
            for row in rows:
                row['raw_mm'] -= 1.
            write_rows(file, rows)
            with self.assertRaisesRegex(ValueError, '去程未覆盖同一个板端和磁栅零点'):
                make_result(*args)

    def test_requested_stroke_sets_the_signed_grid_independently_of_raw_hall_travel(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            for sign in (-1, 1):
                for stroke, hall_end, expected in ((16.95, 16.95, 171), (19., 19., 191),
                        (21., 20.5, 211), (21., 21., 211), (21., 21.5, 211),
                        (21.9, 21.9, 220), (30., 30., 301)):
                    with self.subTest(sign=sign, stroke=stroke, hall_end=hall_end):
                        rows = []
                        steps = round(hall_end * 20)
                        for leg, indices in [('outbound', range(steps+1)), ('return', reversed(range(steps+1)))]:
                            for i in indices:
                                rows.append(dict(direction=leg, raw_mm=sign*hall_end*i/steps,
                                                 truth_mm=sign*stroke*i/steps, t=len(rows)*.01, seq=len(rows)+1))
                        write_rows(folder/'position_lut_samples.csv', rows)
                        cfg = dict(start_mm=0., end_mm=sign*stroke, position_datum=TAG+1, position_zero_rad=0.)
                        args = folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30)
                        result = make_result(*args)
                        self.assertTrue(result['quality_valid'], result['notes'])
                        self.assertEqual(result['lut_requested_points'], expected)
                        board = result['position_lut']
                        local = result.get('full_position_lut') or board
                        self.assertEqual(local['count'], expected)
                        self.assertEqual(knot_raw_mm(local, expected-1), sign*(expected-1)/10)
                        self.assertEqual(board['codes'], local['codes'][:220])
                        self.assertTrue(valid_table(board))
                        if hall_end == 20.5:
                            self.assertEqual(board['outbound_counts'][-5:], [0]*5)
                            self.assertGreater(board['outbound_counts'][-6], 0)
                            self.assertEqual(board['fine_offset_um'][-5:], [board['fine_offset_um'][-6]]*5)
                        if stroke == 21.:
                            old = make_result(*args, size_by_stroke=False)
                            self.assertEqual(old['position_lut']['count'], round(hall_end*10)+1)
                            self.assertNotIn('lut_requested_points', old)

    def test_group10_extends_to_both_raw_legs_within_firmware_capacity(self):
        from prod_board_position import caption
        from prod_position_lut import recorded_review_options
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            for size, stroke, out, back, expected in (
                    ('大电机', -21., -21.84, -21.917, 220), ('大电机', 21., 21.9, 21.9, 220),
                    ('小电机', -12., -12.5, -12.61, 128), ('小电机', 12., 12.36, 12.2, 125),
                    ('小电机', 12., 11.8, 11.8, 121), ('中电机', -17., -17.6, -17.8, 171)):
                with self.subTest(size=size, stroke=stroke, out=out, back=back):
                    rows = []
                    for leg, end, indices in [('outbound', out, range(1001)), ('return', back, range(1000, -1, -1))]:
                        for i in indices:
                            rows.append(dict(direction=leg, raw_mm=end*(i/1000), truth_mm=stroke*(i/1000),
                                             t=len(rows)*.01, seq=len(rows)+1))
                    write_rows(folder/'position_lut_samples.csv', rows)
                    cfg = dict(start_mm=0., end_mm=stroke, motor_size=size,
                               position_datum=TAG+1, position_zero_rad=0.)
                    args = folder, dict(config=cfg, simulated=True), dict(motor_size=size), dict(passive_current_limit_counts=30)
                    previous = make_result(*args, extend_to_hall=False)
                    result = make_result(*args)
                    table = result['position_lut']
                    self.assertEqual(table['count'], expected)
                    self.assertNotIn('full_position_lut', result)
                    self.assertTrue(result['quality_valid'], result['notes'])
                    self.assertEqual(table['codes'][:previous['position_lut']['count']], previous['position_lut']['codes'])
                    for record in (previous, result):
                        replay = make_result(*args, **recorded_review_options(record))
                        self.assertEqual(replay['position_lut'], record['position_lut'])
                    if size == '中电机':
                        self.assertNotIn('lut_hall_points', result)
                    elif abs(back) > 21.9:
                        self.assertEqual(result['lut_hall_points'], 221)
                        self.assertIn('220 点上限', caption(result))
                        self.assertEqual(table['outbound_counts'][-1], 0)
                        self.assertEqual(table['codes'][-1], table['codes'][-2])
                        self.assertNotEqual(corrected_wire(table, -21.9), -21.9)
                        self.assertEqual(corrected_wire(table, back), back)
                    else:
                        self.assertNotIn('220 点上限', caption(result))

    def test_group10_extension_never_pads_through_a_terminal_fold(self):
        from prod_position_lut import recorded_review_options
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            rows = []
            for leg, indices in [('outbound', range(481)), ('return', range(480, -1, -1))]:
                for i in indices:
                    x = i/40
                    raw = 1.1 * min(x, 23 - x)
                    rows.append(dict(direction=leg, raw_mm=raw, truth_mm=x, t=len(rows)*.01, seq=len(rows)+1))
            write_rows(folder/'position_lut_samples.csv', rows)
            cfg = dict(start_mm=0., end_mm=12., motor_size='小电机', position_datum=TAG+1, position_zero_rad=0.)
            args = folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30)
            result = make_result(*args)
            table = result['position_lut']
            self.assertGreater(table['count'], 121)
            self.assertLessEqual(table['count'], 128)
            self.assertGreater(table['outbound_counts'][-1], 0)
            self.assertLess(table['alignment_range']['stroke_mm'][-1], 11.5)
            self.assertEqual(make_result(*args, **recorded_review_options(result))['position_lut'], table)

    def test_generated_group10_limit_includes_zero_and_reports_the_actual_range(self):
        from prod_report import export_measurement
        from prod_stage_flash import alignment_hall_table
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            for sign in (-1, 1):
                with self.subTest(sign=sign):
                    rows = []
                    for leg, indices in [('outbound', range(221)), ('return', range(220, -1, -1))]:
                        for i in indices:
                            x = sign * i / 10
                            # Only the last (local-only) node has a nonzero code.
                            extra = (.07 if leg == 'outbound' else .09) if i == 220 else 0.
                            rows.append(dict(direction=leg, raw_mm=x, truth_mm=x+sign*extra,
                                             t=len(rows)*.01, seq=len(rows)+1))
                    write_rows(folder/'position_lut_samples.csv', rows)
                    link = WireLink('TLM3')
                    cfg = dict(start_mm=0., end_mm=sign*22., position_datum=datum_for_zero(link.zero), position_zero_rad=link.zero)
                    result = make_result(folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30))
                    self.assertTrue(result['quality_valid'], result['notes'])
                    local = result['full_position_lut']
                    self.assertEqual(local['count'], 221)
                    self.assertEqual(local['codes'][-1], sign)
                    self.assertTrue(all(result['series']['fit_mask']))
                    self.assertAlmostEqual(result['metrics']['return_validation']['after']['max_abs_mm'], .02)
                    self.assertEqual(result['firmware_lut_metrics']['return_validation']['after']['max_abs_mm'], 0.)
                    self.assertIn(f'220 点，原始霍尔位置 0 至 {sign*21.9:g} mm', result['notes'][0])

                    table = alignment_hall_table(result, {}, simulated=True)
                    self.assertEqual(table['count'], 220)
                    self.assertEqual(table['codes'], local['codes'][:220])
                    receipt = link.save_position_table(table)
                    self.assertTrue(receipt['verified'])
                    self.assertEqual(receipt['wire_bytes'], 220)
                    self.assertEqual(link.read_position_table()['codes'], local['codes'][:220])
                    export_measurement(folder, 'hall', result, {}, True)
                    preview = json.loads((folder/'位置补偿表_0x0A下发预览.json').read_bytes())
                    self.assertEqual((preview['wire_bytes'], preview['crc32']), (220, receipt['crc32']))
                    self.assertEqual(preview['codes'], local['codes'][:220])
                    with (folder/'位置补偿表.csv').open(encoding='utf-8-sig', newline='') as file:
                        knots = list(csv.DictReader(file))
                    self.assertEqual(len(knots), 221)
                    self.assertEqual(sum(k['列入组10']=='是' for k in knots), 220)
                    self.assertEqual(float(knots[-1]['霍尔原始位置mm']), sign*22.)
                    self.assertEqual(knots[-1]['下发补偿量mm'], '')

    def test_replay_of_scoped_group10_tables_uses_the_original_capacity(self):
        from prod_calibration import analyze_capture
        from prod_stage_flash import alignment_hall_table
        from prod_workflow import refresh_hall_result

        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            raw = folder/'原始数据'
            raw.mkdir()
            cfg = dict(start_mm=0., end_mm=22.5, motor_size='大电机', can_motor_id=3,
                       position_zero_rad=.2, position_datum=datum_for_zero(.2))
            meta = dict(simulated=True, config=cfg, hall_position=dict(profile=dict(motor_size='大电机')))
            (raw/'config.json').write_text(json.dumps(meta), encoding='utf-8')
            (raw/'result.json').write_text(json.dumps(dict(state='completed', planned_points=1)), encoding='utf-8')
            write_rows(raw/'hall_step_points.csv', [dict(point_index=0, hall_count=5, magnetic_relative_mm=0, direction='outbound')])
            write_rows(raw/'point_hall_samples.csv', [dict(point_index=0, sin_raw=1000, cos_raw=1300)]*5)
            rows = []
            for leg, indices in [('outbound', range(451)), ('return', range(450, -1, -1))]:
                for i in indices:
                    x = i / 20
                    board = 44. - x if leg == 'return' and x > 22. else x
                    rows.append(dict(direction=leg, raw_mm=board, truth_mm=x, t=.01*len(rows), seq=len(rows)+1,
                                     sin_raw=1000+30*x, cos_raw=1300+20*x))
            write_rows(raw/'position_lut_samples.csv', rows)
            settings = dict(passive_current_limit_counts=30)
            recipe = dict(start_mm=0., end_mm=22.5, motor_id=3, profile='large', settings=settings)
            for limit, by_stroke in ((200, False), (220, False), (220, True)):
                with self.subTest(limit=limit, size_by_stroke=by_stroke):
                    saved = analyze_capture(raw, 'hall', settings, lut_point_limit=limit, size_by_stroke=by_stroke)
                    if limit == 200:
                        saved.pop('lut_point_limit')  # Original 1207 files did not record the limit.
                    saved['hall_fitted'] = True
                    table = saved['position_lut']
                    self.assertEqual(table['count'], limit)
                    self.assertEqual(alignment_hall_table(saved, recipe, folder, simulated=True), table)
                    self.assertEqual(refresh_hall_result(folder, saved, settings)['position_lut'], table)
                    saved['position_lut'] = dict(table, crc32=table['crc32'] ^ 1)
                    with self.assertRaisesRegex(ValueError, '位置补偿表校验未通过'):
                        alignment_hall_table(saved, recipe, folder, simulated=True)

    def test_short_capture_cannot_fill_the_missing_stroke_endpoint(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            rows = []
            for leg, points in [('outbound', range(201)), ('return', reversed(range(201)))]:
                for i in points:
                    rows.append(dict(direction=leg, raw_mm=i/10, truth_mm=i/10, t=len(rows)*.01, seq=len(rows)+1))
            write_rows(folder/'position_lut_samples.csv', rows)
            cfg = dict(start_mm=0., end_mm=21., position_datum=TAG+1, position_zero_rad=0.)
            with self.assertRaisesRegex(ValueError, '未覆盖端点'):
                make_result(folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30))

    def test_zero_offset_tolerance_accepts_both_boundaries(self):
        with tempfile.TemporaryDirectory() as temp:
            raw = Path(temp)
            for offset in (-.200001, -.2, -.101093, .2, .200001):
                with self.subTest(offset=offset):
                    rows = [dict(direction='outbound', raw_mm=0., truth_mm=offset, t=0., seq=1),
                            dict(direction='outbound', raw_mm=-.1, truth_mm=-.1, t=.01, seq=2)]
                    write_rows(raw/'position_lut_samples.csv', rows)
                    if abs(offset) <= .2:
                        check_outbound_nodes(raw, {'end_mm': -17.}, 30, simulated=True)
                    else:
                        with self.assertRaisesRegex(ValueError, '去程未覆盖同一个板端和磁栅零点'):
                            check_outbound_nodes(raw, {'end_mm': -17.}, 30, simulated=True)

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
                self.assertEqual(lut['count'], 12)
                self.assertEqual(len(lut['codes']), 12)
                self.assertEqual(lut['outbound_counts'][-1], 0)
                self.assertEqual(lut['fine_offset_um'][-1], lut['fine_offset_um'][-2])
                self.assertEqual(lut['codes'][0], 0)
                self.assertEqual(lut['codes'][-1], sign * 1)
                self.assertTrue(format_code_initializer(lut).startswith('{0'))
                # Fine 1 um display curve eliminates 0.1 mm quantization sawtooth while wire codes stay 0.1 mm/code int8.
                self.assertIn('fine_offset_um', lut)
                self.assertEqual(len(lut['fine_offset_um']), 12)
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

    def test_adjacent_fine_knots_must_advance_by_at_least_one_micrometre(self):
        for sign in (-1, 1):
            for advance_um in (-3, 0, 1):
                with self.subTest(sign=sign, advance_um=advance_um), tempfile.TemporaryDirectory() as temp:
                    folder = Path(temp)
                    # For +1 um the two encoded positions tie, but the fine nodes advance.
                    truth = (0., .1, .1 + advance_um/1000, .3)
                    rows = []
                    for leg, indices in [('outbound', range(4)), ('return', reversed(range(4)))]:
                        for i in indices:
                            rows.append(dict(direction=leg, raw_mm=sign*i/10, truth_mm=sign*truth[i],
                                             t=len(rows)*.1, seq=len(rows)+1))
                    write_rows(folder/'position_lut_samples.csv', rows)
                    cfg = dict(start_mm=0., end_mm=sign*.3, position_datum=TAG+1, position_zero_rad=0.)
                    args = (folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30))
                    if advance_um > 0:
                        table = make_result(*args)['position_lut']
                        wire = corrected_wire(table, [sign*.1, sign*.2])
                        self.assertAlmostEqual(wire[0], wire[1])
                    else:
                        with self.assertRaises(PositionNodeError) as caught:
                            make_result(*args)
                        self.assertIn('节点回折' if advance_um else '节点持平', str(caught.exception))
                        self.assertIn(f'{sign*.1:.1f} → {sign*.2:.1f}', str(caught.exception))
                        delta = f'{sign*advance_um:+d}' if advance_um else '0'
                        self.assertIn(f'变化 {delta} μm', str(caught.exception))

    def test_interpolation_only_changes_the_faulty_pair_in_both_tables(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign), tempfile.TemporaryDirectory() as name:
                folder = Path(name)
                rows = []
                for leg, points in [('outbound', REPAIRABLE_STEP), ('return', reversed(REPAIRABLE_STEP))]:
                    for x, y in points:
                        rows.append(dict(direction=leg, raw_mm=sign*x, truth_mm=sign*y,
                                         t=len(rows)*.01, seq=len(rows)+1))
                path = folder/'position_lut_samples.csv'
                write_rows(path, rows)
                cfg = dict(start_mm=0., end_mm=sign*.4, position_datum=TAG+1, position_zero_rad=0.)
                self.assertEqual(check_outbound_nodes(folder, cfg, 30, simulated=True), [sign*2, sign*3])
                result = make_result(folder, dict(config=cfg, simulated=True), {}, dict(passive_current_limit_counts=30))
                table = result['position_lut']
                self.assertTrue(valid_table(table))
                self.assertEqual(table['outbound_counts'], [1, 3, 4, 3, 1])
                # The unchanged first bin has a +50.1 um median and a different exact-center value.
                self.assertEqual(table['fine_offset_um'], [sign*v for v in (0, 50, 62, -33, 0)])
                self.assertEqual(table['codes'], [sign*v for v in (0, 1, 1, 0, 0)])
                self.assertIn('中心法', result['fit'])

                # Both centers lie in this one sampling interval. A lost Hall frame invalidates it.
                for row in rows[8:]:
                    row['seq'] += 1
                write_rows(path, rows)
                with self.assertRaisesRegex(PositionNodeError, '缺少中心实测帧或同段连续跨中心帧'):
                    check_outbound_nodes(folder, cfg, 30, simulated=True)

    def test_consecutive_frame_numbers_on_separate_acquisition_segments_cannot_form_a_bracket(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            cfg = dict(start_mm=0., end_mm=.4, position_datum=TAG+1, position_zero_rad=0.,
                       scale_reference_mm=0., coordinate_sign=1, pair_gap_s=.02)
            meta = dict(config=cfg)
            (folder/'config.json').write_text(json.dumps(meta))
            halls, scales = [], []
            for i, (x, y) in enumerate(REPAIRABLE_STEP):
                t = 1 + i*.1
                frame = bytearray(64)
                frame[20:22], frame[60:] = b'L1', b'TLM3'
                struct.pack_into('<f', frame, 16, x)
                halls.append(dict(t=t, seq=i+1, raw_hex=frame.hex()))
                for at in (t-.005, t+.005):
                    scales.append(dict(t=at, seq=len(scales)+1, value=y, reference_mm=0., coordinate_sign=1))
            write_rows(folder/'raw_hall.csv', halls)
            write_rows(folder/'raw_scale.csv', scales)
            def segment(first, last):
                return dict(direction='outbound', start_mono_s=halls[first]['t'], end_mono_s=halls[last]['t'])
            self.assertEqual(check_outbound_nodes(folder, cfg, 30, segments=[segment(0, -1)]), [2, 3])
            split = [segment(0, 7), segment(8, -1)]
            (folder/'segments.json').write_text(json.dumps(split))
            with self.assertRaisesRegex(PositionNodeError, '缺少中心实测帧') as early:
                check_outbound_nodes(folder, cfg, 30, segments=split)
            with self.assertRaises(PositionNodeError) as final:
                make_result(folder, meta, {}, dict(passive_current_limit_counts=30))
            self.assertEqual(str(early.exception), str(final.exception))

    def test_exact_center_precedes_first_valid_crossing_and_later_exact_frames(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                readings = [(.19, .50, 0, 1), (.21, .60, 1, 3),  # lost seq
                            (.19, .40, 2, 4), (.21, .42, 1, 5),  # reversed clock
                            (.19, .32, 4, 6), (.21, .34, 5, 7),  # separate captures
                            (.19, .26, 6, 8), (.21, .28, 7, 9),
                            (.19, .80, 8, 10), (.21, .90, 9, 11)]
                pairs = [('outbound', sign*x, sign*y, t, seq) for x, y, t, seq in readings]
                def offset():
                    return _center_offsets(pairs, range(len(pairs)), [sign*2], sign, {5})[sign*2]
                self.assertAlmostEqual(offset(), sign*.07)
                encoded, = struct.unpack('<f', struct.pack('<f', sign*.2))
                pairs.extend([('outbound', encoded, sign*.29, 10., 12),
                              ('outbound', sign*.2, sign*.31, 11., 13)])
                self.assertAlmostEqual(offset(), sign*.09)
                # Consecutive sequence numbers cannot bridge an excluded row in a limited prefix.
                broken = [pairs[6], pairs[0], pairs[7]]
                self.assertEqual(_center_offsets(broken, [0, 2], [sign*2], sign, ()), {})

    def test_overlapping_faults_keep_zero_fixed_and_a_new_neighbor_fault_rejects_the_round(self):
        def fit(medians, exact):
            pairs = [('outbound', 0., .09, 0., 1)]
            for i, (median, center_truth) in enumerate(zip(medians, exact), 1):
                center = i/10
                for displacement in (-.01, 0., .01):
                    truth = median + displacement if displacement else center_truth
                    pairs.append(('outbound', center+displacement, truth, len(pairs)*.01, len(pairs)+1))
            return _outbound_knots(pairs, range(len(pairs)), 1)
        _, offsets, repaired = fit([-.01, -.03, .30], [.11, .21, .30])
        self.assertEqual(repaired, [1, 2])
        self.assertEqual(offsets[0], 0.)
        self.assertAlmostEqual(offsets[1], .01)
        self.assertAlmostEqual(offsets[2], .01)
        # Repairing .2 and .3 creates a new .3 -> .4 fault. Do not replace a third bin.
        with self.assertRaisesRegex(PositionNodeError, '中心法整表复查.*0.3 → 0.4 mm.*变化 -20 μm'):
            fit([.10, .25, .24, .30], [.10, .31, .32, .45])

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
        self.lut_segments = {0x11: [], 0x14: []}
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
            if op in self.lut_segments:
                self.lut_segments[op].append((b5, b6))
            if op == 0x10:
                assert self.disabled
                self.session = dict(token=token, enable=b5, count=b6, next_idx=0, wire=bytearray())
                return bytes((self.motor_id, 2, 0x10, 10, token, 0, b5, 0))
            if op == 0x11:
                assert self.session and self.session['token'] == token and b5 == self.session['next_idx']
                assert 1 <= b6 <= 56 and len(body) == 56 and not any(body[b6:])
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
    def test_220_byte_group10_round_trip_and_reject_221_before_transfer(self):
        link = WireLink('TLM3')
        codes = [0] + [i - 128 for i in range(218)] + [127]
        parsed = parse_code_initializer(format_code_initializer(codes))
        table = ensure_lut_table(dict(enable=2, zero_rad=link.zero, codes=parsed))
        saved = link.save_position_table(table)
        self.assertEqual(saved['wire_bytes'], 220)
        self.assertTrue(saved['verified'])
        segments = [(0, 56), (56, 56), (112, 56), (168, 52)]
        self.assertEqual(link.lut_segments, {0x11: segments, 0x14: segments})
        readback = link.read_position_table()
        self.assertEqual(readback['codes'], codes)
        self.assertEqual(readback['crc32'], table['crc32'])
        operations = list(link.operations)
        with self.assertRaisesRegex(ValueError, '220'):
            parse_code_initializer(format_code_initializer(codes + [1]))
        with self.assertRaisesRegex(ValueError, '220'):
            link.save_position_table(dict(enable=2, zero_rad=link.zero, codes=codes + [1]))
        self.assertEqual(link.operations, operations)
        self.assertEqual(link.disabled, 1)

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
