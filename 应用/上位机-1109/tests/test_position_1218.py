"""Exercise the production broker with a strict byte-level board, never a physical device."""
import json
import struct
import tempfile
import threading
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from prod_env import ensure_tools_on_path,resolve_tools_dir
ensure_tools_on_path(resolve_tools_dir())
import prod_board_position as board
import prod_cos_lut as cos
from prod_position_protocol import PositionCalibrationLink
from prod_report import csv_rows, save_json


class Device(PositionCalibrationLink):
    def __init__(self):
        self.client=SimpleNamespace(_send=self.send)
        self.bus=object()
        self.lock=threading.Lock()
        self.stop_event=threading.Event()
        self.hall_param_broker=None
        self.motor_id=5
        self.motor_type=1
        self.data=b''
        self.operations=[]
        self.timeout=False
        self.error=False
        self.corrupt=False
        self.bad_offset=False
        self.shutdown=0

    def check(self):
        pass

    def _position_shutdown(self,limit_A=.05):
        self.shutdown+=1

    def send(self,arb,frame):
        node,req,op,group,token,offset,n=struct.unpack_from('<5BHB',frame)
        assert (arb,node,req,group)==(0x20E,5,1,13)
        assert len(frame)=={0x11:64,0x12:12}.get(op,8)
        self.operations.append((op,offset,n))
        status=0
        body=b''
        if op==0x13:
            assert offset==n==0
            status=0 if self.data else 7
            offset=len(self.data)
            body=struct.pack('<IBBH',zlib.crc32(self.data),1,self.motor_type,0)
        elif op==0x14:
            assert (offset,n) in ((0,56),(56,56),(112,12))
            body=self.data[offset:offset+n].ljust(56,b'\x00')
            if self.corrupt:
                body=bytes([body[0]^1])+body[1:]
            if self.bad_offset:
                offset+=1
        elif op==0x10:
            assert offset==124 and n==0
            self.pending=b''
            self.token=token
        elif op==0x11:
            assert len(self.pending)==offset and token==self.token
            assert frame[8+n:]==bytes(56-n)
            self.pending+=frame[8:8+n]
        elif op==0x12:
            assert offset==n==0 and token==self.token
            assert len(self.pending)==124 and frame[8:]==struct.pack('<I',zlib.crc32(self.pending))
            if self.error:
                status=5
            else:
                self.data=self.pending
            if self.timeout:
                raise TimeoutError()
        else:
            raise AssertionError(op)
        reply=struct.pack('<5BHB',node,2,op,13,token,offset,status)+body
        self.hall_param_broker.note(arb,reply)
        self.hall_param_broker.note(arb,reply[:4]+bytes([token^1])+reply[5:7]+bytes([4])+reply[8:])


class CosWireTests(unittest.TestCase):
    def setUp(self):
        self.device=Device()
        self.values=[1993.24+i*3.21 for i in range(31)]
        self.wire=struct.pack('<31f',*self.values)
        self.table=dict(values=self.values,crc32=zlib.crc32(self.wire))

    def test_upload_read_and_reuse(self):
        d=self.device
        self.assertFalse(d.check_cos_support()['present'])
        saved=d.ensure_cos_table(self.table)
        self.assertTrue(cos.matches(self.table,saved))
        self.assertEqual(d.data,self.wire)
        self.assertEqual(d.operations[2:],[(16,124,0),(17,0,56),(17,56,56),(17,112,12),
            (18,0,0),(19,0,0),(20,0,56),(20,56,56),(20,112,12)])
        self.assertTrue(d.ensure_cos_table(self.table)['reused'])
        self.assertTrue(d.ensure_cos_table(self.table,read_only=True)['verified'])
        self.assertEqual(sum(op==18 for op,*_ in d.operations),1)
        self.assertEqual(d.shutdown,2)

    def test_lost_commit_ack_is_never_repeated(self):
        d=self.device
        d.timeout=True
        self.assertTrue(d.ensure_cos_table(self.table)['save_ack_timeout'])
        self.assertEqual(sum(op==18 for op,*_ in d.operations),1)
        self.assertIsNone(d.hall_param_broker)

    def test_error_bad_readback_or_wrong_motor(self):
        d=self.device
        with self.assertRaises(ValueError):
            d.ensure_cos_table(self.table,read_only=True)
        d.motor_type=2
        with self.assertRaises(ValueError):
            d.ensure_cos_table(self.table)
        self.assertFalse(any(op==16 for op,*_ in d.operations))
        d.motor_type=1
        d.error=True
        with self.assertRaisesRegex(RuntimeError,'CRC32'):
            d.ensure_cos_table(self.table)
        d.data=self.wire
        d.corrupt=True
        with self.assertRaisesRegex(ValueError,'CRC32'):
            d.read_cos_table()
        d.bad_offset=True
        with self.assertRaisesRegex(ValueError,'偏移'):
            d.read_cos_table()

    def test_reject_non_medium_device_before_any_cos_segments(self):
        d=self.device
        d.data=self.wire
        for motor in (0,2):
            d.motor_type=motor
            with self.assertRaisesRegex(ValueError,'中电机'):
                d.read_cos_table()
            with self.assertRaisesRegex(ValueError,'中电机'):
                d.ensure_cos_table(self.table)
        self.assertEqual([op for op,*_ in d.operations],[0x13]*4)

    def test_invalid_float32(self):
        for value in (0,-1,float('nan'),float('inf'),4096,self.values[1]-1.e-7):
            with self.assertRaises(ValueError):
                cos.encode([value]+self.values[1:])
        with self.assertRaises(ValueError):
            cos.encode(self.values[:-1])
        self.device.data=bytes(124)
        self.assertFalse(self.device.read_cos_table()['usable'])


class Group11CompatibilityTests(unittest.TestCase):
    def test_v2_offset_never_receives_legacy_writes(self):
        from contextlib import nullcontext
        from prod_stage_flash import _verify_angle_lut
        from prod_position_protocol import elec_lut_crc
        from prod_position_lut import datum_for_zero
        reply=struct.pack('<8Bf',5,2,0,11,0,1,1,2,1.25).ljust(48,b'\0')
        exchange=Mock(return_value=reply)
        d=Device()
        d._position_exchange=lambda:nullcontext(exchange)
        datum=datum_for_zero(.5)
        d._position_info=lambda _:dict(datum=datum)
        info=_verify_angle_lut(d,None,None,5,.05)
        self.assertEqual(info['position_offset_mm'],1.25)
        self.assertFalse(info['supported'])
        self.assertNotIn('enabled',info)
        table=dict(datum=datum,first_index=0,delta_01mrad=[0,1,2])
        table['crc32']=elec_lut_crc(table)
        with self.assertRaisesRegex(ValueError,'偏置'):
            _verify_angle_lut(d,table,None,5,.05)
        with self.assertRaisesRegex(ValueError,'偏置'):
            d.set_elec_lut_enable_ram(False)
        with self.assertRaisesRegex(ValueError,'偏置'):
            d.save_elec_lut(table)
        self.assertEqual([c.args for c in exchange.call_args_list],[(0,11)]*4)

    def test_keep_legacy_and_reject_malformed_offsets(self):
        old=struct.pack('<8B',5,2,0,11,0,1,1,1).ljust(48,b'\0')
        self.assertTrue(PositionCalibrationLink._elec_lut_info(lambda *_:old)['enabled'])
        for count,version,offset in [(1,3,1.0),(1,2,float('nan')),(2,2,0.)]:
            reply=struct.pack('<8Bf',5,2,0,11,0,count,1,version,offset).ljust(48,b'\0')
            with self.assertRaises(ValueError):
                PositionCalibrationLink._elec_lut_info(lambda *_:reply)


class PositionReportTests(unittest.TestCase):
    def test_group10_range_uses_transmitted_knots_before_cos(self):
        from prod_position_lut import ensure_lut_table
        lut=ensure_lut_table(dict(enable=1,zero_rad=0.,codes=[0]*160+[8]))
        lut['alignment_range']=dict(stroke_mm=[0.,-15.1],requested_stroke_mm=[0.,-16.95])
        result=dict(recipe=dict(profile='medium'),position_lut=lut,full_position_lut=dict(count=171,codes=[0]*171),
                    position_cos_lut=dict(crc32=88,warnings=['目标超出范围，已线性外推']))
        page=board.html(result,'位置补偿表数据',lambda path,label:path)
        self.assertEqual(page.count('<p>'),2)
        self.assertTrue(page.startswith('<p>组 10 位置下发表'))
        self.assertTrue(page.endswith(cos.PROOF+'</p>'))
        for extra in ('<h3>', '<table>', '位置误差.csv', '复测记录', '已线性外推', '尚未验证'):
            self.assertNotIn(extra, page)
        for ext in ('json','csv','svg'):
            self.assertIn('位置COS补偿表.'+ext,page)
        self.assertIn('组 10 位置下发表 · <strong>161 点</strong>',page)
        self.assertIn('原始霍尔位置 <strong>0.0 至 -16.0 mm</strong>',page)
        self.assertIn('步距 0.1 mm',page)
        self.assertIn('位置补偿表数据/位置补偿表_0x0A下发预览.json',page)
        self.assertLess(page.index('组 10 位置下发表'),page.index('组 13 · 31 点'))
        self.assertNotIn('-0.0 至',page)
        self.assertNotIn('171 点',page)

    def test_group10_coverage_uses_motor_size_for_both_legs_and_report(self):
        from prod_position_lut import ensure_lut_table
        # Small and medium motors may both use node 2.
        for size, node, point in (('large', 3, 19), ('medium', 2, 15), ('small', 2, 12)):
            for sign, enable in ((-1, 1), (1, 2)):
                with self.subTest(size=size, sign=sign):
                    recipe = dict(profile=size, motor_id=node, end_mm=sign*point)
                    table = ensure_lut_table(dict(enable=enable, zero_rad=0., codes=[0]*(10*point+1)))
                    series = dict(direction=['outbound', 'return'], position_mm=[sign*point]*2,
                                  raw_mm=[sign*point, sign*(point+.01)])
                    result = dict(position_lut=table, recipe=recipe, series=series)
                    text = board.caption(result)
                    self.assertIn(f'磁栅行程 {point} mm', text)
                    self.assertIn('组 10 未覆盖回程', text)
                    page = board.html(result, 'hall', lambda p,l:p)
                    self.assertEqual(page.count('<p>'),1)
                    self.assertNotIn('磁栅行程', page)
                    self.assertNotIn('组 10 未覆盖回程', page)
                    series['raw_mm'][1] = sign*point
                    self.assertIn('已覆盖两程', board.group10_coverage(result))
                    recipe['end_mm'] = sign*(point-.01)
                    self.assertEqual(board.group10_coverage(result), '')

    def test_group10_coverage_handles_saved_sizes_folds_and_short_strokes(self):
        from prod_position_lut import ensure_lut_table
        table = ensure_lut_table(dict(enable=1, zero_rad=0., codes=[0]*201))
        for label, point in (('大电机', 19), ('中电机', 15), ('小电机', 12)):
            with self.subTest(label=label):
                series = dict(direction=['outbound', 'return'], position_mm=[-point]*2, raw_mm=[-point+.1]*2)
                result = dict(profile=dict(motor_size=label), series=series, position_lut=dict(table),
                              lut_requested_points=10*point)
                self.assertEqual(board.group10_coverage(result), '')
                result['lut_requested_points'] += 1
                self.assertIn('已覆盖两程', board.group10_coverage(result))
                result['position_lut']['alignment_range'] = dict(
                    requested_stroke_mm=[0., -point-.4], stroke_mm=[0., -point+.2])
                result['group10_review'] = dict(fold_bin=point*10-1)
                self.assertIn(f'磁栅 {point} mm 已超出回折前的制表区间', board.group10_coverage(result))
                result['group10_review']['fold_bin'] += 1
                self.assertIn('已覆盖两程', board.group10_coverage(result))
        result['recipe'] = dict(profile='medium')
        self.assertIn('机型标记不一致', board.group10_coverage(result))

    def test_group10_compares_15mm_ruler_crossings_to_the_transmitted_range(self):
        from prod_position_lut import ensure_lut_table
        for sign, enable in ((-1, 1), (1, 2)):
            # Return first, one exact sample, one interpolated crossing outside the fit mask.
            series = dict(direction=['return', 'return', 'outbound', 'outbound'],
                          position_mm=[sign*x for x in (15.1, 15., 14.9, 15.1)],
                          raw_mm=[sign*x for x in (16., 15.9, 15.95, 15.99)],
                          joined=[False, True, False, True], fit_mask=[False]*4, corrected_mm=[0.]*4)
            for count in (160, 161):
                with self.subTest(enable=enable, count=count):
                    table = ensure_lut_table(dict(enable=enable, zero_rad=0., codes=[0]*count))
                    result = dict(position_lut=table, full_position_lut=dict(count=171), series=series,
                                  recipe=dict(end_mm=sign*16.95))
                    page = board.html(result, 'hall', lambda p,l:p)
                    status = board.caption(result, status='回读一致')
                    self.assertIn('回读一致', status)
                    self.assertNotIn('【警告】', page)
                    self.assertIn(f'{count} 点', page)
                    for text in (board.caption(result), status):
                        self.assertIn(f'去程 {sign*15.97:.3f} mm', text)
                        self.assertIn(f'回程 {sign*15.9:.3f} mm', text)
                        self.assertEqual('【警告】' in text, count == 160)
                        self.assertIn('组 10 未覆盖去程。' if count == 160 else '已覆盖两程', text)

    def test_group10_no_fixed_length_cutoff_and_no_extrapolation_across_gaps(self):
        from prod_position_lut import ensure_lut_table
        table = ensure_lut_table(dict(enable=1, zero_rad=0., codes=[0]*150))
        series = dict(direction=['outbound', 'outbound', 'return'],
                      position_mm=[-14.9, -15.1, -15.], raw_mm=[-14.7, -14.9, -14.9])
        result = dict(position_lut=table, series=series, recipe=dict(end_mm=-16.95))
        self.assertIn('已覆盖两程', board.caption(result))
        for gap in (dict(joined=[False]*3), dict(hall_seq=[8,10,11]),
                    dict(hall_segment_starts=[1]), dict(position_mm=[-14.8, -14.9, -15.]),
                    dict(position_mm=[-14.6, -15.4, -15.])):
            text = board.caption(dict(result, series=dict(series, **gap)))
            self.assertIn('去程缺少连续实测数据，无法确认覆盖', text)
            self.assertNotIn('已覆盖两程', text)
        self.assertEqual(board.group10_coverage(dict(result, recipe=dict(end_mm=-12.4))), '')

    def test_group10_does_not_treat_a_folded_reading_as_valid_coverage(self):
        from prod_position_lut import ensure_lut_table
        table = ensure_lut_table(dict(enable=1, zero_rad=0., codes=[0]*150))
        table['alignment_range'] = dict(stroke_mm=[0., -14.7], requested_stroke_mm=[0., -17.])
        travel = [-i/10 for i in range(171)]
        series = dict(direction=['outbound']*171 + ['return']*171, position_mm=travel + travel[::-1])
        series['raw_mm'] = [x if x >= -14.9 else -29.8-x for x in series['position_mm']]
        result = dict(position_lut=table, series=series)
        self.assertIn('已超出回折前的制表区间', board.caption(result))
        # Arrival tolerance can shorten the motion range without losing the 15 mm raw knot.
        series['raw_mm'] = [(x if x >= -15.1 else -30.2-x)*.95 for x in series['position_mm']]
        self.assertIn('已覆盖两程', board.caption(result))

    def test_stale_table_cannot_enable_group13_on_other_sizes(self):
        from prod_position_lut import ensure_lut_table
        lut=ensure_lut_table(dict(enable=1,zero_rad=0.,codes=[0]*121))
        for size,node in [('small',2), ('large',3)]:
            with self.subTest(size=size):
                recipe=dict(profile=size,motor_id=node)
                result=dict(position_lut=lut,recipe=recipe,position_cos_lut=dict(crc32=123,warnings=[]),
                            cos_error='过期记录')
                self.assertFalse(board.is_medium(result))
                self.assertIsNone(board.identity(result)['group13_crc32'])
                page=board.html(result,'hall',lambda p,l:p)
                self.assertIn('组 10 位置下发表',page)
                self.assertNotIn('组 13',page)
                self.assertNotIn('位置COS',page)
                self.assertNotIn('融合',page)
                with tempfile.TemporaryDirectory() as folder:
                    with self.assertRaisesRegex(ValueError,'仅适用于中电机'):
                        cos.generate(folder,result,recipe,False)
                    self.assertFalse(list(Path(folder).iterdir()))

    def test_group10_positive_direction_without_cos(self):
        from prod_position_lut import ensure_lut_table
        lut=ensure_lut_table(dict(enable=2,zero_rad=0.,codes=[0]*12))
        page=board.html(dict(position_lut=lut),'hall',lambda *_:'')
        self.assertIn('12 点',page)
        self.assertIn('0.0 至 1.1 mm',page)
        self.assertNotIn('组 13',page)


class MediumCosBranchTests(unittest.TestCase):
    @staticmethod
    def scan(folder, outbound, returning, size='中电机'):
        from prod_position_lut import datum_for_zero
        rows = []
        for leg, points in (('outbound', outbound), ('return', reversed(returning))):
            for truth, raw in points:
                rows.append(dict(direction=leg, truth_mm=-truth, raw_mm=-raw,
                                 t=len(rows)*.01, seq=len(rows)+1))
        csv_rows(folder/'position_lut_samples.csv', rows)
        cfg = dict(position_zero_rad=0., position_datum=datum_for_zero(0.), motor_size=size,
                   start_mm=0., end_mm=-17.)
        return folder, dict(simulated=True, config=cfg), {}, dict(passive_current_limit_counts=30)

    def test_center_repair_includes_14p2_but_late_dip_does_not_require_repair(self):
        from prod_position_lut import check_outbound_nodes, make_result, recorded_review_options
        clean = [(k/10, k/10) for k in range(171)]
        # The 14.2 bin's median is bad. The exact center is good. A real
        # second branch at 14.8 returns to an already occupied Hall bin.
        noisy = clean[:142] + [(14.16, 14.01), (14.18, 14.01)] + clean[142:148] + [(14.8, 7.)] + clean[149:]
        for leg in ('outbound', 'return'):
            with self.subTest(leg=leg), tempfile.TemporaryDirectory() as tmp:
                args = self.scan(Path(tmp), noisy if leg == 'outbound' else clean,
                                 noisy if leg == 'return' else clean)
                check_outbound_nodes(Path(tmp), args[1]['config'], 30, simulated=True)
                result = make_result(*args)
                review = result['group10_review']
                self.assertEqual((review['checked_bins'], review['fold_bin']), (2, 147))
                self.assertAlmostEqual(review['transition_check_mm'], 14.3)
                self.assertEqual(result['position_lut']['count'], 148)
                self.assertEqual(result['position_lut']['outbound_counts'][70], 1)
                self.assertEqual(len(result['series']['raw_mm']), 344)
                self.assertEqual(min(result['series']['position_mm']), -17.)
                self.assertEqual(make_result(*args, **recorded_review_options(result))['position_lut'],
                                 result['position_lut'])

    def test_unresolved_reversal_through_entry_retries_on_either_leg(self):
        from prod_calibration import PositionNodeError
        from prod_position_lut import check_outbound_nodes, make_result
        clean = [(k/10, k/10) for k in range(171)]
        folded = [(x, x if x < 14.2 else 28.2 - x) for x, _ in clean]
        for leg in ('outbound', 'return'):
            with self.subTest(leg=leg), tempfile.TemporaryDirectory() as tmp:
                args = self.scan(Path(tmp), folded if leg == 'outbound' else clean,
                                 folded if leg == 'return' else clean)
                with self.assertRaisesRegex(PositionNodeError, '14.1 至 14.2'):
                    check_outbound_nodes(Path(tmp), args[1]['config'], 30, simulated=True)
                with self.assertRaisesRegex(PositionNodeError, '14.1 至 14.2'):
                    make_result(*args)

    def test_only_medium_allows_a_recovering_dip_after_entry(self):
        from prod_calibration import PositionNodeError
        from prod_position_lut import make_result
        clean = [(k/10, k/10) for k in range(171)]
        returning = clean[:152] + [(15.2, 15.)] + clean[153:]
        for size in ('大电机', '中电机', '小电机'):
            with self.subTest(size=size), tempfile.TemporaryDirectory() as tmp:
                args = self.scan(Path(tmp), clean, returning, size)
                if size == '中电机':
                    self.assertEqual(make_result(*args)['group10_review']['fold_bin'], 151)
                else:
                    with self.assertRaisesRegex(PositionNodeError, '回程'):
                        make_result(*args)

    def test_late_inverse_knot_plateau_is_not_an_early_hall_error(self):
        from prod_position_lut import check_outbound_nodes, make_result
        clean = [(k/10, k/10) for k in range(171)]
        # Two adjacent Hall knots at a single ruler position. The ruler
        # medians are ordered so the inverse knot check must catch the turn.
        outbound = clean[:156] + [(15.5, 15.6)] + [(x, x+.1) for x, _ in clean[156:]]
        with tempfile.TemporaryDirectory() as tmp:
            args = self.scan(Path(tmp), outbound, clean)
            self.assertEqual(check_outbound_nodes(Path(tmp), args[1]['config'], 30, simulated=True), [])
            result = make_result(*args)
            self.assertEqual(result['group10_review']['fold_bin'], 154)
            self.assertEqual(result['position_lut']['count'], 155)
            self.assertEqual(len(result['series']['raw_mm']), 343)

    def test_out_of_table_raw_jump_cannot_trigger_a_false_entry(self):
        from prod_calibration import PositionNodeError
        from prod_position_lut import make_result
        clean = [(k/10, k/10) for k in range(171)]
        with tempfile.TemporaryDirectory() as tmp:
            args = self.scan(Path(tmp), clean, clean)
            with self.assertRaisesRegex(PositionNodeError, '未越过 14.2'):
                make_result(*args, lut_point_limit=143)
            result = make_result(*args, lut_point_limit=144)
            self.assertAlmostEqual(result['group10_review']['transition_check_mm'], 14.3)
            self.assertIsNone(result['group10_review']['fold_bin'])


class EndFoldWorkflowTests(unittest.TestCase):
    def test_short_group10_warns_without_a_retry_and_preserves_full_cos_readback(self):
        import copy
        from prod_config import DEFAULTS
        from prod_calibration import read_csv
        from prod_recipes import make_recipe
        from prod_report import Workpiece
        from prod_stage_flash import verify_stage
        from prod_workflow import SimMeasurements, TestJob, combined_result

        def inject_fold(raw, *args, **kwargs):
            path = raw/'position_lut_samples.csv'
            rows = read_csv(path)
            for row in rows:
                u = -float(row['truth_mm'])
                x = u + .001 if u > 0 else 0.
                if u > 14.9 and row['direction'] == 'outbound':
                    x = 8.0 if u < 16 else 7.9
                row['raw_mm'] = -x
            csv_rows(path, rows)
            return combined_result(raw, *args, **kwargs)

        with tempfile.TemporaryDirectory() as root:
            config = copy.deepcopy(DEFAULTS)
            recipe = make_recipe(config, 'medium', 2, 'end-fold', -16.95)
            session = Workpiece(Path(root), recipe, simulate=True)
            session.set_origin(0., 1)
            folder = session.start('hall')
            job = TestJob(SimMeasurements(config, delay=0), 'hall', recipe, folder, lambda *_: None)
            with patch('prod_workflow.combined_result', side_effect=inject_fold):
                job.run()
            self.assertEqual(job.state, 'completed', job.error)
            self.assertEqual(job.node_retests, 0)
            session.complete(job)
            result = job.result
            self.assertIn('【警告】组 10 未覆盖回程', board.caption(result))
            self.assertIn('末段由组 10 与组 13 融合', board.caption(result))
            page=session.report_path().read_text('utf-8-sig')
            self.assertIn('组 10 位置下发表',page)
            self.assertIn('组 13 · 31 点',page)
            self.assertIn('尚无板端复测',page)
            self.assertNotIn('全行程板端位置误差',page)
            self.assertNotIn('【警告】组 10 未覆盖回程',page)
            self.assertLess(min(result['hall_adc']['position_mm']), -16.5)
            lut = result['position_lut']
            zero = dict(datum=lut['datum'], zero_rad=lut['zero_rad'], from_flash=1)
            proof = verify_stage('phase_hall', session, recipe, can=None, simulated_flash={}, zero_receipt=zero)
            for key, count in (('position_lut_group10', 150), ('position_cos_group13', 31)):
                self.assertTrue(proof[key]['verified'])
                self.assertEqual(proof[key]['count'], count)


class Group6RetestTests(unittest.TestCase):
    def setUp(self):
        from prod_devices import CanLink
        import time
        self.can = CanLink(dict(can=dict(motor_id=1)))
        self.can.check = Mock()
        self.can.latest_sample = lambda: SimpleNamespace(t=time.monotonic())
        self.can.bus = Mock()
        self.can.client = Mock()
        self.job = SimpleNamespace(cancel=threading.Event(), check=Mock(), status=Mock(), log=Mock())
        self.recipe = dict(profile='small', motor_id=1)
        lut = dict(count=2, enable=1, codes=[0,1], crc32=7, datum=1, zero_rad=0.)
        self.result = dict(position_lut=lut, profile=dict(sin_offset=1900, cos_offset=2100,
                                                         sin_amplitude=300, cos_amplitude=310))
        self.can.read_position_table = Mock(return_value=dict(lut, from_flash=1))
        self.sent = []
        self.can.client._send = self.send
        self.reply_on = 4
        self.values = (1900.,2100.,300.,310.)
        read = self.can.read_hall_parameters
        self.can.read_hall_parameters = lambda **kw: read(timeout=.001, **kw)

    def send(self, arb, frame):
        self.assertEqual((arb, bytes(frame)), (0x20E, bytes((1,1,0,6,0,0,0,0))))
        self.sent.append(frame)
        if len(self.sent) == self.reply_on:
            reply = bytes((1,2,0,6,0,4,1,1)) + struct.pack('<4f', *self.values) + bytes(24)
            self.can.hall_param_broker.note(arb, reply)

    def check_live(self, stage):
        return board.verify_live(self.can, self.result, self.recipe, None, job=self.job, stage=stage)

    def test_last_retry_succeeds_and_only_reads_group6(self):
        self.assertEqual(self.check_live('复测前'), self.values)
        self.assertEqual(len(self.sent), 4)
        self.assertEqual(self.job.log.call_count, 3)
        self.can.bus.recover_canfd.assert_called_once()
        self.can.read_position_table.assert_called_once()

    def test_four_timeouts_stop_with_stage_and_no_writes(self):
        self.reply_on = None
        with self.assertRaisesRegex(TimeoutError, '复测后.*组 6.*已重试 3 次'):
            self.check_live('复测后')
        self.assertEqual(len(self.sent), 4)
        self.can.read_position_table.assert_not_called()
        self.assertIsNone(self.can.hall_param_broker)

    def test_mismatch_never_retries(self):
        self.reply_on = 1
        self.values = (1901.,2100.,300.,310.)
        with self.assertRaisesRegex(ValueError, '组 6.*不一致'):
            self.check_live('复测前')
        self.assertEqual(len(self.sent), 1)
        self.can.bus.recover_canfd.assert_not_called()

    def test_cancel_or_reconnect_stops_before_next_send(self):
        from prod_devices import DeviceError
        for action in (self.job.cancel.set, lambda: setattr(self.can, 'client', Mock())):
            self.job.cancel.clear()
            self.sent.clear()
            self.job.log.side_effect = lambda message: action()
            with self.assertRaises(DeviceError):
                self.check_live('复测前')
            self.assertEqual(len(self.sent), 1)
            self.assertIsNone(self.can.hall_param_broker)

    def test_regular_read_keeps_original_single_retry(self):
        with self.assertRaises(TimeoutError):
            self.can.read_hall_parameters()
        self.assertEqual(len(self.sent), 2)


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder=Path(temp.name)
        self.recipe=dict(profile='medium',motor_id=5,serial='M1',start_mm=0,end_mm=-17,
                         settings=dict(passive_current_limit_counts=56))
        self.result=dict(recipe=self.recipe,simulated=False,position_lut=dict(crc32=42,datum=123,zero_rad=0),
            position_cos_lut=dict(crc32=88,warnings=[]),series=dict(raw_mm=[-1],position_mm=[-1],corrected_mm=[0]))
        self.proof=dict(board.identity(self.result),serial='M1',node=5,tables_verified=True,
                        source_started='t0',power_confirmed=True,stroke=[0,-17])
        self.config=dict(can_motor_id=5,position_datum=123,position_zero_rad=0,start_mm=0,end_mm=-17,
                         pair_gap_s=.02,scale_reference_mm=0,coordinate_sign=1)
        save_json(self.folder/'config.json',dict(simulated=False,config=self.config))
        self.capture()

    def capture(self,delta=.02,omit=False,fmt=None,legacy_error=.15):
        scales=[]
        hall=[]
        leg = round(abs(self.recipe['end_mm'])*10)+1
        for i in range(2*leg):
            x=-min(i,2*leg-1-i)/10
            t=i*.01
            scales.append(dict(seq=i*2,t=t,value=x+.001,reference_mm=0,coordinate_sign=1))
            scales.append(dict(seq=i*2+1,t=t+.005,value=x-.001,reference_mm=0,coordinate_sign=1))
            frame=bytearray(64)
            frame[60:]=b'TLM3'
            frame[20:22]=b'L1'
            struct.pack_into('<f',frame,4,x+delta)
            struct.pack_into('<f',frame,16,x+1)
            if fmt:
                frame = bytearray(64)
                frame[60:] = fmt(i) if callable(fmt) else fmt
                # +4 deliberately carries a large software offset. +16 is the
                # setpoint, and +40 / +56 may legitimately be unavailable.
                struct.pack_into('<5f',frame,0,0,x+delta+5,0,0,7.)
                sin = 2048 | (0x3000 if frame[60:] == b'HLP2' else 0)
                struct.pack_into('<4fHHf',frame,32,x+1,x+legacy_error,float('nan'),
                                 x+delta if x < -14.2 else x+legacy_error,sin,2078,0)
                if frame[60:] == b'HLP2':
                    struct.pack_into('<f',frame,56,float('nan'))
            if not omit or x>=-14 or i<leg:
                hall.append(dict(t=t+.0025,seq=i,raw_hex=frame.hex()))
        csv_rows(self.folder/'raw_hall.csv',hall)
        csv_rows(self.folder/'raw_scale.csv',scales)
        save_json(self.folder/'segments.json',[
            dict(direction='outbound',start_mono_s=0,end_mono_s=leg*.01),
            dict(direction='return',start_mono_s=leg*.01,end_mono_s=2*leg*.01)])

    def use_group10_only(self, profile):
        node, end = {'large': (6, -21), 'small': (1, -14)}[profile]
        self.result.pop('position_cos_lut', None)
        self.recipe.update(profile=profile, motor_id=node, end_mm=end)
        self.config.update(can_motor_id=node, end_mm=end)
        self.proof.update(board.identity(self.result), node=node, stroke=[0,end])
        save_json(self.folder/'config.json',dict(simulated=False,config=self.config))
        self.capture()

    def analyze(self):
        return board.analyze(self.folder,self.result,self.recipe,self.proof)

    def test_hlp_three_mechanical_positions_share_the_ruler_and_omit_the_offset(self):
        from prod_report import _draw_hall_position_axes, _board_position_curves
        from matplotlib.figure import Figure
        from prod_position_lut import measured_pairs
        for fmt in (b'HLP1', b'HLP2'):
            with self.subTest(fmt=fmt):
                self.capture(fmt=fmt)
                v=self.result[board.CHECK]=self.analyze()
                self.assertEqual(v['source'],fmt.decode())
                self.assertIs(board.measurement(self.result),v)
                m=v['metrics']
                self.assertEqual(m['all']['count'],342)
                self.assertEqual(len(m),5)
                self.assertAlmostEqual(m['all']['before']['rmse_mm'],1.,places=5)
                self.assertAlmostEqual(m['all']['group10']['rmse_mm'],.15,places=5)
                self.assertAlmostEqual(m['end']['after']['rmse_mm'],.02,places=5)
                self.assertAlmostEqual(m['end']['cos_rmse_gain_mm'],.13,places=5)
                self.assertEqual(m['end']['cos_different_frames'],m['end']['count'])
                self.assertIn('末段',board.comparison_details(v))
                page=board.html(self.result,'hall',lambda *_:'')
                self.assertIn('组 13 · 31 点',page)
                for label in ('仅组 10','组 10 + 组 13 融合','+0.1300','ΔRMSE',fmt.decode(),'<table>','复测时间'):
                    self.assertNotIn(label,page)
                rows=board.error_rows(v['series'])
                self.assertEqual(len(rows),342)
                row=rows[162]
                self.assertAlmostEqual(row['仅组10误差mm'],.15,places=5)
                self.assertAlmostEqual(row['融合误差mm'],.02,places=5)
                self.assertAlmostEqual(row['板端pos_act含偏置mm']-row['组10与组13融合位置mm'],5.,places=5)
                curves=_board_position_curves(v['series'],'outbound')
                self.assertEqual(len(curves),3)
                self.assertEqual([len(line[-1]) for line in curves],[171]*3)
                axes=Figure().subplots(2,1)
                _draw_hall_position_axes(axes,self.result)
                for ax in axes:
                    self.assertEqual(len(ax.get_legend_handles_labels()[1]),3)
                with self.assertRaisesRegex(ValueError,'标识'):
                    measured_pairs(self.folder,self.config,56)
                v['series']['group10_mm'].pop()
                self.assertIsNone(board.measurement(self.result))

    def test_hlp_mixed_missing_or_inconsistent_frames_are_not_data(self):
        self.capture(fmt=lambda i:b'HLP2' if i<171 else b'HLP1')
        with self.assertRaisesRegex(ValueError,'格式不一致'):
            self.analyze()
        self.capture(fmt=b'HLP2',legacy_error=float('nan'))
        with self.assertRaisesRegex(ValueError,'有限数'):
            self.analyze()
        self.capture(fmt=b'HLP1')
        save_json(self.folder/'config.json',dict(simulated=False,config=dict(self.config,position_feedback_format='HLP2')))
        with self.assertRaisesRegex(ValueError,'格式不一致'):
            self.analyze()

    def test_hlp_does_not_claim_improvement_when_cos_is_unchanged_or_worse(self):
        self.capture(fmt=b'HLP2',delta=.15)
        v=self.result[board.CHECK]=self.analyze()
        self.assertEqual(v['metrics']['end']['cos_different_frames'],0)
        self.assertIn('未观察到组 10 与融合输出的差异',board.caption(self.result))
        self.capture(fmt=b'HLP2',delta=.4)
        v=self.result[board.CHECK]=self.analyze()
        self.assertAlmostEqual(v['metrics']['end']['cos_rmse_gain_mm'],-.25,places=5)
        self.assertIn('-0.2500',board.comparison_details(v))
        self.assertNotIn('-0.2500',board.html(self.result,'hall',lambda *_:''))

    def test_chart_shows_six_traces_with_independent_raw_toggle(self):
        from prod_app import ProductionApp
        self.capture(fmt=b'HLP2')
        self.result[board.CHECK]=self.analyze()
        chart=Mock()
        app=SimpleNamespace(views={'hall':dict(chart=chart)},_hall_result_for_display=lambda r:r,
                            _show_board=Mock(),show_raw=Mock(),draw_hall_adc=Mock(),update_hall_adc_parameters=Mock())
        for raw, count in ((True,6),(False,4)):
            app.show_raw.get.return_value=raw
            ProductionApp.draw_result(app,'hall',self.result)
            traces=chart.set_series.call_args.args[0]
            self.assertEqual(len(traces),count)
            self.assertEqual(sum('原始霍尔' in t['name'] for t in traces),2 if raw else 0)
            for direction in ('去程','回程'):
                self.assertTrue(any(t['name']==direction+'仅组 10' for t in traces))
                self.assertTrue(any(t['name']==direction+'组 10 + 13 融合' for t in traces))

    def test_tlm3_cannot_claim_a_group10_intermediate(self):
        v=self.result[board.CHECK]=self.analyze()
        self.assertNotIn('group10_mm',v['series'])
        self.assertNotIn('cos_rmse_gain_mm',v['metrics']['end'])
        self.assertIn('无法单独评价 COS',board.caption(self.result))
        self.assertNotIn('无法单独评价 COS',board.html(self.result,'hall',lambda *_:''))
        v['series']['group10_mm']=v['series']['corrected_mm']
        self.assertIsNone(board.measurement(self.result))

    def test_feedback_uses_both_legs_and_end_of_stroke(self):
        original,_,shown=board.presentation(self.result)
        self.assertFalse(shown)
        self.assertEqual(original['corrected_mm'],[-1])
        v=self.analyze()
        self.result[board.CHECK]=v
        self.assertTrue(v['effect_observed'])
        self.assertTrue(board.presentation(self.result)[2])
        all_frames=v['metrics']['all']
        self.assertEqual(all_frames['count'],342)
        self.assertAlmostEqual(all_frames['before']['rmse_mm'],1.,places=5)
        self.assertAlmostEqual(all_frames['after']['rmse_mm'],.02,places=5)
        self.assertAlmostEqual(v['metrics']['end']['after']['max_abs_mm'],.02,places=5)
        self.assertIn('0.0200',board.caption(self.result))
        self.assertNotIn('0.0200',board.html(self.result,'hall',lambda *_:''))
        self.assertEqual(len(board.error_rows(v['series'])),342)
        self.result['position_cos_lut']['crc32']+=1
        self.assertFalse(board.measurement(self.result))

    def test_missing_coverage_and_simulation_cannot_qualify(self):
        self.capture(omit=True)
        with self.assertRaisesRegex(ValueError,'回程'):
            self.analyze()
        save_json(self.folder/'config.json',dict(simulated=True,config=self.config))
        with self.assertRaises(ValueError):
            self.analyze()

    def test_retest_verifies_both_tables_before_and_after_without_writing(self):
        self._assert_retest_live_checks()

    def test_large_reads_group10_before_and_after_without_cos(self):
        self.use_group10_only('large')
        self._assert_retest_live_checks()

    def test_small_reads_group10_before_and_after_without_cos(self):
        self.use_group10_only('small')
        self._assert_retest_live_checks()

    def _assert_retest_live_checks(self):
        import shutil
        recipe=self.recipe
        medium=recipe['profile']=='medium'
        recipe['settings']['current_zero_limit_A']=.05
        recipe['motor_size']={'medium':'中电机','small':'小电机','large':'大电机'}[recipe['profile']]
        calibration=self.folder/'cal'
        raw=calibration/'原始数据'
        raw.mkdir(parents=True)
        shutil.copy2(self.folder/'config.json',raw)
        capture=calibration/'board_check'
        capture.mkdir()
        result=self.result
        table=result['position_lut']
        table.update(enable=1,count=3,codes=[0,0,-1])
        result['profile']=dict(sin_offset=1900,cos_offset=2100,sin_amplitude=300,cos_amplitude=310)
        d=Device()
        d.motor_id=recipe['motor_id']
        if medium:
            rows=[(leg,-i/10,1750+i) for leg in ('outbound','return') for i in range(171)]
            result['hall_adc']=dict(direction=[d for d,x,y in rows],position_mm=[x for d,x,y in rows],
                                    cos_raw=[y for d,x,y in rows])
            csv_rows(calibration/'霍尔两路原始ADC.csv',
                     [{'方向':d,'工件位置mm':x,'Cos原始均值counts':y} for d,x,y in rows])
            result['position_cos_lut']=cos.generate(calibration,result,recipe,False)
            d.data=cos.encode(result['position_cos_lut']['values'])
        d.channel='0'
        d.read_hall_parameters=Mock(return_value=([1900,2100,300,310],1))
        d.read_position_table=Mock(return_value=dict(table,from_flash=1))
        d.disable_and_verify=Mock()
        def measure(job):
            self.assertEqual(job.board_check['verified_hall'](), (1900,2100,300,310))
            self.assertEqual(d.read_hall_parameters.call_count, 1)
            destination=capture/'原始数据'
            destination.mkdir()
            for p in self.folder.iterdir():
                if p.is_file():
                    shutil.copy2(p,destination)
        engine=SimpleNamespace(can=d,measure=Mock(side_effect=measure),simulated=False,
                               bench=SimpleNamespace(reference_mm=0,axis_sign=1))
        job=SimpleNamespace(recipe=recipe,engine=engine,folder=capture,resume=False,check=Mock(),status=Mock(),
            cancel=threading.Event(),log=Mock(),
            board_check=dict(started='t0',calibration=result,motion_authorized=False,only=False))
        with self.assertRaisesRegex(ValueError,'实机往返'):
            board.run_validation(job)
        engine.measure.assert_not_called()
        job.board_check['motion_authorized']=True
        v=board.run_validation(job)
        self.assertEqual(v['validation_mode'],'automatic')
        self.assertTrue(v['motion_authorized'])
        self.assertNotIn('power_confirmed',v)
        d.disable_and_verify.assert_called_once_with(limit_A=.05)
        self.assertEqual(d.read_position_table.call_count,2)
        self.assertEqual(d.read_hall_parameters.call_count,2)
        self.assertNotIn('verified_hall', job.board_check)
        self.assertTrue(all(call.kwargs['retries']==3 for call in d.read_hall_parameters.call_args_list))
        self.assertEqual([op for op,*_ in d.operations],[19,20,20,20]*2 if medium else [])
        self.assertTrue((capture/'实测结果.json').is_file())
        result[board.CHECK]=v
        self.assertTrue(board.measurement(result))
        engine.bench.axis_sign=-1
        with self.assertRaisesRegex(ValueError,'磁栅基准'):
            board.run_validation(job)
        engine.bench.axis_sign=1
        if medium:
            d.data=b''
        else:
            d.read_position_table.return_value['crc32']+=1
        with self.assertRaisesRegex(ValueError,'组 13' if medium else '组 10'):
            board.run_validation(job)
        self.assertEqual(engine.measure.call_count,1)

    def _retest_flow(self):
        """Use the real sequence, table checkpoint and completion path without starting a worker."""
        from prod_board_ui import BoardPositionPanel
        from prod_sequence import SequenceController
        from prod_sequence_ui import SequencePanel
        from functools import partial
        self.result['hall_fitted']=True
        rec=dict(result=self.result,started='t0',state='completed',folder='cal')
        (self.folder/'cal').mkdir(exist_ok=True)
        session=SimpleNamespace(folder=self.folder, data={'measurements':{'hall':rec}},
            simulate=False,recipe_for=lambda task:self.recipe,save=Mock(),write_html=Mock())
        proof=dict(verified=True,simulated=False,node=self.recipe['motor_id'],serial='M1',datum=123,source_started='t0',reused=False)
        receipt=dict(stage='phase_hall',verified=True,position_lut_group10=dict(proof,crc32=42))
        if self.recipe['profile']=='medium':
            receipt[cos.KEY]=dict(proof,crc32=88,group10_crc32=42)
        h=SimpleNamespace(sequence=SequenceController(), session=session, simulate=False,
            recipe=lambda:self.recipe, sequence_recipe=self.recipe, sequence_channel=None, sequence_due=0.,
            busy=False, closing=False, destroyed=False, fault_latched=False, zero_ready=True,
            sequence_generation=1, sequence_flash_notice_open=False,sequence_elec_flash_error='',
            sequence_elec_flash=('scope',receipt),sequence_elec_flash_started=False,
            sequence_power=Mock(), workpiece_ready=Mock(), sequence_firmware_note=Mock(),
            _auto_zero_preparing=lambda:False, _profile_key=lambda:self.recipe['profile'],_sequence_render=Mock(),
            _sequence_tick=Mock(), after=Mock(), _sequence_check=Mock(),_sequence_wait=Mock(),
            _sequence_stage_flash_scope=lambda task:'scope',_sequence_prior_ready=lambda task:(True,''),
            _sequence_firmware_ready=Mock(return_value=(True,'')), _sequence_firmware_permit_valid=Mock(return_value=True),
            _sequence_invalidate_firmware_check=Mock(),_sequence_launch=Mock(),
            motor_connected=Mock(return_value=True),bench_connected=Mock(return_value=True),
            bench=SimpleNamespace(service=SimpleNamespace(stop_unconfirmed=False)),engine=Mock(),
            can=Mock(),zero_flash_receipt=None,_set_flash_verify=Mock(),_sync_workpiece_flash=Mock(),
            _remember_cos=Mock(),_background=lambda action,done:done(action(),None),
            _measurement_emitter=Mock(),show_page=Mock(),position_tabs=Mock(),position_page=Mock(),
            board_caption=Mock(),position_details=Mock(),sequence_status=Mock(),_sequence_save_state=Mock(),
            views={'hall':dict(chart=Mock(),progress={},result=Mock(),status=Mock())},
            result_text=Mock(),draw_result=Mock(),log=Mock(),notify=Mock())
        h.sequence.continue_at('phase_hall',completed=['hall'])
        h.sequence_power.get.return_value=h.workpiece_ready.get.return_value=True
        h.lock=lambda busy:setattr(h,'busy',busy)
        h._sequence_fail=Mock(side_effect=lambda msg,**kw:setattr(h.sequence,'phase','error'))
        h._sequence_stage_params_ready=partial(SequencePanel._sequence_stage_params_ready,h)
        h._sequence_prepare_stage_flash=partial(SequencePanel._sequence_prepare_stage_flash,h)
        h._board_record=partial(BoardPositionPanel._board_record,h)
        h._position_checkpoint=partial(BoardPositionPanel._position_checkpoint,h)
        return h,receipt

    def test_large_readback_retests_once_then_enters_experiment_two_without_prompt(self):
        self.use_group10_only('large')
        self._assert_automatic_retest()

    def test_small_readback_retests_once_then_enters_experiment_two_without_prompt(self):
        self.use_group10_only('small')
        self._assert_automatic_retest()

    def test_dual_readback_retests_once_then_enters_experiment_two_without_prompt(self):
        self._assert_automatic_retest()

    def _assert_automatic_retest(self):
        from prod_board_ui import BoardPositionPanel
        from prod_sequence_ui import SequencePanel
        h,receipt=self._retest_flow()
        h.sequence_elec_flash=None
        with patch('prod_sequence_ui.verify_stage',return_value=receipt), patch('prod_sequence_ui.save_stage_receipt'), \
             patch('prod_board_ui.messagebox.askokcancel') as prompt, patch('prod_workflow.TestJob') as worker, \
             patch('prod_report.plot_result'), patch('prod_sequence_ui.messagebox.askyesno') as consent:
            SequencePanel._sequence_tick(h)
            h._sequence_invalidate_firmware_check.assert_called_once()
            self.assertEqual('cos' in [call.args[0] for call in h._set_flash_verify.call_args_list],
                             self.recipe['profile']=='medium')
            worker.assert_not_called()
            h._sequence_firmware_permit_valid.return_value=False
            SequencePanel._sequence_tick(h)
            worker.assert_not_called()
            h._sequence_firmware_permit_valid.return_value=True
            SequencePanel._sequence_tick(h)
            SequencePanel._sequence_tick(h)
            h._sequence_fail.assert_not_called()
            worker.assert_called_once()
            job=worker.return_value
            job.start.assert_called_once()
            self.assertEqual(worker.call_args.args[2]['end_mm'], self.config['end_mm'])
            self.assertTrue(worker.call_args.kwargs['fixed_hall_speed'])
            self.assertTrue(job.board_check['motion_authorized'])
            self.assertFalse(job.board_check['only'])
            self.assertNotIn('power_confirmed',receipt)
            h._sequence_launch.assert_not_called()
            self.assertNotIn('board_checked',receipt)
            job.folder=worker.call_args.args[3]
            job.cancel.is_set.return_value=False
            job.stop_errors=[]
            job.state='completed'
            job.result=self.analyze()
            job.result.pop('power_confirmed')
            job.result.update(motion_authorized=True,validation_mode='automatic')
            BoardPositionPanel._finish_board_pass(h,job)
            h._sequence_fail.assert_not_called()
            self.assertTrue(receipt['board_checked'])
            SequencePanel._sequence_tick(h)
            h._sequence_launch.assert_called_once_with('phase_hall')
            worker.assert_called_once()
            prompt.assert_not_called()
            consent.assert_not_called()
            self.assertTrue((self.folder/'cal'/'位置误差.csv').is_file())
            self.assertIn(board.CHECK,json.loads((self.folder/'cal'/'结果.json').read_text('utf-8-sig')))

    def test_automatic_retest_blocks_missing_mismatched_and_unsafe_readback(self):
        from prod_sequence_ui import SequencePanel
        with patch('prod_workflow.TestJob') as worker:
            for invalid in ('position_lut_group10',cos.KEY,'pair','stale','power','fault','zero','connection'):
                with self.subTest(invalid=invalid):
                    h,r=self._retest_flow()
                    if invalid in ('position_lut_group10',cos.KEY): r[invalid]['verified']=False
                    elif invalid=='pair': r[cos.KEY]['group10_crc32']=100
                    elif invalid=='stale': r[cos.KEY]['source_started']='previous'
                    elif invalid=='power': h.sequence_power.get.return_value=False
                    elif invalid=='fault': h.fault_latched=True
                    elif invalid=='zero': h.zero_ready=False
                    elif invalid=='connection': h.motor_connected.return_value=False
                    SequencePanel._sequence_tick(h)
                    self.assertTrue(h._sequence_fail.called or h._sequence_wait.called)
                    h._sequence_launch.assert_not_called()
                    worker.assert_not_called()

    def test_interrupted_or_ineffective_retest_never_advances(self):
        for profile in ('medium','large','small'):
            with self.subTest(profile=profile):
                if profile != 'medium':
                    self.use_group10_only(profile)
                self._assert_retest_stops()

    def _assert_retest_stops(self):
        from prod_board_ui import BoardPositionPanel
        from prod_sequence_ui import SequencePanel
        for interrupted in (True,False):
            with self.subTest(interrupted=interrupted), patch('prod_workflow.TestJob') as worker, \
                 patch('prod_report.plot_result'),patch('prod_board_position.write_errors'):
                h,r=self._retest_flow()
                r['position_lut_group10']['reused']=True
                if cos.KEY in r:
                    r[cos.KEY]['reused']=True
                SequencePanel._sequence_tick(h)
                job=worker.return_value
                job.start.assert_called_once()
                job.folder=worker.call_args.args[3]
                job.stop_errors=[]
                job.state='completed'
                job.cancel.is_set.return_value=interrupted
                job.error='已停止'
                job.result=dict(self.analyze(),effect_observed=False)
                BoardPositionPanel._finish_board_pass(h,job)
                h._sequence_fail.assert_called_once()
                self.assertNotIn('board_checked',r)
                SequencePanel._sequence_tick(h)
                h._sequence_launch.assert_not_called()

    def test_no_real_measurement_in_simulation_or_extra_group10_only_pass_before_experiment_three(self):
        for profile in ('medium','small','large'):
            if profile != 'medium':
                self.use_group10_only(profile)
            h,_=self._retest_flow()
            if profile != 'medium':
                self.assertFalse(h._position_checkpoint('elec_alignment'))
            h.simulate=True
            self.assertFalse(h._position_checkpoint('phase_hall'))

    def test_group10_only_never_moves_without_matching_proof_and_permit(self):
        from prod_sequence_ui import SequencePanel
        for profile in ('large','small'):
            self.use_group10_only(profile)
            for invalid in ('missing','crc32','stale','node','simulated','permit','zero','fault','connection','obsolete'):
                with self.subTest(profile=profile,invalid=invalid), patch('prod_workflow.TestJob') as worker:
                    h,r=self._retest_flow()
                    proof=r['position_lut_group10']
                    if invalid=='missing': del r['position_lut_group10']
                    elif invalid=='crc32': proof['crc32']+=1
                    elif invalid=='stale': proof['source_started']='other'
                    elif invalid=='node': proof['node']=5
                    elif invalid=='simulated': proof['simulated']=True
                    elif invalid=='permit': h.sequence_power.get.return_value=False
                    elif invalid=='zero': h.zero_ready=False
                    elif invalid=='fault': h.fault_latched=True
                    elif invalid=='connection': h.motor_connected.return_value=False
                    elif invalid=='obsolete': r['board_checked']=True
                    SequencePanel._sequence_tick(h)
                    self.assertTrue(h._sequence_fail.called or h._sequence_wait.called)
                    worker.assert_not_called()
                    h._sequence_launch.assert_not_called()

    def test_position_rows_are_identical_before_after_and_without_retest_for_all_sizes(self):
        from prod_position_lut import ensure_lut_table
        for profile in ('medium','large','small'):
            with self.subTest(profile=profile):
                if profile!='medium':
                    self.use_group10_only(profile)
                self.result.pop(board.CHECK,None)
                self.result['position_lut']=ensure_lut_table(dict(enable=1,zero_rad=0.,codes=[0]*165))
                self.result['position_lut']['datum']=123
                self.proof.update(board.identity(self.result))
                def rows():
                    return board.html(self.result,'hall',lambda p,n:f'<a>{n}</a>')
                initial=rows()
                self.assertEqual(initial.count('<p>'),2 if profile=='medium' else 1)
                for label in ('165 点','0.0 至 -16.4 mm','步距 0.1 mm','CRC32','下发预览','码值明细'):
                    self.assertIn(label,initial)
                for label in ('组 13 · 31 点','下发表</a>','插值曲线','板端回读'):
                    self.assertEqual(label in initial,profile=='medium')
                for excluded in ('<table','<h3','尚未验证','复测记录','RMSE','位置误差表','已覆盖','已线性外推'):
                    self.assertNotIn(excluded,initial)
                self.result[board.CHECK]=dict(self.analyze(),capture='check')
                self.assertIsNotNone(board.measurement(self.result))
                self.assertEqual(rows(),initial)
                self.result.pop(board.CHECK)
                self.result['board_check_error']='复测中断'
                self.assertIn('复测中断',board.caption(self.result))
                self.assertEqual(rows(),initial)
                self.result.pop('board_check_error')

    def test_group10_only_same_frame_comparison_in_both_charts_and_report(self):
        from prod_app import ProductionApp
        from prod_report import _draw_hall_position_axes
        from matplotlib.figure import Figure
        for profile in ('large','small'):
            with self.subTest(profile=profile):
                self.use_group10_only(profile)
                self.result.pop(board.CHECK, None)
                self.assertFalse(board.presentation(self.result)[2])
                v=self.result[board.CHECK]=self.analyze()
                self.assertEqual(v['source'],board.LEGACY)
                self.assertEqual(set(v['metrics']),{'all','outbound','return'})
                self.assertNotIn('group10_mm',v['series'])
                self.assertIn('1.0000 → 0.0200',board.caption(self.result))
                self.assertEqual(board.comparison_details(v).count('1.0000 → 0.0200'),2)
                html=board.html(self.result,'hall',lambda *_:'')
                for label in ('补偿前 RMSE','补偿后 RMSE','补偿前最大绝对误差','补偿后最大绝对误差'):
                    self.assertNotIn(label,html)
                self.assertNotIn('组 13',html)
                axes=Figure().subplots(2,1)
                _draw_hall_position_axes(axes,self.result)
                for ax in axes:
                    curves=[l for l in ax.lines if '补偿' in l.get_label()]
                    self.assertEqual(len(curves),2)
                    self.assertAlmostEqual(curves[0].get_ydata()[0],1.,places=5)
                    self.assertAlmostEqual(curves[1].get_ydata()[0],.02,places=5)
                    self.assertIn('1.0000 → 0.0200',ax.get_title())
                chart=Mock()
                app=SimpleNamespace(views={'hall':dict(chart=chart)},_hall_result_for_display=lambda r:r,
                    _show_board=Mock(),show_raw=Mock(),draw_hall_adc=Mock(),update_hall_adc_parameters=Mock())
                app.show_raw.get.return_value=True
                ProductionApp.draw_result(app,'hall',self.result)
                traces=chart.set_series.call_args.args[0]
                self.assertEqual(len(traces),4)
                for d in ('去程','回程'):
                    for name,error in (('补偿前',1.),('补偿后',.02)):
                        trace,=[t for t in traces if t['name'].startswith(d+name)]
                        self.assertAlmostEqual(trace['points'][0][1],error,places=5)
                self.capture(delta=1.)
                self.assertFalse(self.analyze()['effect_observed'])

    def test_unchanged_feedback_is_reported(self):
        self.capture(delta=1.)
        self.result[board.CHECK]=self.analyze()
        self.assertIn('未观察到',board.caption(self.result))
        self.assertAlmostEqual(board.measurement(self.result)['metrics']['all']['after']['rmse_mm'],1.,places=5)


class ComparisonStreamTests(unittest.TestCase):
    def setUp(self):
        from prod_devices import CanLink
        from bench_telemetry import decode_telemetry
        self.link = link = CanLink({'can': {'motor_id': 5}})
        link.bus=object()
        link.thread=SimpleNamespace(is_alive=lambda: True)
        link.stop_event=threading.Event()
        self.job=SimpleNamespace(board_check={'motion_authorized':True},resume=None,
                                 recipe={'profile':'medium','motor_id':5},check=Mock(),log=Mock())
        self.now=1000.
        self.actual=b'HLP2'
        self.sent=[]
        def feed(fmt):
            frame=bytearray(64)
            frame[60:]=fmt
            if fmt==b'TLM3':
                frame[20:22]=b'L1'
            else:
                struct.pack_into('<HH',frame,48,0x4ABC if fmt==b'HLP2' else 0xABC,2197)
            link.latest=SimpleNamespace(t=self.now,packet=decode_telemetry(frame))
        self.feed=feed
        feed(b'TLM3')
        def send(arb,b):
            self.sent.append((arb,b))
            feed(self.actual if b[1] else b'TLM3')
        link.client=SimpleNamespace(_send=send)
        def advance(dt):
            self.now += dt
            link.latest.t=self.now
        clock=patch('prod_devices.time',monotonic=lambda:self.now,sleep=advance)
        clock.start()
        self.addCleanup(clock.stop)

    def test_negotiates_and_releases_both_hlp_formats_only_on_medium_retest(self):
        from prod_devices import DeviceError
        for fmt in (b'HLP2',b'HLP1'):
            self.actual=fmt
            self.sent.clear()
            with self.link.position_comparison(self.job,30) as (name,check):
                self.assertEqual(name,fmt.decode())
                self.assertEqual(check().packet['hall_sin_raw'],0xABC)
                self.assertEqual(check().packet['hall_cos_raw'],2197)
                with self.assertRaises(DeviceError):
                    self.link.check_passive_hall(30)
                self.now += .5
                check()
            self.assertEqual(self.sent,[(0x228,bytes([5,1,2,0,0,0,0,0]))]*2+[(0x228,bytes([5])+bytes(7))])
            self.assertEqual(self.link.latest.packet['telemetry_format'],'TLM3')
        for profile in ('small','large'):
            self.job.recipe['profile']=profile
            self.sent.clear()
            with self.assertRaises(DeviceError), self.link.position_comparison(self.job,30):
                self.fail('不应切换遥测')
            self.assertFalse(self.sent)

    def test_rx_only_records_requested_hlp_with_one_mechanical_sample(self):
        from bench_hall_position import SourceHallPosition, source_profile
        link=self.link
        packet=bytearray(64)
        struct.pack_into('<4fHHff',packet,32,-14.6,-14.2,float('nan'),-14.2,
                         0x3800,2600,.25,float('nan'))
        packet[60:]=b'HLP2'
        def receive():
            stop=threading.Event()
            def take(_):
                if getattr(take,'once',False):
                    stop.set()
                take.once=True
                return [] if stop.is_set() else [(0x305,False,bytes(packet))]
            link.bus=SimpleNamespace(take_rx_batch=take)
            if authorized:
                link._hlp_bus=link.bus
            link._rx_loop(link.bus,stop,5)
        authorized=False
        receive()
        self.assertFalse(link.passive_hall_history())
        authorized=True
        receive()
        hall=link.passive_hall_history()[-1]
        self.assertEqual((hall.sin_raw,hall.cos_raw,hall.hall_zero_angle_rad),(2048,2600,.25))
        self.assertAlmostEqual(link.latest.packet['hall_group10_mm'],-14.2,places=5)
        self.assertIn('source_hall_position_mm',
                      SourceHallPosition(source_profile(5,False),verify_board_angle=False).update(hall))

    def test_no_fresh_frame_cannot_produce_a_result(self):
        from prod_devices import DeviceError
        self.link.client._send=lambda *args:self.sent.append(args)
        with patch('prod_devices.time.sleep',side_effect=lambda dt:setattr(self,'now',self.now+dt)):
            self.link.latest.t-=.02
            with self.assertRaisesRegex(DeviceError,'新鲜'), self.link.position_comparison(self.job,30):
                self.fail('不能使用切换前的旧帧')
        self.assertIsNone(self.link._hlp_bus)
        self.assertEqual([b[1] for _,b in self.sent],[1,0])

    def test_request_is_bounded_and_never_enables_power(self):
        from prod_protocol import MotorCtrlClient
        driver=Mock()
        client=MotorCtrlClient(driver,5)
        message=bytes((5,1,2,0,0,0,0,0))
        client._send(0x228,message)
        driver.send_fd.assert_called_once_with(0x228,message,timeout_ms=40)
        driver.send.assert_not_called()

    def test_legacy_fallback_stops_request_and_keeps_current_protection(self):
        from prod_devices import DeviceError
        self.actual=b'TLM3'
        with self.link.position_comparison(self.job,30) as (name,check):
            self.assertEqual(name,'TLM3')
            self.link.latest.packet['ia_counts']=31
            with self.assertRaisesRegex(DeviceError,'ia_counts'):
                check()
        self.assertEqual([b[1] for _,b in self.sent],[1,0])
        self.assertIn('无法单独评价 COS',self.job.log.call_args.args[0])

    def test_changed_connection_cannot_receive_a_stop_for_a_previous_bus(self):
        from prod_devices import DeviceError
        replacement=Mock()
        with self.assertRaisesRegex(DeviceError,'连接'), self.link.position_comparison(self.job,30) as (_,check):
            self.link.client=replacement
            check()
        replacement._send.assert_not_called()
        self.assertIsNone(self.link._hlp_bus)

    def test_stop_on_format_change_overcurrent_and_exception(self):
        from prod_devices import DeviceError
        for case in ('format','overcurrent','stop'):
            self.sent.clear()
            with self.assertRaises((DeviceError,InterruptedError)), self.link.position_comparison(self.job,30) as (_,check):
                if case=='format':
                    self.feed(b'TLM3')
                elif case=='overcurrent':
                    self.link.latest.packet['ib_counts']=33
                else:
                    raise InterruptedError('停止')
                check()
            self.assertEqual([b[1] for _,b in self.sent],[1,0])


if __name__=='__main__':
    unittest.main()
