"""Offline board coverage checks with synchronized synthetic TLM3 and HLP frames."""
from pathlib import Path
import json
import sys
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
import prod_board_position as board
import prod_phase_resume as resume
from prod_position_lut import measured_pairs
import test_position_1218 as samples


def put(path, value):
    path.write_text(json.dumps(value), encoding='utf8')


class BoardArrivalTests(unittest.TestCase):
    def capture(self, profile='large', fmt=None, short=.2):
        case = samples.FeedbackTests()
        case.setUp()
        self.addCleanup(case.doCleanups)
        if profile == 'medium':
            case.capture(fmt=fmt)
        else:
            case.use_group10_only(profile)
        case.config.update(allow_arrival_correction=True, arrival_mm=.05)
        put(case.folder/'config.json', dict(config=case.config, simulated=False))
        put(case.folder/'result.json', dict(state='completed', error=''))
        path = case.folder/'segments.json'
        segments = json.loads(path.read_text('utf-8-sig'))
        for i, seg in enumerate(segments):
            target = 0 if i else case.config['end_mm']
            start = target - short if i else target + short
            seg.update(target_mm=target, final_position_mm=target,
                       continuous_end_mono_s=seg['end_mono_s'] - short/10 - .001,
                       arrival_corrections=[dict(index=1, start_mm=start, target_mm=target,
                                                 requested_delta_mm=target-start, end_mm=target, remaining_mm=0.)])
        put(path, segments)
        return case, segments

    def test_both_legs_all_profiles_and_same_frame_channels(self):
        for size, fmt in (('large', None), ('small', None), ('medium', b'HLP1'), ('medium', b'HLP2')):
            with self.subTest(size=size, fmt=fmt):
                case, _ = self.capture(size, fmt)
                actual = case.analyze()
                series, metrics = actual['series'], actual['metrics']
                count = int(abs(case.config['end_mm'])*10)+1
                for leg in ('outbound', 'return'):
                    self.assertEqual(actual['arrival_coverage'][leg]['frames'], 2)
                    self.assertEqual(metrics[leg]['count'], count)
                    self.assertAlmostEqual(metrics[leg]['observed_mm'][0], case.config['end_mm'])
                    self.assertAlmostEqual(metrics[leg]['observed_mm'][1], 0.)
                self.assertEqual(series['hall_seq'], list(range(2*count)))
                if fmt:
                    self.assertEqual(actual['source'], fmt.decode())
                    for key in ('pos_act_mm', 'group10_mm', 'corrected_mm'):
                        self.assertEqual(len(series[key]), 2*count)
                    self.assertAlmostEqual(series['group10_mm'][count-1], -16.85, places=5)
                    self.assertAlmostEqual(series['corrected_mm'][count-1], -16.98, places=5)
                else:
                    # Group 10 fitting continues to use only the continuous segment.
                    self.assertEqual(len(measured_pairs(case.folder, case.config, 56)), 2*(count-2))
                record = dict(started='t0', result=dict(case.result, board_validation=actual))
                self.assertTrue(resume.passed_validation(record, case.recipe))

    def test_already_covered_and_no_stationary_extra_weight(self):
        case, segments = self.capture(short=.1)
        a = case.analyze()
        self.assertEqual(a['arrival_coverage'], {})
        self.assertEqual(a['metrics']['outbound']['count'], 210)
        case, segments = self.capture()
        # One of the two correction frames is still at the pre-correction position.
        path = case.folder/'raw_scale.csv'
        import csv
        with path.open(encoding='utf-8-sig',newline='') as f:
            rows = list(csv.DictReader(f))
        for i in (418, 419):
            rows[i]['value'] = rows[i-2]['value']
        samples.csv_rows(path, rows)
        a = case.analyze()
        self.assertEqual(a['arrival_coverage']['outbound']['frames'], 1)
        self.assertFalse(a['series']['joined'][209])

    def test_no_fabricated_endpoint_or_wrong_leg(self):
        for issue in ('no_segments', 'wrong_target', 'reversal', 'overlap', 'no_samples', 'no_final', 'not_arrived'):
            with self.subTest(issue=issue):
                case, segments = self.capture()
                s = segments[0]
                if issue == 'no_segments':
                    s['arrival_corrections'] = []
                elif issue == 'wrong_target':
                    s['target_mm'] = 0
                elif issue == 'reversal':
                    s['arrival_corrections'][0]['requested_delta_mm'] *= -1
                elif issue == 'overlap':
                    s['end_mono_s'] += .1
                elif issue == 'no_samples':
                    s['end_mono_s'] = s['continuous_end_mono_s'] + .0002
                elif issue == 'no_final':
                    del s['final_position_mm']
                else:
                    s['final_position_mm'] = s['arrival_corrections'][0]['end_mm'] = -20.85
                put(case.folder/'segments.json',segments)
                with self.assertRaisesRegex(ValueError, '去程复测未覆盖端点.*0.2000 mm'):
                    case.analyze()

    def test_failed_capture_cannot_be_promoted(self):
        case, _ = self.capture()
        put(case.folder/'result.json', dict(state='failed', error='Modbus timeout: 0/4 bytes'))
        with self.assertRaisesRegex(ValueError, 'Modbus timeout'):
            case.analyze()

    def test_midstroke_gap_and_rejected_tail_still_fail(self):
        import csv
        for issue in ('gap', 'rejected', 'wrong_zero'):
            with self.subTest(issue=issue):
                case, _ = self.capture()
                path = case.folder/'raw_scale.csv'
                with path.open(encoding='utf-8-sig',newline='') as f:
                    rows = list(csv.DictReader(f))
                if issue == 'gap':
                    del rows[40:56]
                    reason = '去程复测数据中断'
                elif issue == 'wrong_zero':
                    rows[420]['reference_mm'] = '1'
                    reason = '磁栅真值缺失或工件坐标改变'
                else:
                    for row in rows:
                        row['accepted'] = str(int(row['seq']) not in range(418, 422))
                    reason = '去程复测未覆盖端点'
                samples.csv_rows(path, rows)
                with self.assertRaisesRegex(ValueError, reason):
                    case.analyze()

    def test_endpoint_and_gap_limits_unchanged(self):
        board._check_coverage('return', [-1., -.5, -.1], [0., -1.])
        with self.assertRaisesRegex(ValueError, '回程复测未覆盖端点'):
            board._check_coverage('return', [-1., -.5, -.1001], [0., -1.])
        with self.assertRaisesRegex(ValueError, '数据中断'):
            board._check_coverage('outbound', [-1., -.499, 0.], [0., -1.])


if __name__ == '__main__':
    unittest.main()
