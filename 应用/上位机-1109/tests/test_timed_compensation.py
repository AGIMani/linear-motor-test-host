"""Guard measured values, time axes, missing data and quantitative replay acceptance."""
import csv
import json
import math
import shutil
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from prod_timed_compensation import build_timed_compensation, _ScaleLeg

CONFIG = dict(pair_gap_s=.08, scale_reference_mm=9000., coordinate_sign=1)


def table(path, rows):
    with path.open('w',encoding='utf-8-sig',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def make_trip(folder, *, hall_lag=.12, force_lag=.12):
    force, hall, scales, segments = [], [], [], []
    for leg, start, xstart, v in [('outbound',2.,0.,-1.), ('return',12.,-7.,1.)]:
        segments.append(dict(direction=leg,start_mono_s=start,continuous_end_mono_s=start+7.))
        for step in range(351):
            t=step*.02
            scales.append(dict(t=start+t, value=xstart+v*t, seq=len(scales)+1,
                               reference_mm=9000.,coordinate_sign=1,accepted='True'))
        grid=range(1,23) if leg=='outbound' else reversed(range(1,23))
        for j in grid:
            x=-j*.3
            t=start+(x-xstart)/v
            i=len(force)+1
            fx=x-v*force_lag
            hx=x-v*hall_lag
            force.append(dict(direction=leg,target_stroke_mm=x,position_mm=x,
                              point_index=i,step_mm=.3,force_mono_s=t,valid_pair=True,
                              acquisition_mode='continuous_position_trigger',force_samples=1,
                              force_N=3*math.sin(1.5*fx)+math.sin(.6*fx)+2*v))
            hall.append(dict(direction=leg,target_mm=x,magnetic_relative_mm=x,point_index=i,t=t,
                             sin_raw=round(2050+400*math.sin(hx)),cos_raw=round(2050+400*math.cos(hx))))
    table(folder/'force_points.csv',force)
    table(folder/'point_hall_samples.csv',hall)
    table(folder/'raw_scale.csv',scales)
    (folder/'config.json').write_text(json.dumps(dict(config=CONFIG)),encoding='utf-8')
    (folder/'segments.json').write_text(json.dumps(segments),encoding='utf-8')


def replay(folder, delay):
    estimate=dict(status='applied',delay_s=delay,reason='测试时标')
    with patch('prod_timed_compensation.estimate_common_delay',return_value=estimate):
        return build_timed_compensation(folder)


class TimedReplayTests(unittest.TestCase):
    def test_replays_native_signs_and_adc_counts_while_preserving_force_decomposition(self):
        with TemporaryDirectory() as tmp:
            folder=Path(tmp)
            make_trip(folder)
            s=replay(folder,.12)
            self.assertEqual(s['status'],'applied',s['reason'])
            for p,h in zip(s['raw_hall'],s['hall']):
                self.assertEqual((p['sin'],p['cos']),(h['sin'],h['cos']))
                self.assertAlmostEqual(h['x']-p['x'],.12 if p['direction']=='outbound' else -.12)
            for p in s['pairs']:
                if p['valid']:
                    self.assertAlmostEqual(p['forward'],p['cogging']+p['friction'])
                    self.assertAlmostEqual(p['backward'],p['cogging']-p['friction'])
            self.assertGreater(s['metrics']['force_correlation_after'],s['metrics']['force_correlation_before'])
            self.assertLess(s['metrics']['hall_rms_after'],s['metrics']['hall_rms_before'])
            self.assertGreater(s['metrics']['hall_cos_rms_before'],s['metrics']['hall_cos_rms_after'])
            json.dumps(s, allow_nan=False)

    def test_legacy_missing_corrupt_sources_are_reportable(self):
        with TemporaryDirectory() as tmp:
            folder=Path(tmp)
            self.assertEqual(build_timed_compensation(folder)['status'],'unreliable')
            make_trip(folder)
            (folder/'raw_scale.csv').unlink()
            s=replay(folder,.12)
            self.assertEqual(s['status'],'unreliable')
            self.assertEqual(s['delay_s'],None)
            self.assertEqual(s['pairs'],s['raw_pairs'])
            self.assertEqual(s['hall'],s['raw_hall'])
            self.assertGreater(s['coverage']['raw_hall'],0)
            make_trip(folder)
            (folder/'segments.json').write_text('[',encoding='utf-8')
            self.assertEqual(replay(folder,.12)['status'],'unreliable')

    def test_resume_timelines_are_kept_separate_when_the_host_clock_restarts(self):
        with TemporaryDirectory() as tmp:
            folder=Path(tmp)
            make_trip(folder)
            old=folder/'previous_capture'/'segment_1'
            old.mkdir(parents=True)
            for file in ('raw_scale.csv','config.json','segments.json'):
                shutil.copy2(folder/file,old/file)
            (folder/'config.json').write_text(json.dumps(dict(config=CONFIG,capture_segment=1)))
            for file in ('force_points.csv','point_hall_samples.csv'):
                path=folder/file
                with path.open(encoding='utf-8-sig') as f:
                    rows=list(csv.DictReader(f))
                for r in rows:
                    r['capture_segment']=int(int(r['point_index'])>=12)
                table(path,rows)
            s=replay(folder,.12)
            self.assertEqual(s['status'],'applied',s['reason'])
            first_resumed=next(q for q in s['hall'] if q['point_index']==12)
            self.assertFalse(first_resumed['joined'])
            # A valid current timeline must never cover the same clock values
            # from a missing historical attempt.
            (old/'raw_scale.csv').unlink()
            rejected=replay(folder,.12)
            self.assertEqual(rejected['status'],'unreliable')
            self.assertEqual(rejected['hall'],rejected['raw_hall'])

    def test_actual_worsening_rejects_the_candidate_even_if_estimation_passes(self):
        for force_lag,hall_lag,reason in [(0.,.12,'力相关'),(.12,0.,'往返差 RMS')]:
            with self.subTest(reason=reason), TemporaryDirectory() as tmp:
                folder=Path(tmp)
                make_trip(folder,force_lag=force_lag,hall_lag=hall_lag)
                s=replay(folder,.12)
                self.assertEqual(s['status'],'unreliable')
                self.assertIn(reason,s['reason'])
                self.assertEqual(s['hall'],s['raw_hall'])
                self.assertEqual(s['pairs'],s['raw_pairs'])

    def test_native_scale_gaps_and_leg_boundaries_are_never_bridged(self):
        rows=[dict(t=k*.02,value=k*.02,seq=k,reference_mm=9000,coordinate_sign=1,
                   accepted='True' if k!=6 else 'False') for k in range(20)]
        leg=_ScaleLeg(rows,.04,.28,CONFIG)
        self.assertIsNone(leg.replay(.16,.16,.08))  # rejected native scale read
        self.assertIsNone(leg.replay(.08,.08,.06))  # previous movement
        self.assertIsNone(leg.replay(.26,.26,-.08)) # next movement
        self.assertIsNone(leg.replay(.23,.33,.01))  # native identity mismatch
        self.assertAlmostEqual(leg.replay(.23,.23,-.01),.24)


if __name__=='__main__':
    unittest.main()

