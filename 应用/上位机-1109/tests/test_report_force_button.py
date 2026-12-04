"""Check the portable force report data, plots and downloads."""
import copy
import csv
from html import unescape
import io
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_force_alignment import report_alignment_input
from prod_report import Workpiece, CATEGORY, speed_comparison
from test_force_alignment import rows
from test_standalone_report import png


class ReportAlignmentTests(unittest.TestCase):
    def test_static_and_html_force_traces_join_adjacent_historical_pairs_and_stop_at_gaps(self):
        from prod_report import _report_force_pairs, plot_result
        pairs = [dict(target_stroke_mm=.3 * i, status='已配对', cogging_force_N=i, friction_force_N=1.,
                      forward_force_N=i+1., return_force_N=i-1.) for i in range(63)]
        for i in (0, 62):
            pairs[i]['status'] = '超出共同范围'
        for missing, expected_lengths in ((False, [61]), (True, [29, 31])):
            if missing:
                pairs[30]['status'] = '数据无效'
            html = _report_force_pairs({'pairs': pairs})
            model = plot_result(None, 'force', {'pairs': pairs}, model_only=True)
            trace = next(t for t in model['panels'][1]['traces'] if t['label'] == '齿槽力')
            expected = [[p['x'], p['cogging'], p['joined']] for p in html if p['valid']]
            self.assertEqual(trace['points'], expected)
            lengths = []
            for _x, _force, joined in expected:
                if not joined:
                    lengths.append(0)
                lengths[-1] += 1
            self.assertEqual(lengths, expected_lengths)

    def test_snapshot_preserves_segments_and_does_not_fit(self):
        data = rows(.6)
        for row in data[30:63]:
            row['capture_segment'] = 1
        original = copy.deepcopy(data)
        with patch('prod_force_alignment._score', side_effect=AssertionError('implicit phase fit')):
            capture = report_alignment_input(data)
        self.assertFalse(capture['outbound'][29]['edge'])
        self.assertEqual(data, original)
        self.assertIn('error', report_alignment_input(data[:6]))
        self.assertIn('error', report_alignment_input(data+[dict(data[0])]))
        self.assertIn('error', report_alignment_input([dict(row, cycle=2) if i == 0 else row
                                                        for i, row in enumerate(data)]))

    @unittest.skipUnless(shutil.which('node'), 'Node exercises the portable report renderer')
    def test_spatial_force_and_timed_hall_display_and_csv_use_own_samples(self):
        pair = dict(x=1, valid=True, forward=4, backward=2, cogging=3, friction=1, joined=False)
        hall = dict(x=0.9, direction='outbound', sin=2012, cos=2450,
                    capture_segment='0', point_index=2, joined=False)
        run = dict(status='applied', delay_s=.125, actual=1.02, requested=1, label='1 mm/s',
                   color='blue', force_alignment=dict(status='applied',outbound_shift_mm=.3,return_shift_mm=-.3),
                   force_coverage=dict(raw_pairs=1,pairs=1), pairs=[pair, dict(pair, x=2, valid=False)],
                   raw_pairs=[dict(pair, forward=6, cogging=4, friction=2)],
                   raw_hall=[dict(hall, x=1.)], hall=[hall],
                   metrics=dict(force_correlation_before=.7, force_correlation_after=.9,
                                hall_rms_before=20, hall_rms_after=6),
                   coverage=dict(raw_pairs=1,pairs=1))
        rejected = dict(run, force_alignment=dict(status='unreliable',reason='曲线相关性不足'), status='unreliable', reason='两通道方向相反', delay_s=None)
        missing = dict(status='unreliable', reason='缺少磁栅轨迹', label='3 mm/s', requested=3, actual=3)
        separate = dict(run['metrics'], hall_sin_rms_before=16, hall_sin_rms_after=16,
                        hall_cos_rms_before=8, hall_cos_rms_after=8)
        no_shift = dict(run, force_alignment=dict(status='no_shift',outbound_shift_mm=0,return_shift_mm=0), status='no_shift', delay_s=0., metrics=separate)
        native = {'outbound': [dict(x=1.07, y=6.5, joined=False)], 'return': []}
        rejected['raw_roundtrip'] = native
        run['raw_roundtrip'] = native
        runs = [run, rejected, missing, no_shift]
        node_script = """
            const fs = require('fs'), report = require(process.argv[1]);
            const runs = JSON.parse(fs.readFileSync(0, 'utf8'));
            const csv = report.csvText(runs), summary = runs.map(report.summaryFields);
            const forces = report.tracesFor(runs,'forward','backward',true);
            const hall = report.tracesFor(runs,'sin','sin',false);
            const raw = report.tracesFor(runs,'forward','backward',true,true);
            const components = report.tracesFor(runs,'cogging','friction',true,true);
            const rawHall = report.tracesFor(runs,'sin','sin',false,true);
            console.log(JSON.stringify({csv,summary,forces,hall,raw,components,rawHall}));
        """
        result = subprocess.run([shutil.which('node'), '-e', node_script, str(APP/'prod_report_force_alignment.js')],
                                input=json.dumps(runs), text=True, encoding='utf-8', capture_output=True, check=True)
        output = json.loads(result.stdout)
        self.assertEqual(output['summary'][0][:6], ['已对称平移','0.300 / -0.300','1 → 1',
                                                    '已补偿','125.0','Sin/Cos 联合 20.00 → 6.00'])
        self.assertIn('曲线相关性不足', output['summary'][1][0])
        self.assertIn('两通道方向相反', output['summary'][1][3])
        self.assertIn('缺少磁栅轨迹', output['summary'][2][3])
        self.assertEqual(output['summary'][3][4], '0.0')
        self.assertEqual(output['summary'][3][5], 'Sin 16.00 → 16.00\nCos 8.00 → 8.00')
        self.assertEqual([p['y'] for p in output['forces'][0]['points']], [4, None])
        self.assertEqual(output['forces'][2]['points'], native['outbound'])
        self.assertEqual(output['forces'][3]['points'], [])
        self.assertEqual(output['raw'][0]['points'], native['outbound'])
        self.assertEqual(output['raw'][1]['points'], [])
        self.assertEqual(output['components'][0]['points'][0], dict(x=1, y=4, joined=False))
        self.assertEqual(output['rawHall'][0]['points'][0], dict(x=1., y=2012, joined=False))
        self.assertEqual(output['forces'][4]['points'], [])
        self.assertEqual(output['hall'][0]['points'][0], dict(x=.9, y=2012, joined=False))
        self.assertEqual(output['hall'][2]['points'][0]['x'], 1.)
        csv_data = list(csv.DictReader(io.StringIO(output['csv'])))
        self.assertTrue(all(None not in record for record in csv_data))
        sample = next(record for record in csv_data if record['记录类型'] == '原始去回程单次力')
        self.assertEqual((sample['磁栅位置mm'], sample['去程力N'], sample['回程力N']), ('1.07','6.5',''))
        spatial = next(record for record in csv_data if record['记录类型'] == '位置对齐力')
        self.assertEqual((spatial['去程平移mm'], spatial['回程平移mm'], spatial['齿槽力N']), ('0.3', '-0.3', '3'))
        adc = next(record for record in csv_data if record['记录类型'] == '时间补偿霍尔')
        self.assertEqual((adc['磁栅位置mm'],adc['原始磁栅位置mm'],adc['Sin原始ADC']), ('0.9','1','2012'))
        gap = next(record for record in csv_data if record['有效性'] == '无有效配对')
        self.assertEqual(gap['齿槽力N'], '')
        missing_row = next(record for record in csv_data if record['记录类型'] == '档位状态')
        self.assertEqual(missing_row['说明'], missing['reason'])


def chromium_binary():
    for name in ('msedge', 'chromium', 'google-chrome'):
        if binary := shutil.which(name):
            return binary
    chrome = Path(os.environ.get('ProgramFiles', ''))/'Google/Chrome/Application/chrome.exe'
    if chrome.is_file():
        return str(chrome)
    edge = Path(os.environ.get('ProgramFiles(x86)', ''))/'Microsoft/Edge/Application/msedge.exe'
    return str(edge) if edge.is_file() else None


@unittest.skipUnless(chromium_binary(), 'Requires a Chromium browser for offline report interactions')
class ReportViewTests(unittest.TestCase):
    def render_report(self, root, snapshot, script, fragment='', speeds=(), with_overview=True):
        record = Workpiece(root, dict(serial='views', motor_size='大电机', motor_id=6,
                                      start_mm=0., end_mm=-19.))
        record.data['measurements']['hall'] = dict(state='completed', quality_valid=True,
            folder=CATEGORY['hall'], result=dict(force={}, acquisition_mode=speed_comparison.MODE,
                                                  summary='原始测力摘要'))
        if with_overview:
            overview = record.folder/CATEGORY['hall']/'测量曲线.png'
            overview.parent.mkdir(exist_ok=True)
            overview.write_bytes(png('red'))
            overview.with_suffix('.svg').write_text(speed_comparison.PLOT_VERSION, encoding='utf-8')
        for name in (speed_comparison.ROUNDTRIP_RELATIVE_PNG, speed_comparison.RELATIVE_PNG):
            file = record.folder/name
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_bytes(png('blue'))
            file.with_suffix('.csv').write_text('位置,力', encoding='utf-8-sig')
        readings = [dict(valid=True, direction=direction, position_mm=p['x'], force_N=p[key])
                    for direction, key in (('outbound', 'forward'), ('return', 'backward'))
                    for p in snapshot.get('raw_pairs', []) if p['valid']]
        def official(points):
            return [dict(target_stroke_mm=p['x'], status='已配对' if p['valid'] else '数据无效',
                         forward_force_N=p['forward'], return_force_N=p['backward'],
                         cogging_force_N=p['cogging'], friction_force_N=p['friction'],
                         interpolation_sources={k:[dict(point_index=i, capture_segment=1)]
                                                for k in ('forward','return')}) for i,p in enumerate(points)]
        runs = [dict(requested_mm_s=v, actual_mm_s=v, source=str(v), raw_force=dict(points=readings),
                     alignment=dict(status=snapshot['status'],outbound_shift_mm=.1,return_shift_mm=-.1),
                     pairs=official(snapshot.get('pairs',[])), raw_pairs=official(snapshot.get('raw_pairs',[])))
                for v in speeds]
        with patch('prod_report.speed_comparison.collect_runs', return_value=runs), patch(
                'prod_report.speed_comparison.report_image_matches', return_value=True), patch(
                'prod_timed_compensation.build_timed_compensation', return_value=snapshot):
            record.write_html()
        report = record.report_path()
        # Collect the visibility and chart data through the same DOM that an operator sees.
        probe = '''<pre id="probe"></pre><script>
document.addEventListener("DOMContentLoaded", () => {
  const id = name => document.getElementById(name);
  const visible = node => !!(node && node.getClientRects().length && getComputedStyle(node).visibility !== "hidden");
  const hallSection = id("time-compensation").closest("section");
  const state = () => ({
    staticRawCharts: hallSection.querySelectorAll('img[alt="测量曲线"], img[alt="去程力与回程力_多速度对比"], img[alt="齿槽力与摩擦力_多速度对比"]').length,
    rawLinks: [...hallSection.querySelectorAll("a[download]")].filter(visible).map(a => a.textContent),
    view: id("time-compensation").dataset.view,
    toggle: id("force-original").textContent.trim(),
    toggleVisible: visible(id("force-original")),
    csv: visible(id("force-download")) && !id("force-download").disabled,
    reason: id("force-results").textContent,
    plots: [...id("force-plots").querySelectorAll("svg")].filter(visible).length,
    path: document.querySelector("#aligned-roundtrip g path")?.getAttribute("d"),
    hall: [...document.querySelectorAll("#aligned-hall-adc g[data-series]")].map(g => ({
      speed: g.dataset.speed, series: g.dataset.series, color: getComputedStyle(g.querySelector("path")).stroke,
      dash: getComputedStyle(g.querySelector("path")).strokeDasharray,
      points: [...g.querySelectorAll("circle")].map(p => [Number(p.getAttribute("cx")), Number(p.getAttribute("cy"))])
    })),
    hallLegend: [...document.querySelectorAll("#force-hall-legend .swatch")].map(s => ({
      text: s.parentElement.textContent, color: getComputedStyle(s).borderTopColor
    })),
    caption: id("aligned-hall-adc")?.closest("figure").querySelector("figcaption").textContent,
    other: [...document.querySelectorAll("h2")].some(h => h.textContent.includes("电角度标定") && visible(h)),
    modals: document.querySelectorAll("dialog[open]").length,
    raw: [...document.querySelectorAll("[data-force-original]")].some(visible)
  });
  try { ''' + script + ''' } catch (err) { id("probe").textContent = String(err); }
});</script>'''
        html = report.read_text(encoding='utf-8')
        report.write_text(html.replace('</html>', probe+'</html>'), encoding='utf-8')
        result = subprocess.run([chromium_binary(), '--headless', '--disable-gpu', '--no-first-run',
            '--disable-extensions', '--disable-background-networking', '--disable-crash-reporter',
            '--user-data-dir='+str(root/'browser-profile'), '--dump-dom', report.as_uri()+fragment],
            capture_output=True, timeout=25, check=True)
        probe_output = re.search(r'<pre id="probe">([^<]+)</pre>', result.stdout.decode('utf-8'))
        self.assertIsNotNone(probe_output, 'The report did not initialize')
        return json.loads(unescape(probe_output.group(1)))

    def test_compensated_default_and_round_trip_to_raw(self):
        def pairs(values):
            return [dict(x=i, forward=v, backward=2, cogging=(v+2)/2, friction=(v-2)/2,
                         valid=True, joined=i>0) for i,v in enumerate(values)]
        hall = [dict(x=i, direction=d, sin=2000+i, cos=3000-i, capture_segment='0',
                     point_index=i, joined=i>0) for d in ('outbound', 'return') for i in range(3)]
        snapshot = dict(status='applied', delay_s=.125, pairs=pairs([3,5,6]), raw_pairs=pairs([4,2,3]),
                        hall=hall, raw_hall=[dict(h, x=h['x']+(.5 if h['direction']=='return' else 0)) for h in hall])
        script = '''
          const result = [state()];
          id("force-original").click(); result.push(state());
          id("force-original").click(); result.push(state());
          id("force-original").click();
          history.replaceState(null, "", "#time-compensation");
          window.dispatchEvent(new HashChangeEvent("hashchange")); result.push(state());
          id("probe").textContent = JSON.stringify(result);
        '''
        with tempfile.TemporaryDirectory() as directory:
            aligned, raw, restored, deep_link = self.render_report(Path(directory), snapshot, script, speeds=(.5,1.,3.))
        self.assertEqual(aligned['view'], 'compensated')
        self.assertEqual(aligned['toggle'], '查看原始图像')
        self.assertTrue(aligned['toggleVisible'] and aligned['csv'])
        self.assertEqual(aligned['plots'], 3)
        self.assertFalse(aligned['raw'])
        self.assertEqual(raw['plots'], 3)
        self.assertEqual((aligned['staticRawCharts'], raw['staticRawCharts']), (0, 0))
        for label in ('下载采集时的测量总图', '不同速度的去程力与回程力对比图',
                      '不同速度的齿槽力与摩擦力对比图', '去回程力速度对比数据', '齿槽力与摩擦力速度对比数据'):
            self.assertNotIn(label, aligned['rawLinks'])
            self.assertEqual(raw['rawLinks'].count(label), 1)
        self.assertEqual((raw['view'], raw['toggle']), ('raw', '返回对齐结果'))
        self.assertFalse(raw['csv'])
        self.assertTrue(raw['raw'])
        self.assertTrue(raw['path'])
        self.assertNotEqual(raw['path'], aligned['path'])
        for view in (aligned, raw):
            self.check_hall_chart(view)
        # ADC counts are unchanged. Only the magnetic-scale coordinate moves between views.
        original = next(t for t in raw['hall'] if t['series']=='return-sin')
        compensated = next(t for t in aligned['hall'] if t['series']=='return-sin')
        self.assertNotEqual(original['points'][0][0], compensated['points'][0][0])
        self.assertEqual([y for _,y in original['points']], [y for _,y in compensated['points']])
        self.assertEqual(aligned, restored)
        self.assertEqual(deep_link, aligned)
        self.assertTrue(all(s['other'] and not s['modals'] for s in (aligned, raw)))

    def check_hall_chart(self, view):
        self.assertIn('霍尔 Sin / Cos 原始 ADC', view['caption'])
        self.assertIn('去程', view['caption'])
        self.assertIn('回程', view['caption'])
        self.assertEqual(len(view['hall']), 12)
        self.assertEqual(len(view['hallLegend']), 6)
        self.assertEqual(len({entry['color'] for entry in view['hallLegend']}), 6)
        channels = {
            '0.5 mm/s': ('rgb(121, 66, 173)', 'rgb(163, 119, 19)'),
            '1 mm/s': ('rgb(0, 127, 151)', 'rgb(185, 76, 119)'),
            '3 mm/s': ('rgb(55, 75, 145)', 'rgb(164, 83, 53)'),
        }
        for speed, (sin_color, cos_color) in channels.items():
            curves = {t['series']:t for t in view['hall'] if t['speed']==speed}
            self.assertEqual(set(curves), {'outbound-sin','return-sin','outbound-cos','return-cos'})
            for channel in ('sin', 'cos'):
                forward, back = curves['outbound-'+channel], curves['return-'+channel]
                self.assertEqual(forward['color'], back['color'])
                self.assertEqual(forward['dash'], 'none')
                self.assertNotEqual(back['dash'], 'none')
                entries = [e for e in view['hallLegend'] if speed in e['text'] and channel in e['text'].lower()]
                self.assertEqual([e['color'] for e in entries], [forward['color']])
                self.assertEqual(len(forward['points']), 3)
                self.assertEqual(len(back['points']), 3)
            sin, cos = curves['outbound-sin'], curves['outbound-cos']
            self.assertEqual((sin['color'], cos['color']), (sin_color, cos_color))
            self.assertEqual([x for x,_ in sin['points']], [x for x,_ in cos['points']])
            # The fixture has contiguous but disjoint count ranges: the Cos channel
            # must be above Sin everywhere on the common ADC axis.
            self.assertGreater(min(y for _,y in sin['points']), max(y for _,y in cos['points']))

    def test_unavailable_capture_deep_link_still_shows_original(self):
        snapshot = dict(status='unreliable', reason='缺少磁栅轨迹')
        with tempfile.TemporaryDirectory() as directory:
            state = self.render_report(Path(directory), snapshot, 'id("probe").textContent = JSON.stringify(state());',
                                       fragment='#time-compensation', with_overview=False)
        self.assertEqual(state['view'], 'raw')
        self.assertIn(snapshot['reason'], state['reason'])
        self.assertFalse(state['toggleVisible'] or state['csv'])
        self.assertTrue(state['raw'] and state['other'])
        self.assertEqual(state['staticRawCharts'], 0)
        self.assertIn('去回程力速度对比数据', state['rawLinks'])
        self.assertEqual(state['modals'], 0)

    def test_older_host_appending_static_images_after_the_panel(self):
        point = dict(x=0., valid=True, forward=1., backward=3., cogging=2., friction=-1.)
        snapshot = dict(status='applied', delay_s=.1, raw_pairs=[point], pairs=[point])
        script = '''
          const otherSection = hallSection.nextElementSibling;
          function addImage(section, name) {
            const img = document.createElement("img");
            img.alt = name; img.width = 32; img.height = 24; section.append(img);
            return img;
          }
          const charts = ["测量曲线", "去程力与回程力_多速度对比", "齿槽力与摩擦力_多速度对比",
                          "不同速度的霍尔位置误差（去程与回程）"].map(name => addImage(hallSection, name));
          charts.push(addImage(otherSection, "测量曲线"));
          const aligned = charts.map(visible);
          id("force-original").click();
          id("probe").textContent = JSON.stringify([aligned, charts.map(visible)]);
        '''
        with tempfile.TemporaryDirectory() as directory:
            visibility = self.render_report(Path(directory), snapshot, script, speeds=(1.,))
        self.assertEqual(visibility, [[False, False, False, True, True]] * 2)

