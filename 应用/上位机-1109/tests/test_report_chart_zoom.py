"""Exercise the zoom viewer on portable reports in a real, offline browser."""
import math
import re
import tempfile
import unittest
from pathlib import Path
import sys
from unittest.mock import patch
from urllib.parse import unquote
from xml.etree import ElementTree

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools'), str(APP/'tests')]
from prod_report import CATEGORY, Workpiece, speed_comparison
from test_report_force_button import chromium_binary
from test_standalone_report import RECIPE, SVG, create_complete_report

try:
    from playwright.sync_api import sync_playwright
except ImportError:
    sync_playwright = None


@unittest.skipUnless(sync_playwright and chromium_binary(), 'Requires Playwright and a Chromium browser')
class ChartZoomTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.driver = sync_playwright().start()
        cls.addClassCleanup(cls.driver.stop)
        cls.browser = cls.driver.chromium.launch(executable_path=chromium_binary(), headless=True)
        cls.addClassCleanup(cls.browser.close)

    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        context = self.browser.new_context(offline=True, viewport={'width':1200, 'height':800})
        self.addCleanup(context.close)
        self.page = context.new_page()
        self.dialog = self.page.locator('#report-chart-zoom')
        self.stage = self.dialog.locator('.zoom-stage')
        self.picture = self.stage.locator('image')

    def viewbox(self):
        return list(map(float, self.stage.get_attribute('viewBox').split()))

    def point_on_chart(self, x, y):
        return self.stage.evaluate('''(svg, [x,y]) => {
            const p = new DOMPoint(x,y).matrixTransform(svg.getScreenCTM().inverse());
            return [p.x,p.y];
        }''', [x,y])

    def data_ranges(self):
        return self.stage.evaluate("""s => ['xMin','xMax','yMin','yMax'].map(k => Number(s.dataset[k]))""")

    def data_point(self, x, y):
        xmin, xmax, ymin, ymax = self.data_ranges()
        area = self.stage.locator('.zoom-plot-border').bounding_box()
        return (area['x'] + (x-xmin)/(xmax-xmin)*area['width'],
                area['y'] + (ymax-y)/(ymax-ymin)*area['height'])

    def open_data_chart(self, chart):
        chart.click()
        self.dialog.locator('.zoom-stage[data-view="data"] .zoom-plot-border').wait_for()
        self.assertFalse(self.picture.is_visible() and bool(self.picture.get_attribute('href')))

    def read_value(self, row, column):
        value = row.locator('th,td').nth(column).inner_text()
        found = re.search(r'[-+−]?\d+(?:\.\d+)?', value.replace(',', ''))
        self.assertIsNotNone(found, value)
        return float(found.group().replace('−','-'))

    def test_region_wheel_pan_reset_and_link_only_preview(self):
        work, _ = create_complete_report(self.root)
        self.page.goto(work.report_path().as_uri())
        chart = self.page.locator('section img[alt="测量曲线"]').first
        chart.focus()
        self.page.keyboard.press('Enter')
        self.picture.locator('xpath=self::*[@href]').wait_for()
        self.assertEqual(self.picture.get_attribute('href'), chart.get_attribute('src'))
        self.assertFalse(self.dialog.get_by_role('combobox', name='显示曲线').is_visible())
        self.assertFalse(self.dialog.get_by_role('button', name='多选曲线').is_visible())
        original = self.viewbox()
        bounds = self.picture.bounding_box()
        x, y = bounds['x'] + .4*bounds['width'], bounds['y'] + .34*bounds['height']
        x2, y2 = x + .21*bounds['width'], y + .24*bounds['height']
        selected = self.point_on_chart((x+x2)/2, (y+y2)/2)
        mouse = self.page.mouse
        mouse.move(x2,y2)
        mouse.down()
        mouse.move(x,y,steps=6)
        mouse.up()
        left, top, width, height = self.viewbox()
        self.assertLess(width, original[2]/2)
        for actual, expected in zip((left+width/2, top+height/2), selected):
            self.assertAlmostEqual(actual, expected, delta=original[2]/200)
        anchor = self.point_on_chart(x,y)
        mouse.wheel(0,-180)
        self.page.wait_for_function('''width => document.querySelector(".zoom-stage").viewBox.baseVal.width < width''', arg=width)
        for actual, expected in zip(self.point_on_chart(x,y), anchor):
            self.assertAlmostEqual(actual, expected, delta=.01)
        self.dialog.get_by_role('button', name='平移').click()
        left = self.viewbox()[0]
        mouse.move(x,y)
        mouse.down()
        mouse.move(x+48,y,steps=4)
        mouse.up()
        self.assertLess(self.viewbox()[0], left)
        self.dialog.get_by_role('button', name='复位').click()
        self.assertEqual(self.viewbox(), original)
        self.page.keyboard.press('Escape')
        self.assertFalse(self.dialog.is_visible())
        self.assertTrue(chart.evaluate('e => e === document.activeElement'))

        link = self.page.locator('a[download="曲线.png"]').nth(2)
        link.locator('xpath=following-sibling::*[1]').click()
        self.assertIn('位置3', self.dialog.locator('strong').text_content())
        self.picture.locator('xpath=self::*[@href]').wait_for()
        self.assertEqual(self.picture.get_attribute('href'), link.get_attribute('href'))
        self.dialog.get_by_role('button', name='关闭').click()
        with self.page.expect_download() as download:
            link.click()
        self.assertEqual(download.value.suggested_filename, '曲线.png')

    def test_current_force_view_uses_its_own_data_and_legend(self):
        work = Workpiece(self.root, RECIPE)
        work.data['measurements']['hall'] = dict(state='completed', folder=CATEGORY['hall'],
            result=dict(acquisition_mode=speed_comparison.MODE, force={}))
        def points(forces):
            return [dict(x=i, forward=f, backward=2, cogging=(f+2)/2, friction=(f-2)/2,
                         valid=True, joined=i>0) for i,f in enumerate(forces)]
        snapshot = dict(status='applied', delay_s=.1, raw_pairs=points([1,5,3]), pairs=points([2,3,6]))
        def official(points):
            return [dict(target_stroke_mm=p['x'], status='已配对', forward_force_N=p['forward'],
                         return_force_N=p['backward'], cogging_force_N=p['cogging'], friction_force_N=p['friction'],
                         interpolation_sources={k:[dict(point_index=i,capture_segment=1)] for k in ('forward','return')})
                    for i,p in enumerate(points)]
        work.data['measurements']['hall']['result']['force'] = dict(
            pairs=official(snapshot['pairs']), raw_pairs=official(snapshot['raw_pairs']),
            alignment=dict(status='applied',outbound_shift_mm=.15,return_shift_mm=-.15))
        with patch('prod_timed_compensation.build_timed_compensation', return_value=snapshot):
            work.write_html()
        self.page.goto(work.report_path().as_uri())
        chart = self.page.locator('#aligned-roundtrip')
        paths = []
        for title, expected_force in (('时间补偿结果', 3), ('原始图像', 5)):
            path = chart.locator('g[data-series] path').first.get_attribute('d')
            paths.append(path)
            self.open_data_chart(chart)
            self.assertIn(title, self.dialog.locator('strong').text_content())
            self.assertIn('本次测量', self.dialog.locator('.zoom-legend').text_content())
            picker = self.dialog.get_by_role('combobox', name='显示曲线')
            outbound_name = next(s for s in picker.locator('option').all_text_contents() if '去程' in s)
            current_frame = self.chart_frame()
            picker.select_option(label=outbound_name)
            self.assertEqual(self.stage.locator('g[data-series]').count(), 1)
            self.assertTrue(self.dialog.locator('.zoom-legend').is_visible())
            self.assertEqual(self.chart_frame(), current_frame)
            picker.select_option(label='全部曲线')
            self.assertTrue(self.dialog.locator('.zoom-legend').is_visible())
            self.page.mouse.move(*self.data_point(1, expected_force))
            outbound = self.dialog.locator('.zoom-readouts tr[data-series*="去程"]')
            self.assertAlmostEqual(self.read_value(outbound, 1), expected_force, delta=.025)
            before = self.data_ranges()
            self.page.keyboard.press('+')
            self.assertLess(self.data_ranges()[1]-self.data_ranges()[0], before[1]-before[0])
            self.page.keyboard.press('Escape')
            self.assertEqual(chart.locator('g[data-series] path').first.get_attribute('d'), path)
            if title == '时间补偿结果':
                self.page.get_by_role('button',name='查看原始图像').click()
        self.assertNotEqual(paths[0], paths[1])

    def test_legacy_embedded_svg_is_zoomable(self):
        work = Workpiece(self.root, RECIPE)
        work.layout = 1
        folder = work.folder/'old_hall'
        folder.mkdir()
        (folder/'测量曲线.svg').write_bytes(SVG)
        work.data['measurements']['hall'] = dict(state='completed', folder=folder.name, result={})
        work.write_html()
        self.page.goto(work.report_path().as_uri())
        self.page.locator('section img').click()
        self.picture.locator('xpath=self::*[@href]').wait_for()
        self.assertTrue(self.picture.get_attribute('href').startswith('data:image/svg+xml;base64,'))
        self.dialog.locator('[data-action="in"]').click()
        self.assertEqual(self.dialog.locator('output').text_content(), '150%')

    def test_adc_zoom_changes_coordinates_and_reads_curve_separation_in_counts(self):
        work = Workpiece(self.root, RECIPE)
        work.data['measurements']['hall'] = dict(state='completed', folder=CATEGORY['hall'],
            result=dict(acquisition_mode=speed_comparison.MODE, force={}))
        rows = []
        for direction, coordinates in (('outbound', [-8,-6,-4,-2,0]), ('return', [0,-2,-4,-6,-8])):
            for i, x in enumerate(coordinates):
                rows.append(dict(x=x, direction=direction,
                    sin=2100+2*x+(6.25 if direction=='return' else 0),
                    cos=1700-50*x, capture_segment=1, point_index=i,
                    joined=i>0 and not (direction=='outbound' and x==-2)))
        snapshot = dict(status='applied', delay_s=.08, hall=rows, raw_hall=rows)
        with patch('prod_timed_compensation.build_timed_compensation', return_value=snapshot):
            work.write_html()
        self.page.goto(work.report_path().as_uri())
        chart = self.page.locator('#aligned-hall-adc')
        self.open_data_chart(chart)
        original = self.data_ranges()
        viewbox = self.viewbox()
        curves = self.stage.locator('g[data-series] path.zoom-line')
        self.assertGreaterEqual(curves.count(), 4)
        stroke = curves.first.evaluate('e => getComputedStyle(e).strokeWidth')
        ticks_before = self.stage.locator('.zoom-y-tick').all_text_contents()
        def pixel_separation():
            return abs(self.data_point(-5.5, 2089.)[1] - self.data_point(-5.5, 2095.25)[1])
        separation_before = pixel_separation()
        mouse = self.page.mouse
        # Asymmetric rectangle: each axis gets its own numeric interval.
        x1,y1 = self.data_point(-7, 2075)
        x2,y2 = self.data_point(-4.25, 2107)
        mouse.move(x2,y2)
        mouse.down()
        mouse.move(x1,y1,steps=6)
        mouse.up()
        xmin,xmax,ymin,ymax = self.data_ranges()
        self.assertAlmostEqual(xmin, -7, delta=.04)
        self.assertAlmostEqual(xmax, -4.25, delta=.04)
        self.assertAlmostEqual(ymin, 2075, delta=1.5)
        self.assertAlmostEqual(ymax, 2107, delta=1.5)
        self.assertEqual(self.viewbox(), viewbox)
        self.assertGreater(pixel_separation(), 3 * separation_before)
        self.assertEqual(stroke, curves.first.evaluate('e => getComputedStyle(e).strokeWidth'))
        self.assertNotEqual(ticks_before, self.stage.locator('.zoom-y-tick').all_text_contents())

        reference = self.dialog.locator('.zoom-reference')
        label = next(name for name in reference.locator('option').all_text_contents()
                     if 'Sin' in name and '去程' in name)
        reference.select_option(label=label)
        x,y = self.data_point(-5.5, 2094)
        mouse.move(x,y)
        go = self.dialog.locator('.zoom-readouts tr[data-series*="Sin"][data-series*="去程"]')
        back = self.dialog.locator('.zoom-readouts tr[data-series*="Sin"][data-series*="回程"]')
        self.assertAlmostEqual(self.read_value(go, 1), 2089., delta=.1)
        self.assertAlmostEqual(self.read_value(back, 2), 6.25, delta=.01)
        # Anchor is deliberately off-centre so centre-based zoom would fail.
        wheel_x, wheel_y = self.data_point(-6.35, 2100)
        mouse.move(wheel_x,wheel_y)
        mouse.wheel(0,-230)
        self.page.wait_for_function(
            "left => Number(document.querySelector('.zoom-stage').dataset.xMin) > left", arg=xmin)
        self.assertAlmostEqual(self.data_point(-6.35, 2100)[0], wheel_x, delta=3.)
        self.assertAlmostEqual(self.data_point(-6.35, 2100)[1], wheel_y, delta=3.)
        before_pan = self.data_ranges()
        self.dialog.get_by_role('button', name='平移').click()
        mouse.move(wheel_x,wheel_y)
        mouse.down()
        mouse.move(wheel_x+45,wheel_y+20,steps=4)
        mouse.up()
        after_pan = self.data_ranges()
        self.assertLess(after_pan[0], before_pan[0])
        self.assertGreater(after_pan[2], before_pan[2])
        self.dialog.get_by_role('button', name='复位').click()
        self.assertEqual(self.data_ranges(), original)
        # No interpolation for the missing outbound segment, including in Δ.
        mouse.move(*self.data_point(-3, 2100))
        self.assertFalse(go.count() and re.search(r'\d', go.locator('td').nth(1).inner_text()))
        self.assertFalse(back.count() and re.search(r'\d', back.locator('td').nth(2).inner_text()))
        self.page.keyboard.press('Escape')
        self.open_data_chart(chart)
        self.assertEqual(self.data_ranges(), original)

    def test_speed_selection_filters_both_views_position_errors_and_zoom(self):
        work = Workpiece(self.root, RECIPE)
        work.data['measurements']['hall'] = dict(state='completed', folder=CATEGORY['hall'],
            result=dict(acquisition_mode=speed_comparison.MODE, force={}))
        speeds = (.5, 1., 3.)
        samples = [dict(direction=d, valid=True, position_mm=1., force_N=f)
                   for d,f in (('outbound',4.),('return',2.))]
        wide_samples = [dict(p, position_mm=12., force_N=25*p['force_N']) for p in samples]
        runs = [dict(requested_mm_s=s, actual_mm_s=s, source=str(s),
                     raw_force=dict(points={.5:wide_samples, 1.:samples, 3.:[]}[s]))
                for s in speeds]
        series = dict(direction=['outbound','outbound','return','return'], position_mm=[0,1,1,0],
                      raw_mm=[.2,1.2,1.1,.1], corrected_mm=[.03,1.02,1.05,.04],
                      fit_mask=[True]*4, joined=[False,True,False,True])
        positions = [dict(r, label=speed_comparison.speed_label(r), color=speed_comparison.speed_palette(s).force,
                          series=series if s != 3 else {}, reason='缺少该档记录' if s == 3 else '')
                     for s,r in zip(speeds,runs)]
        pair = dict(x=1., valid=True, joined=False, forward=4., backward=2., cogging=3., friction=1.)
        adc = [dict(x=1., direction=d, sin=2200., cos=1900.) for d in ('outbound','return')]
        def snapshot(path):
            if path.name == '3.0':
                return dict(status='unreliable', reason='缺少该档记录')
            if path.name == '0.5':
                wide = dict(pair,x=12.,forward=100.,backward=50.,cogging=75.,friction=25.)
                wide_adc = [dict(p,x=12.,sin=3500.,cos=500.) for p in adc]
                return dict(status='applied', delay_s=.1, raw_pairs=[wide], pairs=[wide], hall=wide_adc, raw_hall=wide_adc)
            return dict(status='applied', delay_s=.1, raw_pairs=[pair], pairs=[pair], hall=adc, raw_hall=adc)
        with patch('prod_report.speed_comparison.collect_runs', return_value=runs), \
             patch('prod_hall_speed_errors.position_error_runs', return_value=positions), \
             patch('prod_timed_compensation.build_timed_compensation', side_effect=snapshot):
            work.write_html()
        self.page.goto(work.report_path().as_uri())
        picker = self.page.locator('#force-speed-filter')
        image = self.page.locator('#hall-position-plot')
        original = image.get_attribute('src')
        def select(speed):
            picker.get_by_role('button', name=speed+' mm/s', exact=True).click()
        def speed_frames():
            return self.page.locator('#aligned-roundtrip,#aligned-components,#aligned-hall-adc').evaluate_all("""charts =>
                charts.map(svg=>[svg.reportPlot.xlim, svg.reportPlot.ylim, svg.getAttribute('viewBox'),
                    [...svg.querySelectorAll('g[data-speed^="1 mm/s"] circle')].map(p=>[p.getAttribute('cx'),p.getAttribute('cy')])])""")
        def assert_speeds(expected):
            for chart in ('#aligned-roundtrip','#aligned-components','#aligned-hall-adc'):
                labels = self.page.locator(chart+' g[data-speed]').evaluate_all('gs => gs.map(g => g.dataset.speed)')
                self.assertEqual({label.removesuffix('（原始）') for label in labels}, {s+' mm/s' for s in expected})
            xml = ElementTree.fromstring(unquote(image.get_attribute('src').split(',',1)[1]))
            visible = [g.get('id') for g in xml.findall('.//{*}g') if
                       g.get('id','').startswith('speed_') and g.get('display') != 'none']
            self.assertEqual({float(g.split('_')[1]) for g in visible}, {float(s) for s in expected})
            self.assertEqual(len(visible), 12 * len(expected))  # Curves, legend swatches and RMSE labels.
        together = speed_frames()
        select('1')
        assert_speeds(['1'])
        self.assertEqual(speed_frames(), together)
        self.page.get_by_role('button', name='查看原始图像').click()
        assert_speeds(['1'])
        raw_frame = speed_frames()
        def zoomed_labels():
            self.open_data_chart(image)
            labels = self.dialog.locator('.zoom-reference option').all_text_contents()
            self.page.keyboard.press('Escape')
            return ' '.join(labels)
        legend = zoomed_labels()
        self.assertIn('1 mm/s', legend)
        self.assertNotIn('0.5', legend)
        select('0.5')
        assert_speeds(['0.5','1'])
        self.assertEqual(speed_frames(), raw_frame)
        legend = zoomed_labels()
        self.assertIn('0.5', legend)
        self.assertNotIn('3 mm/s', legend)
        picker.get_by_role('button', name='全部速度').click()
        self.assertEqual(image.get_attribute('src'), original)
        select('3')
        self.assertTrue(self.page.locator('#force-speed-empty').is_visible())
        self.assertTrue(self.page.locator('#hall-position-empty').is_visible())
        self.assertFalse(image.is_visible())
        self.assertFalse(self.page.locator('#force-plots').is_visible())
        select('3')
        self.assertTrue(image.is_visible())
        self.assertEqual(picker.locator('#force-speed-all').get_attribute('aria-pressed'), 'true')

    def test_click_near_scatter_snaps_all_series_to_the_same_x(self):
        from matplotlib.figure import Figure
        from prod_report import _save_report
        from prod_report_plot_data import figure_model, plot_binding

        sample_x = 0.834
        figure = Figure()
        axis = figure.subplots()
        axis.set(xlim=(0, 2), ylim=(0, 8), xlabel='位置 / mm', ylabel='ADC / counts')
        axis.scatter([sample_x, sample_x], [3.25, 7.25], label='重复测点')
        axis.errorbar([sample_x], [5], yerr=[0.25], fmt='o', label='均值')
        axis.plot([0, 2], [1, 5], label='拟合')
        axis.plot([0, .75, float('nan'), .9, 2], [0, 1.5, float('nan'), 1.8, 4], label='缺段')
        binding, script = plot_binding(figure_model(figure), 'repeatability')
        report = self.root/'scatter.html'
        _save_report(report, ['<html><meta charset="utf-8"><section>',
                              f'<svg width="160" height="80"{binding}></svg>', script, '</section>'])
        self.page.goto(report.as_uri())
        self.open_data_chart(self.page.locator('section svg'))
        self.dialog.locator('.zoom-reference').select_option(label='拟合')

        def cell(series, index=1):
            return self.dialog.locator(f'.zoom-readouts tr[data-series="{series}"] td').nth(index).inner_text()

        def numbers(value):
            return list(map(float, re.findall(r'[-+]?\d+(?:\.\d+)?', value)))

        x, y = self.data_point(sample_x, 3.25)
        self.page.mouse.click(x+2, y+1)
        self.assertIn(sample_x, numbers(self.dialog.locator('.zoom-read-position').inner_text()))
        self.assertEqual(numbers(cell('重复测点')), [3.25, 7.25])
        self.assertFalse(numbers(cell('重复测点', 2)))
        self.assertEqual(numbers(cell('均值')), [5.])
        self.assertEqual(numbers(cell('均值 误差范围')), [4.75, 5.25])
        self.assertAlmostEqual(numbers(cell('拟合'))[0], 1+2*sample_x)
        self.assertAlmostEqual(numbers(cell('均值', 2))[0], 5-(1+2*sample_x))
        self.assertFalse(numbers(cell('缺段')))

    def chart_frame(self):
        return self.stage.evaluate("""async s => {
            await new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)));
            const bounds = s.querySelector('.zoom-plot-border').getBoundingClientRect();
            return {ranges:['xMin','xMax','yMin','yMax'].map(k=>s.dataset[k]),
                    rect:[bounds.x,bounds.y,bounds.width,bounds.height], mode:s.dataset.mode,
                    zoom:s.closest('dialog').querySelector('output').value,
                    ticks:[...s.querySelectorAll('.zoom-x-tick,.zoom-y-tick')].map(t=>t.textContent)};
        }""")

    def test_select_one_curve_updates_plot_readout_and_subplots(self):
        from prod_report import _save_report
        from prod_report_plot_data import plot_binding
        traces = [dict(label='实测', points=[[0, 2], [1, 4]]),
                  dict(label='实测', points=[[0, 200], [1, 400]]),
                  dict(label='拟合', points=[[0, 4], [1, 6]])]
        panels = [dict(title='去程', traces=traces, xlim=[0, 1], ylim=[0, 400]),
                  dict(title='回程', traces=[dict(label='回程力', points=[[0, 9], [1, 8]])])]
        binding, script = plot_binding(dict(panels=panels), 'dual')
        report = self.root/'curve.html'
        _save_report(report, ['<html><meta charset="utf-8"><section>',
                              f'<svg width="160" height="80"{binding}></svg>', script, '</section>'])
        self.page.goto(report.as_uri())
        chart = self.page.locator('section svg')
        self.open_data_chart(chart)
        picker = self.dialog.get_by_role('combobox', name='显示曲线')
        self.assertTrue(picker.is_visible())
        self.assertEqual(picker.locator('option').all_text_contents(), ['全部曲线', '实测（1）', '实测（2）', '拟合'])
        self.dialog.locator('.zoom-reference').select_option(label='拟合')
        original = self.data_ranges()
        picker.select_option(label='实测（1）')
        self.assertEqual(self.stage.locator('g[data-series]').count(), 1)
        rows = self.dialog.locator('.zoom-readouts tbody tr')
        self.assertEqual(rows.count(), 1)
        self.assertFalse(self.dialog.locator('.zoom-reference').is_visible())
        self.assertFalse(self.dialog.get_by_text('与参考差', exact=True).is_visible())
        self.assertEqual(self.data_ranges(), original)
        self.page.mouse.click(*self.data_point(.5, 3))
        self.assertAlmostEqual(self.read_value(rows.first, 1), 3, delta=.015)
        picker.select_option(label='实测（2）')
        self.page.mouse.move(*self.data_point(.5, 300))
        self.assertAlmostEqual(self.read_value(rows.first, 1), 300, delta=2)
        self.dialog.get_by_role('button', name='放大', exact=True).click()
        self.dialog.get_by_role('button', name='复位').click()
        self.assertEqual(self.stage.locator('g[data-series]').count(), 1)
        picker.select_option(label='全部曲线')
        self.assertEqual(self.data_ranges(), original)
        self.assertEqual(rows.count(), 3)
        self.assertEqual(self.dialog.locator('.zoom-reference option:checked').inner_text(), '拟合')
        picker.select_option(label='拟合')
        panel = self.dialog.get_by_role('combobox', name='选择子图')
        panel.select_option(label='回程')
        self.assertFalse(picker.is_visible())
        self.assertEqual(rows.first.get_attribute('data-series'), '回程力')
        panel.select_option(label='去程')
        self.assertEqual(picker.locator('option:checked').inner_text(), '全部曲线')
        picker.select_option(label='拟合')
        self.page.keyboard.press('Escape')
        self.open_data_chart(chart)
        self.assertEqual(self.stage.locator('g[data-series]').count(), 3)

    def test_check_any_curves_and_compare_only_the_selected_measurements(self):
        from prod_report import _save_report
        from prod_report_plot_data import plot_binding
        # The second of the identically named traces is deliberately far outside the selected group.
        traces = [dict(label=label, points=[[0, y], [1, y]]) for label,y in
                  [('实测', 10), ('实测', 1000), ('回程', 6), ('拟合', 8)]]
        binding, script = plot_binding(dict(traces=traces), 'subsets')
        report = self.root/'subset.html'
        _save_report(report, ['<html><meta charset="utf-8"><section>',
                              f'<svg width="160" height="80"{binding}></svg>', script, '</section>'])
        self.page.goto(report.as_uri())
        self.open_data_chart(self.page.locator('section svg'))
        multi = self.dialog.get_by_role('button', name='多选曲线')
        self.assertTrue(multi.is_visible())
        multi.click()
        group = self.dialog.get_by_role('group', name='勾选要显示的曲线')
        self.assertTrue(group.is_visible())
        quick = self.dialog.get_by_role('combobox', name='显示曲线')
        reference = self.dialog.get_by_role('combobox', name='差值参考曲线')
        rows = self.dialog.locator('.zoom-readouts tbody tr')
        visible = self.stage.locator('g[data-series]')
        all_ranges = self.data_ranges()
        group.get_by_role('button', name='清空选择').click()
        self.assertEqual(visible.count(), 0)
        self.assertEqual(rows.count(), 0)
        self.assertTrue(self.stage.get_by_text('请勾选要查看的曲线').is_visible())
        self.assertTrue(all(map(math.isfinite, self.data_ranges())))

        def tick(name):
            return group.get_by_role('checkbox', name=name, exact=True)

        tick('拟合').check()
        tick('实测（1）').check()
        tick('回程').check()
        self.assertEqual(visible.evaluate_all('xs=>xs.map(x=>x.dataset.series)'), ['实测','回程','拟合'])
        self.assertEqual(reference.locator('option').all_text_contents(), ['实测（1）','回程','拟合'])
        self.assertEqual(self.data_ranges(), all_ranges)
        reference.select_option(label='拟合')
        tick('回程').uncheck()
        self.assertEqual(visible.count(), 2)
        self.assertEqual(reference.locator('option:checked').inner_text(), '拟合')
        self.page.mouse.click(*self.data_point(.5, 9))
        self.assertEqual(self.read_value(rows.first, 1), 10)
        self.assertEqual(self.read_value(rows.first, 2), 2)
        tick('回程').check()
        self.assertIn('已固定', self.dialog.locator('.zoom-read-position').inner_text())
        self.assertEqual(self.read_value(rows.nth(1), 2), -2)
        tick('回程').uncheck()
        multi.click()
        self.assertFalse(group.is_visible())
        self.dialog.get_by_role('button', name='放大', exact=True).click()
        self.dialog.get_by_role('button', name='复位').click()
        self.assertEqual(rows.count(), 2)
        multi.click()
        tick('拟合').uncheck()
        self.assertEqual(quick.locator('option:checked').inner_text(), '实测（1）')
        self.assertFalse(reference.is_visible())
        tick('回程').check()
        self.assertEqual(reference.locator('option:checked').inner_text(), '实测（1）')
        quick.select_option(label='实测（2）')
        self.assertTrue(tick('实测（2）').is_checked())
        self.assertEqual(group.locator('input:checked').count(), 1)
        group.get_by_role('button', name='全选', exact=True).click()
        self.assertEqual(visible.count(), 4)
        self.assertEqual(group.locator('input:checked').count(), 4)
        self.assertEqual(self.data_ranges(), all_ranges)
        self.assertEqual(quick.locator('option:checked').inner_text(), '全部曲线')

    def test_curve_visibility_preserves_zoom_pan_and_screen_coordinates(self):
        from prod_report import _save_report
        from prod_report_plot_data import plot_binding
        traces = [dict(label=label, points=[[0,y], [10,y]]) for label,y in
                  [('低值',1), ('中值',50), ('高值',100)]]
        binding, script = plot_binding(dict(traces=traces), 'fixed-frame')
        report = self.root/'fixed-frame.html'
        _save_report(report, ['<html><meta charset="utf-8"><section>',
                              f'<svg width="160" height="80"{binding}></svg>', script, '</section>'])
        for width in (1200, 730, 450):
            with self.subTest(width=width):
                self.page.set_viewport_size({'width':width, 'height':800})
                self.page.goto(report.as_uri())
                self.open_data_chart(self.page.locator('section svg'))
                initial = self.chart_frame()
                self.dialog.get_by_role('button', name='放大', exact=True).click()
                self.dialog.get_by_role('button', name='平移', exact=True).click()
                zoomed = self.data_ranges()
                self.page.keyboard.press('ArrowRight')
                self.assertGreater(self.data_ranges()[0], zoomed[0])
                self.page.mouse.click(*self.data_point(5,50))
                self.assertIn('已固定', self.dialog.locator('.zoom-read-position').inner_text())
                frame = self.chart_frame()
                self.assertNotEqual(frame['ranges'], initial['ranges'])
                center = self.stage.locator('g[data-series="中值"] path').first
                path = center.get_attribute('d')
                self.assertTrue(path)
                multi = self.dialog.get_by_role('button', name='多选曲线')
                multi.click()
                self.assertEqual(self.chart_frame(), frame)
                group = self.dialog.get_by_role('group', name='勾选要显示的曲线')
                group.get_by_role('button', name='清空选择').click()
                self.assertEqual(self.stage.locator('g[data-series]').count(), 0)
                self.assertEqual(self.chart_frame(), frame)
                for label in ('低值','中值'):
                    group.get_by_role('checkbox', name=label).check()
                    self.assertEqual(self.chart_frame(), frame)
                self.assertEqual(center.get_attribute('d'), path)
                self.assertIn('已固定', self.dialog.locator('.zoom-read-position').inner_text())
                self.dialog.get_by_role('combobox', name='显示曲线').select_option(label='高值')
                self.assertEqual(self.chart_frame(), frame)
                self.assertEqual(self.stage.locator('g[data-series="高值"] .zoom-line').get_attribute('d'), '')
                group.get_by_role('button', name='全选', exact=True).click()
                self.assertEqual(self.chart_frame(), frame)
                self.assertEqual(center.get_attribute('d'), path)
                multi.click()
                self.assertEqual(self.chart_frame(), frame)
                self.dialog.get_by_role('button', name='复位').click()
                self.assertEqual(self.data_ranges(), list(map(float,initial['ranges'])))
                self.page.keyboard.press('Escape')

    def test_position_attachment_offers_measured_curve_and_fit_independently(self):
        from prod_report import write_thrust_positions
        work, _ = create_complete_report(self.root)
        position = dict(name='中间', target_mm=-8, position_mm=-8,
                        kt=dict(kt_N_per_A=3., intercept_N=0., r2=1., valid=True, reason=''),
                        levels=[dict(iq_set_A=x, iq_A=x, force_N=x*3, valid=True) for x in (0., 1., 2.)])
        write_thrust_positions(work.folder/'推力系数', [position])
        work.write_html()
        self.page.goto(work.report_path().as_uri())
        link = self.page.locator('a[download="曲线.png"]').first
        preview = link.locator('xpath=following-sibling::*[1]')
        self.assertEqual(preview.inner_text(), '查看曲线')
        self.open_data_chart(preview)
        self.dialog.get_by_role('combobox', name='显示曲线').select_option(label='中间拟合')
        self.assertEqual(self.stage.locator('g[data-series]').count(), 1)
        self.assertEqual(self.stage.locator('g[data-series]').get_attribute('data-series'), '中间拟合')
        self.page.mouse.move(*self.data_point(1., 3.))
        self.assertAlmostEqual(self.read_value(self.dialog.locator('.zoom-readouts tbody tr'), 1), 3, delta=.02)


if __name__ == '__main__':
    unittest.main()
