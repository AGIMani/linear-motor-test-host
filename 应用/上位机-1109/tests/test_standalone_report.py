"""Offline report portability checks; no devices or existing records are used."""
import base64
from html.parser import HTMLParser
import io
import json
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

from PIL import Image

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_report import CATEGORY, SUMMARY_DIR, Workpiece, _ReportAssets
from prod_recipes import LEGACY_TASKS, TASKS
from prod_sequence import ORDER


class References(HTMLParser):
    def __init__(self, document):
        super().__init__()
        self.images = []
        self.links = []
        self.external = []
        self.feed(document)

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'img':
            self.images.append(attrs)
        if tag == 'a':
            self.links.append(attrs)
        for name in ('src', 'href', 'srcset', 'data'):
            value = attrs.get(name, '')
            if value and not value.startswith(('data:', '#')):
                self.external.append((tag, name, value))


def payload(uri):
    header, encoded = uri.split(',', 1)
    assert header.startswith('data:') and header.endswith(';base64'), header
    return base64.b64decode(encoded, validate=True)


def png(color='red'):
    buffer = io.BytesIO()
    Image.new('RGB', (8, 6), color).save(buffer, format='PNG')
    return buffer.getvalue()


SVG = b'<svg xmlns="http://www.w3.org/2000/svg" width="80" height="60"><path d="M0 50 L40 20 L80 10" stroke="red"/></svg>'
RECIPE = dict(serial='portable', motor_size='中电机', motor_id=2,
              end_mm=-16.95, start_mm=0.)


def create_complete_report(root):
    workpiece = Workpiece(root, RECIPE)
    files = {}
    for task in ('hall', 'thrust', 'phase_hall', 'elec_alignment'):
        workpiece.data['measurements'][task] = dict(
            state='completed', folder=CATEGORY[task], quality_valid=True,
            result={'summary': task+' 曲线与结果'})
        files[CATEGORY[task]+'/结果.json'] = json.dumps(
            {'task': task, '说明': '保留原始数值', 'value': 1.234},
            ensure_ascii=False).encode('utf-8')
    workpiece.data['measurements']['phase_hall']['result']['measurement_mode'] = 'ccr_scan'
    record = workpiece.data['measurements']['elec_alignment']
    record['latest_round'] = '轮次_portability'
    record['result']['calibration_schema'] = 'scale_electrical_alignment_v1'
    alignment = '电角度标定/轮次_portability/'
    for relative in ('位置补偿表数据/测量曲线.png', '推力系数/测量曲线.png',
                     '电流影响霍尔/current_vs_hall_all.png',
                     '电流影响霍尔/position_001/current_vs_hall.png',
                     alignment+'电角度标定_磁栅.png',
                     alignment+'电角度标定_往返均值拟合.png'):
        files[relative] = png()
    for index in range(1, 9):
        files[f'推力系数/位置{index}/曲线.png'] = png('blue')
    files['位置补偿表数据/六参数.csv'] = '参数,数值\r\n直流分量,2219.5\r\n'.encode('utf-8-sig')
    files['电流影响霍尔/points.csv'] = '电流,霍尔\r\n1.25,2036\r\n'.encode('utf-8-sig')
    files[alignment+'电角度标定_往返均值拟合.svg'] = SVG
    for relative, content in files.items():
        path = workpiece.folder/relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    workpiece.write_html()
    return workpiece, files


class StandaloneReportTests(unittest.TestCase):

    def test_legacy_hall_record_opens_and_a_new_attempt_uses_the_table_folder(self):
        from prod_continue import _folder
        from prod_history import _archive_path
        with tempfile.TemporaryDirectory() as directory:
            workpiece, files = create_complete_report(Path(directory))
            current = '位置补偿表数据'
            old = '六参数数据'
            self.assertEqual(CATEGORY['hall'], current)
            (workpiece.folder/current).rename(workpiece.folder/old)
            workpiece.data['measurements']['hall']['folder'] = old
            workpiece.save()
            loaded = Workpiece.load(workpiece.folder, refresh=False)
            self.assertEqual(_folder(loaded, 'hall', loaded.data['measurements']['hall']).name, old)
            links = References(loaded.report_path().read_text(encoding='utf-8')).links
            csv_link = next(link for link in links if link.get('download') == '六参数.csv')
            self.assertEqual(payload(csv_link['href']), files[current+'/六参数.csv'])
            fresh = loaded.start('hall')
            self.assertEqual(fresh.name, current)
            self.assertEqual(loaded.data['measurements']['hall']['folder'], current)
            archived = loaded.data['measurement_history'][-1]['folder']
            archived_dir = _archive_path(loaded.folder, archived, 'hall')
            self.assertEqual((archived_dir/'六参数.csv').read_bytes(), files[current+'/六参数.csv'])

    def test_phase_pwm_report_uses_confirmed_readback_and_refreshes_on_retest(self):
        header = 'phase,target_ccr,ccr_pa0,ccr_pa1,ccr_pa22,ccr_pa25,ia_A,ib_A,ccr_confirmed,sample_count\n'
        lines = (
            'A,-1000,500,1500,0,0,-1,9,True,10\n'
            'A,0,0,0,0,0,0,9,True,10\n'
            'A,1000,1500,500,0,0,1,9,True,10\n'
            'A,1000,1500,500,0,0,3,9,True,10\n'
            'B,-1000,0,0,500,1500,9,-1.75,True,10\n'
            'B,0,0,0,0,0,9,0.25,True,10\n'
            'B,1000,0,0,1500,500,9,2.25,True,10\n'
            'A,1000,1500,500,0,0,9,9,False,10\n'
            'A,1000,500,1500,0,0,9,9,True,10\n'
            'B,1000,0,0,1500,500,9,nan,True,10\n'
            'B,1000,0,0,1500,500,9,9,True,0\n')
        job = SimpleNamespace(task='phase_hall', state='completed', error='',
                              result={'measurement_mode': 'ccr_scan'})
        with tempfile.TemporaryDirectory() as directory:
            workpiece = Workpiece(directory, RECIPE)
            folder = workpiece.start(job.task)
            (folder/'points.csv').write_text(header+lines, encoding='utf-8-sig')
            workpiece.complete(job)
            report = workpiece.report_path()
            refs = References(report.read_text(encoding='utf-8'))
            self.assertFalse(refs.external)
            self.assertEqual(len(refs.images), 1)
            with Image.open(io.BytesIO(payload(refs.images[0]['src']))) as img:
                self.assertEqual(img.format, 'PNG')
                img.verify()
            summary = next(link for link in refs.links if link['download'] == '汇总.json')
            fits = json.loads(payload(summary['href']))['measurements'][job.task]['parameters']['pwm_current_fits']
            self.assertEqual((fits['A']['points'], fits['A']['pwm_levels']), (4, 3))
            self.assertAlmostEqual(fits['A']['slope_A_per_CCR'], 17/11000)
            self.assertAlmostEqual(fits['A']['intercept_A'], 4/11)
            self.assertEqual(fits['B']['points'], 3)
            self.assertAlmostEqual(fits['B']['slope_A_per_CCR'], .002)
            self.assertAlmostEqual(fits['B']['intercept_A'], .25)
            self.assertAlmostEqual(fits['B']['r_squared'], 1.)
            self.assertAlmostEqual(fits['B']['rmse_A'], 0.)

            folder = workpiece.start(job.task)
            self.assertFalse(References(report.read_text(encoding='utf-8')).images)
            (folder/'points.csv').write_text(header+'A,0,0,0,0,0,.01,0,True,10\n', encoding='utf-8-sig')
            workpiece.complete(job)
            fits = json.loads((report.parent/'汇总.json').read_text(encoding='utf-8'))['measurements'][job.task]['parameters']['pwm_current_fits']
            self.assertIsNone(fits['A']['slope_A_per_CCR'])
            self.assertEqual(fits['A']['points'], 1)
            self.assertEqual(fits['B']['points'], 0)

    def test_all_four_experiments_survive_forwarding_only_the_html(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            workpiece, files = create_complete_report(root/'source')
            target = root/'仅转发网页'
            target.mkdir()
            forwarded = target/'测试报告.html'
            shutil.copy2(workpiece.report_path(), forwarded)
            self.assertEqual(list(target.iterdir()), [forwarded])
            document = forwarded.read_text(encoding='utf-8')
            legacy_titles = ('电角度标定（历史吸附法）', TASKS['hall'], LEGACY_TASKS['thrust'], TASKS['phase_hall'])
            headings = [document.index('<h2>'+title) for title in legacy_titles]
            self.assertEqual(headings, sorted(headings))
            refs = References(document)
            self.assertEqual(refs.external, [])
            self.assertEqual(len(refs.images), 6)
            for image in refs.images:
                self.assertTrue(image['src'].startswith('data:image/png;base64,'))
                with Image.open(io.BytesIO(payload(image['src']))) as decoded:
                    self.assertEqual(decoded.size, (8, 6))
                    decoded.verify()
            allowed = set(files.values()) | {(workpiece.folder/SUMMARY_DIR/'汇总.json').read_bytes()}
            for link in refs.links:
                self.assertTrue(link['download'])
                self.assertIn(payload(link['href']), allowed)
            self.assertEqual(sum(link['download']=='曲线.png' for link in refs.links), 8)
            csv_link = next(link for link in refs.links if link['download']=='六参数.csv')
            self.assertEqual(payload(csv_link['href']), files['位置补偿表数据/六参数.csv'])
            summary = next(link for link in refs.links if link['download']=='汇总.json')
            self.assertEqual(json.loads(payload(summary['href']))['serial'], 'portable')
            self.assertIn(SVG, [payload(link['href']) for link in refs.links])
            for relative, content in files.items():
                self.assertEqual((workpiece.folder/relative).read_bytes(), content)

    def test_legacy_layout_embeds_svg_and_result_json(self):
        with tempfile.TemporaryDirectory() as directory:
            workpiece = Workpiece(directory, RECIPE)
            workpiece.layout = 1
            for task in ('hall', 'thrust', 'phase_hall', 'elec_alignment', 'force'):
                folder = workpiece.folder/(task+'_legacy')
                folder.mkdir()
                (folder/'测量曲线.svg').write_bytes(SVG)
                (folder/'结果.json').write_text('{"原始结果": 3.5}', encoding='utf-8')
                workpiece.data['measurements'][task] = dict(
                    state='completed', folder=folder.name, result={}, quality_valid=True)
            workpiece.write_html()
            refs = References(workpiece.report_path().read_text(encoding='utf-8'))
            self.assertEqual(refs.external, [])
            self.assertEqual(len(refs.images), 5)
            self.assertEqual(len(refs.links), 5)
            for image in refs.images:
                self.assertTrue(image['src'].startswith('data:image/svg+xml;base64,'))
                self.assertEqual(payload(image['src']), SVG)
                ET.fromstring(payload(image['src']))
            for link in refs.links:
                self.assertEqual(json.loads(payload(link['href'])), {'原始结果': 3.5})

    def test_regeneration_refreshes_images_without_changing_forwarded_copy(self):
        with tempfile.TemporaryDirectory() as directory:
            workpiece, _ = create_complete_report(directory)
            first = workpiece.report_path().read_bytes()
            (workpiece.folder/'位置补偿表数据'/'测量曲线.png').write_bytes(png('green'))
            workpiece.write_html()
            current = References(workpiece.report_path().read_text(encoding='utf-8'))
            old = References(first.decode('utf-8'))
            # Electrical-angle plots now precede the Hall plot in the report.
            old_hall = next(image for image in old.images if image['alt']=='测量曲线')
            current_hall = next(image for image in current.images if image['alt']=='测量曲线')
            self.assertEqual(payload(old_hall['src']), png('red'))
            self.assertEqual(payload(current_hall['src']), png('green'))
            self.assertFalse(workpiece.report_path().with_suffix('.html.tmp').exists())

    def test_unfinished_report_has_no_broken_local_image_links(self):
        with tempfile.TemporaryDirectory() as directory:
            workpiece = Workpiece(directory, RECIPE, simulate=True)
            workpiece.data['measurements']['hall'] = dict(
                state='failed', folder=CATEGORY['hall'], result={}, error='未完成采集')
            workpiece.write_html()
            document = workpiece.report_path().read_text(encoding='utf-8')
            refs = References(document)
            self.assertEqual(refs.external, [])
            self.assertEqual(refs.images, [])
            self.assertEqual(len(refs.links), 1)
            self.assertIn('未完成采集', document)

    def test_chinese_download_names_and_labels_are_html_escaped(self):
        with tempfile.TemporaryDirectory() as directory:
            file = Path(directory)/"曲线 & '验证'.SVG"
            file.write_bytes(SVG)
            assets = _ReportAssets(directory)
            markup = assets.link(file.name, '<曲线 & 原图>')
            refs = References(markup)
            self.assertEqual(len(refs.links), 1)
            self.assertEqual(refs.links[0]['download'], file.name)
            self.assertEqual(payload(refs.links[0]['href']), SVG)
            self.assertIn('&lt;曲线 &amp; 原图&gt;', markup)


if __name__ == '__main__':
    unittest.main()
