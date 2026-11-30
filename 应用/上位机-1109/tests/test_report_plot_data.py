"""A report replot retains the plotted measurements, their units and real gaps."""
import json
from pathlib import Path
import sys
import unittest

from matplotlib.figure import Figure

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from prod_report_plot_data import figure_model, plot_binding


class ReportPlotDataTests(unittest.TestCase):
    def test_series_are_in_axis_units_with_gaps_and_annotations(self):
        fig = Figure()
        a, b = fig.subplots(1, 2, sharey=True)
        a.set(xlabel='位置 / mm', ylabel='原始 ADC / counts')
        a.plot([0, 1, 2, 3], [23, 24, float('nan'), 24.125], '--',
               label='去程', gid='speed_1.0_outbound_corrected')
        a.axhline(27, color='red', label='参考线')
        b.set_title('B 相', loc='left')
        b.scatter([1, 3], [28.125, 36.25], marker='v', label='回程实测')
        b.annotate('135°', (1, 28.125), xytext=(2, 3), textcoords='offset points')
        left, right = figure_model(fig)['panels']
        self.assertEqual(right['title'], 'B 相')
        self.assertEqual((left['xUnit'], right['yUnit']), ('mm', 'counts'))
        forward, baseline = left['traces']
        self.assertEqual(forward['speed'], 1.)
        self.assertTrue(forward['dashed'])
        self.assertEqual(forward['points'], [[0., 23., False], [1., 24., True], [3., 24.125, False]])
        self.assertEqual([pt[0] for pt in baseline['points']], list(a.get_xlim()))
        self.assertEqual(right['traces'][0]['points'], [[1., 28.125, False, '135°'], [3., 36.25, False]])
        self.assertEqual(right['traces'][0]['marker'], 'triangle-down')

    def test_errorbars_and_offline_html(self):
        fig = Figure()
        ax = fig.subplots()
        ax.errorbar([0, 1], [3, 4], yerr=[.1, .3], capsize=3, fmt='o',
                    label='</script>实测')
        panel, = figure_model(fig)['panels']
        centers, errors = panel['traces']
        self.assertEqual(centers['label'], '</script>实测')
        self.assertEqual(centers['points'][1], [1., 4., False])
        self.assertEqual(errors['points'], [[0., 2.9, False], [0., 3.1, True],
                                           [1., 3.7, False], [1., 4.3, True]])
        attr, tag = plot_binding({'panels': [panel]}, '电流')
        self.assertIn(attr.split('"')[1], tag)
        self.assertEqual(tag.count('</script>'), 1)
        content = json.loads(tag.split('>', 1)[1].removesuffix('</script>'))
        self.assertEqual(content['panels'][0]['traces'][0]['label'], centers['label'])


if __name__ == '__main__':
    unittest.main()
