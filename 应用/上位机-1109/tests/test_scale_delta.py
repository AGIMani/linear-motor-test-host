"""Offline checks for the display-only scale delta trail; no device connections."""
import ctypes
from ctypes import wintypes
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from prod_scale_delta import ScaleDeltaTracker, delta_text


class DeltaTests(unittest.TestCase):
    def test_latest_first_signed_and_only_five(self):
        tracker = ScaleDeltaTracker()
        tracker.observe(100.)
        for value in (100.05, 100.03, 100.04, 100.07, 100.03, 100.05):
            tracker.observe(value)
        self.assertEqual(list(tracker.deltas), [.02, -.04, .03, .01, -.02])
        self.assertEqual(delta_text(.05), '+0.05 mm')
        self.assertEqual(delta_text(-.001), '-0.001 mm')

    def test_one_mm_boundary_and_big_move_updates_baseline(self):
        tracker = ScaleDeltaTracker()
        tracker.observe(0.)
        self.assertEqual(tracker.observe(1.), 1.)
        self.assertEqual(tracker.observe(0.), -1.)
        self.assertIsNone(tracker.observe(1.0001))
        self.assertEqual(tracker.observe(1.0501), .05)
        self.assertIsNone(tracker.observe(-20.))
        self.assertEqual(tracker.observe(-20.05), -.05)

    def test_stationary_and_duplicate_samples_do_not_add_lines(self):
        tracker = ScaleDeltaTracker()
        tracker.observe(1., sample_id=1)
        tracker.observe(1.05, sample_id=2)
        for _ in range(10):
            tracker.observe(1.05, sample_id=2)
        tracker.observe(1.05, sample_id=3)
        self.assertEqual(list(tracker.deltas), [.05])

    def test_invalid_reading_breaks_comparison(self):
        for invalid in (None, math.nan, math.inf, 'bad'):
            tracker = ScaleDeltaTracker()
            tracker.observe(1.)
            tracker.observe(invalid)
            self.assertIsNone(tracker.observe(1.05))
            self.assertEqual(tracker.observe(1.1), .05)

    def test_zero_and_connection_changes_are_not_movement(self):
        tracker = ScaleDeltaTracker()
        tracker.observe(.3, scope=('connection1', 'absolute'))
        self.assertIsNone(tracker.observe(0., scope=('connection1', 'relative')))
        self.assertEqual(tracker.observe(.05, scope=('connection1', 'relative')), .05)
        self.assertIsNone(tracker.observe(.1, scope=('connection2', 'relative')))
        self.assertEqual(list(tracker.deltas), [.05])


class ApplicationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix='scale_delta_')
        os.environ['MPLCONFIGDIR'] = str(Path(cls.temp.name)/'matplotlib')
        root = APP.parents[1]
        os.environ['TCL_LIBRARY'] = str(root/'runtime/tcl/tcl8.6')
        os.environ['TK_LIBRARY'] = str(root/'runtime/tcl/tk8.6')
        from prod_app import ProductionApp
        cls.app_type = ProductionApp

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_real_display_rejects_bad_feedback_and_rebases(self):
        tracker = ScaleDeltaTracker()
        harness = NS(bench=NS(running=True, service=object(), connected_at=10.),
                     zero_ready=True, scale_delta_trail=tracker)
        def feed(value, seq, *, t=None, accepted=True, pending=False, errors=None, reference=100.):
            sample = NS(value=value, absolute_mm=100.+value, reference_mm=reference,
                        coordinate_sign=1, seq=seq, t=seq if t is None else t,
                        accepted=accepted, pending=pending)
            self.app_type._refresh_scale_delta(harness, sample, errors or {}, float(seq))
        feed(0., 1); feed(.05, 2); feed(.05, 2)
        self.assertEqual(list(tracker.deltas), [.05])
        feed(.10, 3, accepted=False); feed(.15, 4)
        feed(.20, 5, pending=True); feed(.25, 6)
        feed(.30, 7, t=4.); feed(.35, 8)
        feed(.40, 9, t=10.); feed(.45, 10)
        feed(.50, 11, errors={'scale':'read error'}); feed(.55, 12)
        feed(0., 13, reference=100.55)
        self.assertEqual(list(tracker.deltas), [.05])
        harness.bench.running = False; feed(.05, 14)
        harness.bench.running = True; feed(.10, 15)
        self.assertEqual(list(tracker.deltas), [.05])
        feed(.15, 16)
        self.assertEqual(list(tracker.deltas), [.05, .05])

    def test_unframed_global_trail_simulation_layout_and_fade(self):
        app = self.app_type(simulate=True, results=Path(self.temp.name)/'results')
        try:
            # Only this isolated test window is constructed, off-screen.
            app.geometry('1360x900+5000+5000')
            for timer in app.tk.call('after', 'info'):
                app.after_cancel(timer)
            app.update_idletasks()
            app.positioning.connected = True
            app.positioning.reference_mm = None
            app.positioning.absolute_mm = 100.
            app._refresh_devices()
            for value in (100.05,100.03,100.04,100.07,100.03,100.05):
                app.positioning.absolute_mm = value
                app._refresh_devices()
            trail = app.scale_delta_trail
            self.assertEqual(list(trail.tracker.deltas), [.02,-.04,.03,.01,-.02])
            self.assertEqual(trail.itemcget(trail.sprites[0]['item'],'text'), '+0.02 mm')
            self.assertEqual(trail.winfo_class(), 'Canvas')
            self.assertEqual(int(trail.cget('highlightthickness')), 0)
            self.assertEqual(int(trail.cget('borderwidth')), 0)
            # Deterministically finish the slide/fade without sleeping.
            if trail.animation_id:
                trail.after_cancel(trail.animation_id); trail.animation_id = None
            trail.animation_time = time.monotonic()-5.
            trail._animate()
            self.assertEqual(len(trail.sprites), 5)
            self.assertEqual(len(trail.find_all()), 5)
            self.assertEqual([s['opacity'] for s in trail.sprites], [1.,.90,.78,.65,.50])
            self.assertNotEqual(trail.itemcget(trail.sprites[0]['item'],'fill'),
                                trail.itemcget(trail.sprites[-1]['item'],'fill'))
            user32 = ctypes.WinDLL('user32', use_last_error=True)
            user32.GetParent.argtypes = [wintypes.HWND]
            user32.GetParent.restype = wintypes.HWND
            user32.GetWindow.argtypes = [wintypes.HWND, wintypes.UINT]
            user32.GetWindow.restype = wintypes.HWND
            def assert_above_owner():
                owner = user32.GetParent(app.winfo_id())
                self.assertEqual(user32.GetWindow(trail.native_hwnd, 4), owner)
                # Mapped widgets may still be hidden behind the main window.
                # Check native Z order after raising the main window, as when
                # clicking its navigation or returning from another app.
                above = set()
                hwnd = user32.GetWindow(owner, 3)
                while hwnd and hwnd not in above:
                    above.add(hwnd)
                    hwnd = user32.GetWindow(hwnd, 3)
                self.assertIn(trail.native_hwnd, above)
            for width,height in ((1360,900),(1700,980),(1100,740)):
                app.geometry(f'{width}x{height}+5000+5000')
                from prod_sequence import ORDER
                for page in ('setup','sequence',*ORDER,'records'):
                    app.show_page(page); app.lift(); app.update()
                    self.assertTrue(trail.winfo_ismapped(), (width, height, page, app.state(), trail.overlay.state(), trail.sync_id))
                    assert_above_owner()
                    card_bottom = app.position_card.winfo_rooty()+app.position_card.winfo_height()
                    # The content starts immediately below the original header,
                    # while the text itself overlaps the content as a floating layer.
                    self.assertLess(app.sidebar.winfo_rooty()-card_bottom, 20)
                    self.assertGreater(trail.winfo_rooty()+trail.winfo_height(), app.sidebar.winfo_rooty())
                    self.assertEqual(app.position_card.master.grid_size()[1], 1)
                    self.assertEqual(trail.master, trail.overlay)
                    self.assertAlmostEqual(trail.winfo_rooty(), card_bottom+2, delta=2)
                    self.assertGreaterEqual(trail.winfo_width(), trail.trail_font.measure('-0.999 mm'))
            self.assertEqual(trail.trail_font.actual('size'), 17)
            self.assertEqual(trail.trail_font.actual('weight'), 'bold')
            self.assertEqual(trail.positive, '#ff1744')
            self.assertEqual(trail.negative, '#00a63c')
            self.assertEqual(str(trail.overlay.wm_attributes('-transparentcolor')), trail.background)
            user32.GetWindowLongPtrW.argtypes = [wintypes.HWND, ctypes.c_int]
            user32.GetWindowLongPtrW.restype = ctypes.c_ssize_t
            style = user32.GetWindowLongPtrW(trail.native_hwnd, -20)
            for flag in (0x00080000, 0x00000020, 0x08000000, 0x00000080):
                self.assertTrue(style & flag)
            self.assertFalse(style & 0x00000008)  # not desktop-always-on-top
            self.assertFalse(style & 0x00040000)  # no separate taskbar app
            app.withdraw(); app.update()
            self.assertEqual(trail.overlay.state(), 'withdrawn')
            app.deiconify(); app.update()
            self.assertTrue(trail.winfo_ismapped())
            assert_above_owner()
            app.positioning.connected = False; app._refresh_devices()
            app.positioning.connected = True
            app.positioning.absolute_mm = 100.1; app._refresh_devices()
            self.assertEqual(list(trail.tracker.deltas), [.02,-.04,.03,.01,-.02])
        finally:
            for timer in app.tk.call('after','info'):
                app.after_cancel(timer)
            app.destroy()


if __name__ == '__main__':
    unittest.main(verbosity=2)
