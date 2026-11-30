"""Display-only magnetic-scale deltas; never changes acquisition or motion."""
from collections import deque
import ctypes
from ctypes import wintypes
import math
import time
import tkinter as tk
from tkinter import font as tkfont


class ScaleDeltaTracker:
    """Compare fresh UI samples in one coordinate/connection scope."""
    def __init__(self):
        self.deltas = deque(maxlen=5)
        self.reset_baseline()

    def reset_baseline(self):
        self.previous = None
        self.scope = None
        self.sample_id = None

    def observe(self, value, *, scope=None, sample_id=None):
        try:
            value = float(value)
        except (TypeError, ValueError):
            self.reset_baseline()
            return None
        if not math.isfinite(value):
            self.reset_baseline()
            return None
        if scope != self.scope:
            self.reset_baseline()
            self.scope = scope
        if sample_id is not None and sample_id == self.sample_id:
            return None
        previous, self.previous = self.previous, value
        self.sample_id = sample_id
        if previous is None:
            return None
        delta = value - previous
        # Advance the baseline even when a large move is omitted. Round only
        # after checking the raw difference, so >1 mm never rounds into range.
        if abs(delta) > 1.0 + 1e-9:
            return None
        delta = round(delta, 3)
        if not delta:
            return None
        self.deltas.appendleft(delta)
        return delta


def delta_text(delta):
    return f'{delta:+.3f}'.rstrip('0').rstrip('.') + ' mm'


def faded_color(foreground, background, opacity):
    opacity = max(0., min(1., opacity))
    return '#' + ''.join(f'{round(int(background[i:i+2],16)*(1-opacity) + int(foreground[i:i+2],16)*opacity):02x}'
                        for i in (1, 3, 5))


class ScaleDeltaTrail(tk.Canvas):
    """Five unframed lines, newest first; older lines slide down and fade out."""
    def __init__(self, parent, *, anchor, background, font, positive, negative):
        self.owner = parent.winfo_toplevel()
        self.anchor = anchor
        # An owned transparent window floats over pages without taking any
        # space in their pack/grid layout. It is not desktop-always-on-top.
        self.overlay = tk.Toplevel(self.owner, takefocus=False)
        self.overlay.withdraw()
        self.overlay.overrideredirect(True)
        self.owner_attached = False
        self.overlay.configure(background=background)
        self.overlay.wm_attributes('-toolwindow', True, '-transparentcolor', background)
        self.trail_font = tkfont.Font(master=parent, font=font)
        self.line_height = self.trail_font.metrics('linespace') + 3
        self.trail_width = self.trail_font.measure('-0.999 mm') + 8
        super().__init__(self.overlay, width=self.trail_width, height=5*self.line_height,
                         background=background, highlightthickness=0, borderwidth=0,
                         takefocus=False)
        self.pack(fill='both', expand=True)
        self.background = background
        self.positive, self.negative = positive, negative
        self.tracker = ScaleDeltaTracker()
        self.sprites = []
        self.animation_id = None
        self.animation_time = time.monotonic()
        self.sync_id = None
        self.owner_bindings = []
        self.bind('<Destroy>', self._destroyed, add='+')
        self.overlay.bind('<Map>', self._overlay_mapped, add='+')
        for widget, event in ((self.owner, '<Configure>'), (self.owner, '<Map>'),
                              (self.owner, '<Unmap>'), (self.anchor, '<Configure>')):
            binding = widget.bind(event, self._owner_changed, add='+')
            self.owner_bindings.append((widget, event, binding))

    def _owner_changed(self, event):
        if event.widget in (self.owner, self.anchor) and self.sync_id is None:
            self.sync_id = self.after_idle(self._sync_position)

    def _overlay_mapped(self, event):
        if event.widget is self.overlay:
            self._make_passthrough()

    def _make_passthrough(self):
        # These flags apply only to our own popup. WS_EX_TRANSPARENT on a
        # layered window passes clicks through even the drawn text; NOACTIVATE
        # keeps it out of keyboard focus, and TOOLWINDOW keeps it off the taskbar.
        user32 = ctypes.WinDLL('user32', use_last_error=True)
        user32.GetParent.argtypes = [wintypes.HWND]
        user32.GetParent.restype = wintypes.HWND
        user32.GetWindowLongPtrW.argtypes = [wintypes.HWND, ctypes.c_int]
        user32.GetWindowLongPtrW.restype = ctypes.c_ssize_t
        user32.SetWindowLongPtrW.argtypes = [wintypes.HWND, ctypes.c_int, ctypes.c_ssize_t]
        user32.SetWindowLongPtrW.restype = ctypes.c_ssize_t
        user32.SetWindowPos.argtypes = [wintypes.HWND, wintypes.HWND, ctypes.c_int, ctypes.c_int,
                                       ctypes.c_int, ctypes.c_int, wintypes.UINT]
        user32.SetWindowPos.restype = wintypes.BOOL
        inner = self.overlay.winfo_id()
        self.native_hwnd = user32.GetParent(inner)
        if not self.native_hwnd:
            return  # Tk has not created the window-manager wrapper yet.
        # Windows may ignore Tk's transient owner for an override-redirect
        # window. Without a native owner, activating the main window covers
        # this still-mapped popup, including when navigating experiment pages.
        # Reapply after Map too, since Tk may replace the native wrapper.
        owner_hwnd = user32.GetParent(self.owner.winfo_id())
        if owner_hwnd and user32.GetWindowLongPtrW(self.native_hwnd, -8) != owner_hwnd:
            ctypes.set_last_error(0)
            previous = user32.SetWindowLongPtrW(self.native_hwnd, -8, owner_hwnd)
            if not previous and ctypes.get_last_error():
                raise ctypes.WinError(ctypes.get_last_error())
        style = user32.GetWindowLongPtrW(self.native_hwnd, -20)
        required = 0x00080000 | 0x00000020 | 0x08000000 | 0x00000080
        wanted = (style | required) & ~0x00040000
        if style != wanted:
            ctypes.set_last_error(0)
            previous = user32.SetWindowLongPtrW(self.native_hwnd, -20, wanted)
            if not previous and ctypes.get_last_error():
                raise ctypes.WinError(ctypes.get_last_error())
            if not user32.SetWindowPos(self.native_hwnd, None, 0, 0, 0, 0,
                                       0x0001 | 0x0002 | 0x0004 | 0x0010 | 0x0020):
                raise ctypes.WinError(ctypes.get_last_error())

    def _sync_position(self):
        self.sync_id = None
        if (not self.sprites or not self.owner.winfo_ismapped()
                or self.owner.state() in ('iconic', 'withdrawn')):
            self.overlay.withdraw()
            return
        if not self.owner_attached:
            # Attaching a transient to an as-yet-unmapped Tk owner can leave
            # the popup permanently unmapped on Windows. Attach after owner Map.
            self.overlay.transient(self.owner)
            self.owner_attached = True
        left, top = self.owner.winfo_rootx(), self.owner.winfo_rooty()
        x = min(self.anchor.winfo_rootx()+12, left+self.owner.winfo_width()-self.trail_width)
        y = self.anchor.winfo_rooty()+self.anchor.winfo_height()+2
        height = min(5*self.line_height, max(1, top+self.owner.winfo_height()-y))
        self.overlay.geometry(f'{self.trail_width}x{height}+{max(left,x)}+{y}')
        self._make_passthrough()
        if self.overlay.state() == 'withdrawn':
            self.overlay.deiconify()
            # Tk may replace its native wrapper while mapping for the first time.
            self._make_passthrough()

    def observe(self, value, *, scope=None, sample_id=None):
        delta = self.tracker.observe(value, scope=scope, sample_id=sample_id)
        if delta is None:
            return
        item = self.create_text(0, 0, anchor='nw', text=delta_text(delta),
                                font=self.trail_font, fill=self.positive if delta > 0 else self.negative)
        self.sprites.insert(0, dict(item=item, delta=delta, y=0., opacity=1.))
        # At most one outgoing line is needed, even during rapid UI updates.
        while len(self.sprites) > 6:
            self.delete(self.sprites.pop()['item'])
        if self.sync_id is None:
            self.sync_id = self.after_idle(self._sync_position)
        if self.animation_id is None:
            self.animation_time = time.monotonic()
            self.animation_id = self.after(25, self._animate)

    def _animate(self):
        self.animation_id = None
        now = time.monotonic()
        progress = 1. - math.exp(-max(0., now-self.animation_time)/.065)
        self.animation_time = now
        moving = False
        for index, sprite in enumerate(self.sprites):
            target_y = min(index, 5)*self.line_height
            target_opacity = (1., .90, .78, .65, .50)[index] if index < 5 else 0.
            sprite['y'] += (target_y-sprite['y'])*progress
            sprite['opacity'] += (target_opacity-sprite['opacity'])*progress
            if abs(sprite['y']-target_y) < .15:
                sprite['y'] = float(target_y)
            if abs(sprite['opacity']-target_opacity) < .005:
                sprite['opacity'] = target_opacity
            moving |= sprite['y'] != target_y or sprite['opacity'] != target_opacity
            color = self.positive if sprite['delta'] > 0 else self.negative
            self.coords(sprite['item'], 0, sprite['y'])
            self.itemconfigure(sprite['item'], fill=faded_color(color,self.background,sprite['opacity']))
        if len(self.sprites) > 5 and self.sprites[-1]['opacity'] == 0.:
            self.delete(self.sprites.pop()['item'])
        if moving:
            self.animation_id = self.after(25, self._animate)

    def _destroyed(self, event):
        if event.widget is not self:
            return
        for name in ('animation_id', 'sync_id'):
            timer = getattr(self, name)
            if timer is not None:
                self.after_cancel(timer)
                setattr(self, name, None)
        for widget, event_name, binding in self.owner_bindings:
            try:
                widget.unbind(event_name, binding)
            except tk.TclError:
                pass
        self.owner_bindings.clear()
