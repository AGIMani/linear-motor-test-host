"""Position coverage of individual force strokes and their measured repeat passes."""
from bisect import bisect_left, bisect_right
from collections import defaultdict
from statistics import fmean

from bench_current_retest import attempt, has_current, number


FORCE_PAIRING = 'same_direction_repeat_v1'
LEGS = ('forward', 'reverse')


def spatial_gap(config):
    return config['pair_gap_s'] * abs(config.get('actual_speed_mm_s', config['speed_mm_s']))


class Stroke:
    """Align a single acquisition in ruler coordinates, retaining every break."""
    def __init__(self, rows, config):
        grouped = defaultdict(list)
        segment = 0
        for row in rows:
            x = number(row.get('position_mm'))
            force = number(row.get('force_N'))
            if x is None or force is None:
                segment += 1
                continue
            absolute = number(row.get('absolute_position_mm'))
            if absolute is not None:
                expected = (absolute-config['scale_zero_absolute_mm'])*config['scale_coordinate_sign']
                if abs(expected-x) > 1e-6:
                    raise ValueError('推力采样的相对位置与磁栅零点不一致')
            current = number(row.get('current_A')) if has_current(row) else None
            grouped[x].append((force, current, segment))
        self.x = sorted(grouped)
        self.samples = []
        self.breaks = []
        self.gap_reasons = {}
        max_gap = spatial_gap(config)
        previous = set()
        for i, x in enumerate(self.x):
            forces, currents, segments = zip(*grouped[x])
            if i and (x-self.x[i-1] > max_gap+1e-8 or previous.isdisjoint(segments)):
                self.breaks.append(x)
                self.gap_reasons[x] = ('中间记录缺少可配对的力或磁栅位置' if previous.isdisjoint(segments)
                                       else '相邻实测位置间距超过配对上限')
            self.samples.append((fmean(forces), None if None in currents else fmean(currents)))
            previous = set(segments)

    def at(self, x):
        i = bisect_left(self.x, x)
        if i < len(self.x) and self.x[i] == x:
            return self.samples[i]
        if i == 0 or i == len(self.x) or self.x[i] in self.gap_reasons:
            return None
        a, b = self.samples[i-1:i+1]
        t = (x-self.x[i-1])/(self.x[i]-self.x[i-1])
        current = None if a[1] is None or b[1] is None else a[1]+t*(b[1]-a[1])
        return a[0]+t*(b[0]-a[0]), current

    def support(self, lo, hi):
        """Both boundaries and every point between them must belong to this pass."""
        if lo >= hi or self.at(lo) is None or self.at(hi) is None:
            return None
        if bisect_right(self.breaks, lo) != bisect_right(self.breaks, hi):
            return None
        middle = self.x[bisect_right(self.x, lo):bisect_left(self.x, hi)]
        if not middle:
            return None
        return middle, any(self.at(x)[1] is None for x in [lo, *middle, hi])


class CoveredLeg:
    """Prefer the primary force everywhere it is supported. Repair one interval with one pass."""
    def __init__(self, rows, config, angle, leg):
        passes = defaultdict(list)
        for row in rows:
            origin = row.get('source_run') or row.get('capture_part') or ''
            passes[attempt(row), origin].append(row)
        initial = [key for key in passes if key[0] == 0]
        if len(initial) > 1:
            raise ValueError('同一角度和方向包含多个初测行程')
        self.primary = Stroke(passes.pop(initial[0]) if initial else (), config)
        self.patches = []
        self.breaks = []
        self.intervals = []
        primary_x = self.primary.x
        positions = set(primary_x)
        gaps = [(primary_x[bisect_left(primary_x, x)-1], x) for x in self.primary.breaks]
        # Preserve the acquisition's sample-matching allowance at the ends.
        start, end = number(config.get('start_mm')), number(config.get('end_mm'))
        sample_tolerance = config.get('sample_position_tolerance_mm', config.get('arrival_mm'))
        edge_tol = max(spatial_gap(config), number(sample_tolerance) or 0.)
        if start is not None and end is not None:
            low, high = sorted((start, end))
            if not primary_x:
                gaps = [(low, high)]
            else:
                if primary_x[0]-low > edge_tol:
                    gaps.insert(0, (low, primary_x[0]))
                if high-primary_x[-1] > edge_tol:
                    gaps.append((primary_x[-1], high))
        donors = [(key, Stroke(batch, config)) for key, batch in sorted(passes.items())] if gaps else []
        for lo, hi in gaps:
            event = dict(command_deg=angle, leg=leg, lo_mm=lo, hi_mm=hi, attempt=None,
                         reason=self.primary.gap_reasons.get(hi, '本程实测位置未覆盖所需行程'))
            self.intervals.append(event)
            chosen = None
            for (retry, origin), donor in donors:
                if not donor.x:
                    continue
                left = max(lo, donor.x[0]) if not primary_x or lo < primary_x[0] else lo
                right = min(hi, donor.x[-1]) if not primary_x or hi > primary_x[-1] else hi
                if left-lo > edge_tol or hi-right > edge_tol:
                    continue
                support = donor.support(left, right)
                if support is None:
                    continue
                knots, missing_current = support
                if chosen is None or not missing_current:
                    chosen = donor, retry, origin, left, right, knots, missing_current
                if not missing_current:
                    break
            if chosen is None:
                self.breaks.append(hi)
                continue
            donor, retry, origin, left, right, knots, missing_current = chosen
            positions.update([left, *knots, right])
            self.patches.append((left, right, donor, retry))
            event.update(attempt=retry, source_run=origin, sample_count=len(knots), first_mm=knots[0],
                         last_mm=knots[-1], covered_lo_mm=left, covered_hi_mm=right, current_pending=missing_current)
        self.x = sorted(positions)

    def at(self, x):
        value = self.primary.at(x)
        retry = 0
        if value is None:
            for lo, hi, donor, retry in self.patches:
                if lo <= x <= hi:
                    value = donor.at(x)
                    break
            if value is None:
                return None
        return *value, bisect_right(self.breaks, x), retry


def force_coverage(rows, config, angles):
    groups = defaultdict(list)
    for row in rows:
        if row.get('kind') == 'excited':
            groups[row['command_deg'], row['leg']].append(row)
    legs = {(a, leg): CoveredLeg(groups[a, leg], config, a, leg) for a in angles for leg in LEGS}
    intervals = [event for stroke in legs.values() for event in stroke.intervals]
    return legs, intervals


def pending_force_angles(intervals):
    return {event['command_deg'] for event in intervals if event['attempt'] is None or event.get('current_pending')}
