"""Match a missing vector current only to a new ADC reading on the same directed stroke."""
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict, deque
import csv
import json
import math

MAX_CURRENT_RETESTS = 2
CURRENT_FIELDS = ('current_A', 'theta_i_deg', 'alpha_A', 'beta_A', 'temperature_C')


def number(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def adc_timestamps(path):
    times = []
    previous = None
    with path.open(encoding='utf-8-sig', newline='') as stream:
        for frame in csv.DictReader(stream):
            if frame['sample_seq'] != previous:
                times.append(float(frame['t']))
                previous = frame['sample_seq']
    return times


def renewal_gap_evidence(raw, points, max_gap_s):
    """Identify repeated, unqueried writes to the same vector between real ADC updates."""
    gaps = Counter()
    try:
        times = adc_timestamps(raw/'raw_pwm.csv')
        commands = json.loads((raw/'commands.json').read_text(encoding='utf-8-sig'))['pwm']
        sent = [c for c in commands if c.get('status') == 'sent']
        command_times = [float(c['t']) for c in sent]
        for p in points:
            t = number(p.get('force_t'))
            if t is None:
                continue
            i = bisect_left(times, t)
            if 0 < i < len(times) and times[i-1] < t < times[i] and times[i]-times[i-1] > max_gap_s:
                gaps[p['command_deg'], p['leg'], times[i-1], times[i]] += 1
    except (OSError, ValueError, TypeError, KeyError, csv.Error):
        return []
    evidence = []
    for (angle, leg, start, end), affected in gaps.items():
        interval = sent[bisect_left(command_times, start):bisect_right(command_times, end)]
        for first, second in zip(interval, interval[1:]):
            if (first.get('command') == second.get('command') == 1 and
                    first.get('sequence') is not None and first['sequence'] == second.get('sequence') and
                    first.get('ccr') and first['ccr'] == second.get('ccr') and
                    'readback_query_hex' in first and not first['readback_query_hex']):
                evidence.append((angle, leg, 1000*(end-start), affected))
                break
    return evidence


def attempt(row):
    return int(row.get('current_attempt') or 0)


def has_current(row):
    return (number(row.get('current_A')) is not None and
            str(row.get('pwm_valid_pair', True)).lower() in ('true', '1'))


def resolve_currents(rows, tolerance):
    """Preserve original force/time; associate each independent donor at most once."""
    primary = [r for r in rows if not attempt(r)]
    missing = [r for r in primary if not has_current(r)]
    donors = defaultdict(list)
    for r in rows:
        x = number(r.get('position_mm'))
        if attempt(r) and x is not None and has_current(r):
            donors[r['scan_id'], r['command_deg'], r['leg']].append((x, r))
    candidates = defaultdict(list)
    readings = {}
    missing_by_leg = defaultdict(list)
    for r in missing:
        missing_by_leg[r['scan_id'], r['command_deg'], r['leg']].append(r)
    for key, originals in missing_by_leg.items():
        group = sorted(donors[key], key=lambda item: item[0])
        positions = [x for x, _ in group]
        for r in originals:
            x = number(r.get('position_mm'))
            if x is None:
                continue
            for i in range(bisect_left(positions, x-tolerance), bisect_right(positions, x+tolerance)):
                donor = group[i][1]
                donor_id = (donor.get('source_run', ''), attempt(donor), donor['point_index'])
                readings[donor_id] = donor
                candidates[r['point_index']].append((abs(x-positions[i]), donor_id))

    # A greedy nearest point can consume the only donor for its neighbour.
    # Reassign earlier matches along an alternating path to cover every feasible original.
    owners, assigned = {}, {}
    for edges in candidates.values():
        edges.sort()
    for start in sorted(candidates, key=lambda index: len(candidates[index])):
        queue = deque([start])
        visited, parent = {start}, {}
        found = None
        while queue and found is None:
            index = queue.popleft()
            for _, donor in candidates[index]:
                if donor in parent:
                    continue
                parent[donor] = index
                if donor not in owners:
                    found = donor
                    break
                owner = owners[donor]
                if owner not in visited:
                    visited.add(owner)
                    queue.append(owner)
        while found is not None:
            index = parent[found]
            previous = assigned.get(index)
            assigned[index], owners[found] = found, index
            found = previous
    matched = {index: readings[key] for index, key in assigned.items()}
    fixed, audit = [], []
    for r in primary:
        if has_current(r):
            fixed.append(r)
            continue
        d = matched.get(r['point_index'])
        record = {key: r.get(key) for key in ('scan_id','command_deg','leg','point_index','position_mm','force_N','force_t')}
        if r.get('capture_part'):
            record['capture_part'] = r['capture_part']
        record.update(reason=r.get('pwm_pair_error') or '未取得实测电流', pwm_gap_ms=number(r.get('pwm_gap_ms')),
                      status='已补测' if d else '待补测')
        if d:
            record.update(current_attempt=attempt(d), source_index=d['point_index'], source_run=d.get('source_run', ''), source_t=d.get('force_t'),
                          source_position_mm=d['position_mm'], current_A=d['current_A'],
                          position_error_mm=d['position_mm']-r['position_mm'])
            r = dict(r, **{k: d.get(k) for k in CURRENT_FIELDS}, pwm_valid_pair=True,
                     current_source_index=d['point_index'], current_source_attempt=attempt(d))
        fixed.append(r)
        audit.append(record)
    return fixed, dict(original_missing=len(missing), recovered=len(matched), pending=len(missing)-len(matched),
                       attempts=max((attempt(r) for r in rows), default=0), tolerance_mm=tolerance,
                       reasons=dict(Counter(r['reason'] for r in audit)), points=audit)


def position_tolerance(config):
    return min(.1, float(config.get('sample_position_tolerance_mm', config.get('arrival_mm', .1))))
