"""Measured throughput budget for 0.3 mm continuous sampling (no device writes)."""
from dataclasses import asdict
import csv
import hashlib
import json
import math
from pathlib import Path
import time

from prod_dynamic_speed import speed_limits, force_transport_limits

REPORT_PATH = Path(__file__).with_name('连续采样能力.json')
MARGIN = 2.0
MIN_COVERAGE = .90


def read_analysis_force_rows(raw_csv):
    """Use an archived speed review only for the exact capture it verified."""
    path = Path(raw_csv)
    with path.open(encoding='utf-8-sig', newline='') as handle:
        rows = list(csv.DictReader(handle))
    review_path = path.parent.parent/'力测点速度复核.json'
    if not review_path.is_file():
        return rows

    review = json.loads(review_path.read_text(encoding='utf-8-sig'))
    if (review['version'] != 1
            or hashlib.sha256(path.read_bytes()).hexdigest() != review['force_csv_sha256']
            or hashlib.sha256((path.parent/'raw_scale.csv').read_bytes()).hexdigest() != review['raw_scale_sha256']):
        raise ValueError('力测点速度复核与原始记录不一致，请重新核验该轮数据')
    config = json.loads((path.parent/'config.json').read_text(encoding='utf-8-sig'))['config']
    expected, tolerance = config['actual_speed_mm_s'], config['speed_tolerance']
    travel_sign = 1 if config['end_mm'] > config['start_mm'] else -1
    recovered = {item['point_index']: item['scale_cruise_velocity_mm_s'] for item in review['recovered']}
    for row in rows:
        index = int(row['point_index'])
        if index not in recovered:
            continue
        speed = recovered.pop(index)
        sign = travel_sign if row['direction'] == 'outbound' else -travel_sign
        if (row['direction'] not in ('outbound', 'return') or row['valid_pair'].lower() != 'false'
                or row['error_reason'] != '磁栅实测速度偏离设定速度，非确认匀速段'
                or row['fresh_force'].lower() != 'true' or row['force_samples'] != '1'
                or not math.isfinite(speed) or abs(sign*speed-expected) > expected*tolerance+1e-9):
            raise ValueError('速度复核引用了不符合条件的力测点')
        row.update(valid_pair='True', cruise='True', error_reason='',
                   scale_cruise_velocity_mm_s=str(speed), speed_validation_method=review['method'])
    if recovered:
        raise ValueError('速度复核引用了原始记录中不存在的力测点')
    return rows


def sensor_key(endpoints):
    return sorted([dict(role=e['role'], port=e['port'].upper(), baud=int(e['baud']),
                        address=int(e['address']), parity=e.get('parity', 'N'),
                        stopbits=e.get('stopbits', 1), period_s=e.get('period_s', .05))
                   for e in endpoints if e['role'] in ('scale', 'force')], key=lambda e:e['role'])


def capacity_report(endpoints, force_cycle_s, force_query_s, scale_gap_s, source):
    values = [*force_cycle_s, *force_query_s, *scale_gap_s]
    if (min(map(len, (force_cycle_s, force_query_s, scale_gap_s))) < 10
            or any(not math.isfinite(v) or v <= 0 for v in values)):
        raise ValueError('采样能力检测有效数据不足')
    force = next(e for e in endpoints if e['role'] == 'force')
    # Both the complete force/unit cycle and the position-detection + force
    # latency must fit a grid interval. Double the observed worst case to
    # reserve capacity for USB/OS jitter; still verify actual coverage later.
    budget = MARGIN * max(max(force_cycle_s), max(scale_gap_s)+max(force_query_s))
    maximum = min(.3/budget, force_transport_limits(force)['theoretical_speed_mm_s'])
    return dict(version=1, endpoints=sensor_key(endpoints), measured_at=time.strftime('%Y-%m-%d %H:%M:%S'),
                maximum_speed_mm_s=maximum, budget_s=budget, margin=MARGIN,
                force_cycle_max_s=max(force_cycle_s), force_query_max_s=max(force_query_s),
                scale_gap_max_s=max(scale_gap_s), source=source,
                force_reads=len(force_cycle_s), scale_intervals=len(scale_gap_s))


def load_report(endpoints, path=REPORT_PATH):
    try:
        report = json.loads(Path(path).read_text(encoding='utf-8-sig'))
        maximum = float(report['maximum_speed_mm_s'])
        if (report['version'] != 1 or report['endpoints'] != sensor_key(endpoints)
                or not math.isfinite(maximum) or maximum <= 0):
            return None
        return report
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save_report(report, path=REPORT_PATH):
    target = Path(path)
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(target)


def available_speed(mechanics, endpoints, report=None):
    bounds = speed_limits(mechanics)
    force = next((e for e in endpoints if e['role'] == 'force'), None)
    wire = force_transport_limits(force)
    if report is None:
        # No measured capacity: accept only the established low-speed default,
        # and require a fresh read-only preflight before any measurement motion.
        maximum = min(1.02, wire['theoretical_speed_mm_s']/MARGIN if wire else 1.02)
    else:
        maximum = float(report['maximum_speed_mm_s'])
    quantum = bounds['quantum_mm_s']
    return max(0., math.floor(min(maximum, bounds['maximum_mm_s'])/quantum+1e-9)*quantum)


def require_speed(selected, maximum):
    if max(selected['requested_mm_s'], selected['actual_mm_s']) > maximum+1e-9:
        raise ValueError(f"预设指令 {selected['actual_mm_s']:g} mm/s 超出本轮每 0.3 mm 采样的估算上限 "
                         f"{maximum:g} mm/s，请检查测力计与磁栅通信后重试。")


def measure_capacity(service, check, count=32):
    """Use existing serial owners while stationary; force and unit are fresh."""
    check()
    if service.motion_active:
        raise RuntimeError('请等待步进电机停稳后检测采样能力')
    errors = service.error_totals()
    scales, cycles, queries = [], [], []
    endpoints = [asdict(e) for e in service.endpoints]
    with service.scale_position_trigger(scales.append):
        for index in range(count+2):
            check()
            start = time.monotonic()
            future = service.read_force_now()
            deadline = start+1.
            while not future.done():
                check()
                if time.monotonic() >= deadline:
                    raise RuntimeError('采样能力检测：即时力读取超时')
                time.sleep(.002)
            value = future.result()
            if index >= 2:
                cycles.append(time.monotonic()-start)
                queries.append(value.receive_host_s-value.request_host_s)
    check()
    if service.error_totals() != errors:
        raise RuntimeError('采样能力检测期间发生通信错误，请检查连接后重试')
    gaps = [b.t-a.t for a,b in zip(scales, scales[1:])]
    return capacity_report(endpoints, cycles, queries, gaps, '本轮静止状态只读检测；每点力值及单位均重新读取')


def coverage(force_rows, expected, force_result, hall_result):
    from prod_analysis import located_force
    by_leg = {direction:sum(located_force(row)
                               for row in force_rows if row.get('direction') == direction)
              for direction in ('outbound', 'return')}
    pairs = int(force_result.get('counts', {}).get('paired', 0))
    # Normal non-overlapping end boundaries are intentionally not extrapolated.
    pair_denominator = max(1, expected-int(force_result.get('boundary_excluded_points', 0)))
    # The LUT's dense raw frame stream can contain many readings per force trigger.
    hall_count = hall_result.get('hall_recorded_points')
    if hall_count is None:
        saved_count = (hall_result.get('sampling_coverage') or {}).get('hall_recorded')
        hall_count = saved_count if saved_count is not None else len(hall_result.get('series', {}).get('position_mm', []))
    return coverage_from_counts(by_leg, expected, pairs, pair_denominator, hall_count)


def coverage_from_counts(by_leg, expected, pairs, pair_denominator, hall_count):
    planned = 2*expected
    okay = (expected > 0 and all(v/expected >= MIN_COVERAGE for v in by_leg.values())
            and pairs/pair_denominator >= MIN_COVERAGE
            and MIN_COVERAGE <= hall_count/max(1, planned) <= 1)
    return dict(sufficient=okay, minimum_fraction=MIN_COVERAGE, planned_per_leg=expected,
                force_valid_per_leg=by_leg, valid_pairs=pairs, pair_denominator=pair_denominator,
                hall_recorded=hall_count, hall_planned=planned)
