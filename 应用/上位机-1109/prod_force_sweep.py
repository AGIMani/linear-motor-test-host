"""A single production task owns three independent, resumable force round trips."""
import copy
import json
import math
from pathlib import Path
from uuid import uuid4

SPEEDS = (.5, 1., 3.)
REFERENCE = 1.
KEY = 'dynamic_force_speed_mm_s'
PLAN = '三档往返.json'
PASS = '本档结果.json'
REPEAT = '本档需重测.json'
CAPTION = '0.5 → 1 → 3 mm/s，各往返一次；霍尔位置补偿取自 1 mm/s 档'


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def pass_folder(root, speed):
    if speed not in SPEEDS:
        raise ValueError('三档记录的速度无效')
    # Keep the canonical Hall raw files where export, history and Flash expect them.
    return Path(root) if speed == REFERENCE else Path(root)/'分速度测量'/f'{speed:g}mm_s'


def pass_recipe(recipe, speed):
    value = copy.deepcopy(recipe)
    value['settings'][KEY] = speed
    return value


def saved_sweep_recipe(session, recipe):
    # The custom-speed entry is not a capture parameter of an automatic sweep.
    record = session.data.get('measurements', {}).get('hall') or {}
    root = Path(session.folder).resolve()
    folder = (root/record.get('folder', '')).resolve()
    return pass_recipe(recipe, REFERENCE) if folder.parent == root and (folder/PLAN).is_file() else recipe


def load_plan(root):
    plan = read(Path(root)/PLAN)
    done = plan['completed']
    if (plan.get('version') != 1 or plan.get('speeds_mm_s') != list(SPEEDS)
            or plan.get('hall_reference_speed_mm_s') != REFERENCE or not plan.get('run_id')
            or not isinstance(done, list) or len(done) > len(SPEEDS)
            or [item['requested_mm_s'] for item in done] != list(SPEEDS[:len(done)])):
        raise ValueError('三档往返记录不完整或档位顺序不一致，不能混合续测')
    for item in done:
        saved = read(pass_folder(root, item['requested_mm_s'])/PASS)
        if saved.get('run_id') != plan['run_id'] or saved.get('round_trip') != item:
            raise ValueError('已完成档位与本组三档记录不一致，不能混用旧结果')
    return plan


def resume_source(root):
    """Use the pending pass for point-level resume, or a completed pass for Flash evidence."""
    n = len(load_plan(root)['completed'])
    for speed in reversed(SPEEDS[:min(n+1, len(SPEEDS))]):
        path = pass_folder(root, speed)
        if (path/'原始数据/config.json').is_file() and not (path/REPEAT).exists():
            return path, speed
    return None


class PassJob:
    fixed_hall_speed = True

    def __init__(self, job, index, folder):
        self.engine, self.task, self.folder = job.engine, job.task, folder
        self.speed = SPEEDS[index]
        self.recipe = pass_recipe(job.recipe, self.speed)
        self.resume = job.resume and (folder/'原始数据/config.json').is_file()
        self.cancel, self.check, self.log, self.emit = job.cancel, job.check, job.log, job.emit
        self.fit_hall = self.speed == REFERENCE
        self.index, self._job = index, job
        self.label = f'第 {index+1}/3 轮 · {self.speed:g} mm/s'

    def status(self, message, current=0, total=0):
        self._job.status(f'{self.label} · {message}', self.index+(current/total if total else 0), len(SPEEDS))


def describe_pass(folder, speed, result):
    raw = read(folder/'原始数据/config.json')
    cfg = raw['config']
    from prod_dynamic_route import start_endpoint
    if (read(folder/'原始数据/result.json').get('state') != 'completed' or cfg.get('cycles') != 1
            or cfg.get('speed_mm_s') != speed or not math.isfinite(cfg['actual_speed_mm_s'])
            or cfg['actual_speed_mm_s'] <= 0 or cfg.get('acquisition_mode') != 'continuous_position_trigger'):
        raise ValueError('本档缺少完整往返或速度记录')
    cover = result['sampling_coverage']
    planned, counts = cover['planned_per_leg'], cover['force_valid_per_leg']
    minimum = cover['minimum_fraction']
    if (planned <= 0 or any(counts[d] / planned < minimum for d in ('outbound', 'return'))
            or cover['valid_pairs'] / cover['pair_denominator'] < minimum):
        raise ValueError(f"力采样不足：去程 {counts['outbound']}/{planned}、回程 {counts['return']}/{planned}、有效配对 {cover['valid_pairs']}/{cover['pair_denominator']}")
    if speed == REFERENCE and (not cover['sufficient'] or result.get('hall_fitted') is not True):
        raise ValueError(result.get('hall_fit_error') or '1 mm/s 档霍尔采样或位置标定不完整')
    force = result['force']
    context = dict(start=cfg['start_mm'], end=cfg['end_mm'], endpoint=start_endpoint(cfg),
        origin=raw.get('origin') or [cfg.get('scale_reference_mm'), cfg.get('coordinate_sign')],
        simulated=raw.get('simulated'), profile=raw.get('hall_position', {}).get('profile'),
        response=cfg.get('force_response'), zero=((raw.get('bus') or {}).get('force_zero') or {}).get('offset_N',0.))
    return dict(requested_mm_s=speed, actual_mm_s=cfg['actual_speed_mm_s'], planned_per_leg=planned,
                outbound=counts['outbound'], return_points=counts['return'], valid_pairs=cover['valid_pairs'],
                cogging_peak_to_peak_N=force['cogging_peak_to_peak_N'],
                friction_mean_abs_N=force['friction_mean_abs_N']), context


def run_sweep(job):
    from prod_calibration import PositionNodeError
    from prod_report import save_json
    root = job.folder
    if job.resume:
        plan = load_plan(root)
        # A saved reference pass may predate strict fine-node checks. Verify it
        # before any further motion or final export, including a report-only resume.
        if (root/PASS).is_file():
            saved = read(root/PASS)
            if saved['run_id'] != plan['run_id'] or saved['round_trip']['requested_mm_s'] != REFERENCE:
                raise ValueError('霍尔基准档记录不属于当前三档任务')
            raw = root/'原始数据'
            meta = read(raw/'config.json')
            if 'position_datum' in meta['config']:
                from prod_position_lut import check_outbound_nodes, recorded_prefix_uses_medians
                settings = pass_recipe(job.recipe, REFERENCE)['settings']
                repaired = check_outbound_nodes(raw, meta['config'], settings['passive_current_limit_counts'],
                                                simulated=meta.get('simulated', False))
                if repaired or recorded_prefix_uses_medians(saved.get('result') or {}):
                    # Resume may read a median-only table committed by an older application.
                    from prod_dynamic_sampling import read_analysis_force_rows
                    from prod_workflow import combined_result
                    rows = read_analysis_force_rows(raw/'force_points.csv')
                    result = combined_result(raw, settings, rows, saved['round_trip']['planned_per_leg'],
                                             meta['config'].get('arrival_mm', settings['hall_arrival_mm']))
                    describe_pass(root, REFERENCE, result)
                    saved['result'] = result
                    save_json(root/PASS, saved)
    else:
        plan = dict(version=1, run_id=uuid4().hex, speeds_mm_s=list(SPEEDS),
                    hall_reference_speed_mm_s=REFERENCE, completed=[])
        save_json(root/PLAN, plan)
    for i in range(len(plan['completed']), len(SPEEDS)):
        job.check()
        speed = SPEEDS[i]
        folder = pass_folder(root, speed)
        folder.mkdir(parents=True, exist_ok=True)
        # Only an already rejected capture is repeated; keep its evidence and all other speeds.
        if job.resume and (folder/REPEAT).is_file():
            archive = folder/'重测备份'/uuid4().hex
            archive.mkdir(parents=True)
            for name in ('原始数据', '测力响应设置.json', '采样能力检测.json', '定位', PASS, REPEAT):
                if (folder/name).exists():
                    (folder/name).rename(archive/name)
        child = PassJob(job, i, folder)
        job.emit('force_pass', dict(speed=speed, index=i+1))
        child.status('开始往返')
        job.log(child.label+' · 开始往返')
        # A crash after the per-speed commit but before the plan commit must not repeat motion.
        if job.resume and (folder/PASS).is_file():
            saved = read(folder/PASS)
            if saved.get('run_id') != plan['run_id'] or saved['round_trip']['requested_mm_s'] != speed:
                raise ValueError('本档记录不属于当前三档任务')
            item, context = saved['round_trip'], saved['context']
        else:
            try:
                result = job.engine.measure(child)
            except PositionNodeError:
                raise  # The parent restarts the whole experiment on fresh data.
            except Exception as exc:
                job.check()  # preserve the normal operator-stop state
                raise RuntimeError(f'{child.label}：{exc}') from exc
            job.check()
            try:
                item, context = describe_pass(folder, speed, result)
                if plan['completed'] and plan['context'] != context:
                    raise ValueError('工件零点、霍尔配置或测力响应与本组首档不一致')
            except (ValueError, KeyError, TypeError, OSError) as exc:
                save_json(folder/REPEAT, dict(reason=str(exc), run_id=plan['run_id']))
                raise ValueError(f'{child.label}：{exc}；已保留原始数据，继续时重测本档') from exc
            save_json(folder/PASS, dict(run_id=plan['run_id'], round_trip=item, context=context,
                                       result=result if child.fit_hall else {'force': result['force']}))
        plan['context'] = context
        plan['completed'].append(item)
        save_json(root/PLAN, plan)
        job.log(child.label+' · 往返完成，数据已保存')
    job.check()
    result = read(pass_folder(root, REFERENCE)/PASS)['result']
    result['speed_sweep'] = dict(run_id=plan['run_id'], runs=plan['completed'],
                                 hall_reference_speed_mm_s=REFERENCE,
                                 hall_actual_speed_mm_s=plan['completed'][1]['actual_mm_s'])
    result['summary'] = '已完成三档往返：'+CAPTION+'。\n'+result['summary']
    return result


def verify_exports(folder, result):
    """The sequence may advance only on this group's three committed force curves and 1 mm/s fit."""
    from prod_force_speed_comparison import RELATIVE_PNG, ROUNDTRIP_RELATIVE_PNG
    root = Path(folder)
    plan = load_plan(root)
    sweep = result['speed_sweep']
    if (len(plan['completed']) != len(SPEEDS) or sweep.get('run_id') != plan['run_id']
            or sweep.get('runs') != plan['completed'] or sweep.get('hall_reference_speed_mm_s') != REFERENCE
            or sweep.get('hall_actual_speed_mm_s') != plan['completed'][1]['actual_mm_s']):
        raise ValueError('三档未全部完成或霍尔来源不符')
    for item in plan['completed']:
        capture = pass_folder(root, item['requested_mm_s'])/'原始数据'
        config = read(capture/'config.json')['config']
        if (read(capture/'result.json').get('state') != 'completed'
                or config.get('speed_mm_s') != item['requested_mm_s'] or config.get('cycles') != 1
                or config.get('actual_speed_mm_s') != item['actual_mm_s']
                or not (capture/'force_points.csv').stat().st_size):
            raise ValueError('缺少本档往返采集记录：'+str(item['requested_mm_s'])+' mm/s')
    ref = read(pass_folder(root, REFERENCE)/PASS)['result']
    if (ref.get('position_lut') != result.get('position_lut') or
            ref.get('firmware_coefficients') != result.get('firmware_coefficients')):
        raise ValueError('报告位置补偿与 1 mm/s 档原始拟合不一致')
    for relative in (RELATIVE_PNG, ROUNDTRIP_RELATIVE_PNG):
        chart = root.parent/relative
        runs = read(chart.with_suffix('.json'))['runs']
        if (len(runs) != len(SPEEDS) or not chart.is_file() or chart.stat().st_size == 0
                or not chart.with_suffix('.csv').is_file() or any(
                    r.get('requested_mm_s') != speed or r.get('sweep_id') != plan['run_id']
                    or r.get('actual_mm_s') != item['actual_mm_s']
                    or (root.parent/r['source']).resolve() != pass_folder(root, speed).resolve()
                    for r, speed, item in zip(runs, SPEEDS, plan['completed']))):
            raise ValueError('多速度对比图未包含本轮全部三档：'+chart.name)
