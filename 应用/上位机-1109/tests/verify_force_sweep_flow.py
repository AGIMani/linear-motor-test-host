"""Run the real one-click UI on the virtual bench; keep its report outside production records."""
import copy
import csv
import os
import tempfile
import sys
import time
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
runtime = APP.parents[1]/'runtime'
if Path(sys.executable).parent.resolve() == runtime.resolve():
    os.environ.setdefault('TCL_LIBRARY', str(runtime/'tcl/tcl8.6'))
    os.environ.setdefault('TK_LIBRARY', str(runtime/'tcl/tk8.6'))
from prod_app import ProductionApp
from prod_config import load_config
from prod_force_sweep import PASS, PLAN, REFERENCE, read
from prod_sequence import ORDER, result_ready
from prod_vector_scan import ANGLES, VECTOR_ANGLE_WAIT_S
from prod_report import save_json


def verify(output=None, *, fast=False):
    output = Path(output).resolve() if output else Path(tempfile.mkdtemp(prefix='production_three_tests_'))
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise ValueError('验证输出目录须为空，以免复用旧的工件数据')
    os.environ.setdefault('MPLCONFIGDIR', str(output/'matplotlib'))
    print('模拟验证输出目录', output, flush=True)
    app = ProductionApp(config=copy.deepcopy(load_config()[0]), simulate=True, results=output)
    app.withdraw()
    events, workers, failures = [], [], []
    def log(*values):
        print(*values, flush=True);events.append(list(values))
    def until_complete():
        deadline = time.monotonic()+300 + (0 if fast else (len(ANGLES)-1)*VECTOR_ANGLE_WAIT_S)
        while time.monotonic() < deadline:
            app.update()
            for worker in (app.job, app.phase_job):
                if worker is not None and worker not in workers:
                    workers.append(worker)
                    log('开始测量', worker.task)
                    if worker.task == 'elec_alignment':
                        hf = app.session.folder/'位置补偿表数据'
                        ready, issue = result_ready('hall', read(hf/'结果.json'), hf)
                        assert ready, issue
                        assert not (hf/PLAN).exists()
            if failures or app.sequence.phase in ('error','cancelled') or app.fault_latched:
                raise AssertionError((failures,app.sequence_status.get(),app.live.get()))
            if app.sequence.phase == 'completed' and not app.busy:
                return
            time.sleep(.008)
        raise RuntimeError((app.sequence.current,app.sequence.phase,app.sequence_status.get(),app.live.get()))
    try:
        with ExitStack() as stack:
            for name in ('prod_devices.BenchLink.connect','prod_devices.CanLink.connect','bench_stepper.MotionBench.start','prod_app.save_config'):
                stack.enter_context(patch(name,side_effect=AssertionError('模拟不能访问实物或写生产配置')))
            for name in ('showinfo','showerror','showwarning','askyesno','askokcancel'):
                stack.enter_context(patch('tkinter.messagebox.'+name,side_effect=lambda *a,**k:failures.append(a)))
            if fast:
                stack.enter_context(patch('prod_vector_scan._wait_simulated_angle'))
                stack.enter_context(patch('prod_app.SimPhaseHallJob._wait_before_position_measurement',
                                          return_value=None))
            app.report_callback_exception=lambda typ,err,tb:failures.append(str(err))
            app.update()
            app.serial.set('三项一键模拟')
            app.workpiece_ready.set(True)
            assert not app.bench_connected() and not app.motor_connected() and not app.zero_ready
            assert app.hall_setup_pending is None and not getattr(app.engine, 'hall_parameters', {})
            real_measure=app.engine.measure
            def measure(job):
                if job.task=='hall':log('往返设定 mm/s',job.recipe['settings']['dynamic_force_speed_mm_s'])
                return real_measure(job)
            stack.enter_context(patch.object(app.engine,'measure',side_effect=measure))
            app.sequence_start_button.invoke()
            until_complete()
            assert list(app.sequence.states)==list(ORDER) and all(v=='done' for v in app.sequence.states.values())
            assert [e[1] for e in events if e[0]=='往返设定 mm/s'] == [REFERENCE]
            assert list(ORDER) == ['hall', 'elec_alignment', 'phase_hall']
            assert [w.task for w in workers]==list(ORDER) and all(w.state=='completed' for w in workers)
            assert app.zero_ready and app.hall_setup_pending and app.hall_flash_success.get()
            root = app.session.folder
            hf = root/'位置补偿表数据'
            result = read(hf/'结果.json')
            assert 'speed_sweep' not in result
            assert not any((hf/name).exists() for name in (PLAN, PASS, '分速度测量'))
            config = read(hf/'原始数据/config.json')['config']
            assert config['speed_mm_s'] == REFERENCE and config['cycles'] == 1
            with (hf/'原始数据/force_points.csv').open(encoding='utf-8-sig') as handle:
                rows = list(csv.DictReader(handle))
            legs = Counter(r['direction'] for r in rows)
            assert legs['outbound'] == legs['return'] == config['planned_points']//2
            assert len(rows) == config['planned_points']
            assert all(r['force_samples']=='1' and r['stationary']=='False' and r['valid_pair']=='True' for r in rows)
            stats = [(REFERENCE, config['actual_speed_mm_s'], dict(legs))]
            params = read(root/'重要数据汇总/汇总.json')['measurements']['hall']['parameters']
            from prod_position_lut import valid_table
            assert result['hall_fitted'] and valid_table(result['position_lut'])
            assert result['position_lut'] == params['position_lut']
            assert params['requested_speed_mm_s'] == REFERENCE
            report_path = app.session.report_path()
            assert report_path.is_file()
            from prod_force_acceptance import REPORT_ANCHOR
            html = report_path.read_text(encoding='utf-8')
            assert f'id="{REPORT_ANCHOR}"' in html and '0.1 mm 位置补偿表' in html
            assert params['force_acceptance']['runs']
            measurements = app.session.data['measurements']
            assert 'thrust' not in measurements
            vector = measurements['elec_alignment']
            scan = vector['result']
            vector_folder = root/vector['folder']
            ready, issue = result_ready('elec_alignment', scan, vector_folder)
            meta = scan['force_compensation']
            assert meta['state'] == 'applied' and meta['speed_mm_s'] == REFERENCE
            assert 'sweep_id' not in meta and meta['source'] == '位置补偿表数据/结果.json'
            assert meta['valid_samples'] > 0 and (vector_folder/'校正扫描力.csv').stat().st_size > 100
            assert len(read(vector_folder/'结果.json')['thrust_points']) == 8
            assert ready, issue
            assert scan['fit']['valid'] and scan['quality_valid'] and scan['thrust_fit']['valid']
            assert len(scan['complete_scans']) == 16 and len(scan['thrust_points']) == 8
            for point in scan['thrust_points']:
                assert point['opposite_deg'] == (point['command_deg'] + 180) % 360
                force_difference = abs(point['peak_force_N'] - point['opposite_force_N'])
                expected_kt = force_difference / (2 * point['mean_current_A'])
                assert abs(point['kt_N_per_A'] - expected_kt) < 1e-9
            phase=app.session.data['measurements']['phase_hall'];assert phase['result'].get('fits_generated')
            log('已完成', str(report_path));log('本档去回程点数',stats)
            save_json(output/'验证结果.json',dict(simulated=True,sequence=app.sequence.states,events=events,
                speed_samples=stats,hall_reference_speed_mm_s=REFERENCE,thrust_positions=len(scan['thrust_points']),
                vector_legs=len(scan['complete_scans']), angle_period_mm=scan['fit']['electrical_period_mm'],
                position_lut=params['position_lut'],report=str(report_path)))
    finally:
        app.destroyed=True
        for w in (app.job,app.alignment_job,app.phase_job):
            if w and w.is_alive():
                w.request_stop();(w.thread if hasattr(w,'thread') else w).join(5.)
        app.destroy()

if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description='在模拟台架上点击一键全部测量并核验三项结果')
    parser.add_argument('output', nargs='?', help='新的或空的验证输出目录；默认使用临时目录')
    parser.add_argument('--fast', action='store_true', help='跳过模拟电角度切换与电流霍尔换位的等待时间')
    args = parser.parse_args()
    verify(args.output, fast=args.fast)
