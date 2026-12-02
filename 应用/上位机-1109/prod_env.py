"""生产版独立运行路径；默认使用随目录交付的 tools。"""
from pathlib import Path
import sys
APP_DIR = Path(__file__).resolve().parent
CONFIG_PATH = APP_DIR / '生产配置.json'
RESULT_DIR = APP_DIR.parents[1] / '结果'
REQUIRED_MODULES = ('bench_stepper.py', 'bench_telemetry.py', 'bench_force_static.py', 'bench_rated_thrust.py',
                    'bench_hall_steps.py', 'bench_hall_position.py', 'bench_phase_pwm.py',
                    'bench_phase_hall.py', 'bench_phase_hall_fit.py', 'bench_phase_hall_plot.py',
                    'bench_phase_hall_positions.py', 'bench_hall_flash.py', 'bench_elec_scale.py',
                    'bench_force_angle.py', 'bench_force_angle_math.py', 'bench_force_angle_stream.py', 'hcanbus_fd.py')


def resolve_tools_dir(configured=None):
    folder = Path(configured) if configured else APP_DIR / 'tools'
    if not folder.is_absolute():
        folder = APP_DIR / folder
    missing = [name for name in REQUIRED_MODULES if not (folder/name).is_file()]
    if missing:
        raise RuntimeError('台架工具包不完整：' + str(folder) + '；缺少 ' + '、'.join(missing))
    return folder.resolve()


def ensure_tools_on_path(folder):
    value = str(folder)
    if value not in sys.path:
        sys.path.insert(0, value)


def result_root(configured=None):
    value = Path(configured) if configured else RESULT_DIR
    return (value if value.is_absolute() else APP_DIR/value).resolve()
