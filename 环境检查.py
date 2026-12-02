"""Offline bundle checks; no CAN/serial open, motion, or firmware programming."""
from pathlib import Path
import importlib
import importlib.util
from importlib.machinery import SourceFileLoader
import json
import os
import struct
import subprocess
import sys
import tempfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
APP = ROOT/'应用'/'上位机-1109'
RUNTIME = ROOT/'runtime'
sys.path[:0] = [str(APP), str(APP/'tools')]
os.environ['TCL_LIBRARY'] = str(RUNTIME/'tcl'/'tcl8.6')
os.environ['TK_LIBRARY'] = str(RUNTIME/'tcl'/'tk8.6')
os.environ['MPLCONFIGDIR'] = str(ROOT/'缓存'/'matplotlib')
os.environ.pop('HCANBUS_DLL', None)


def require(condition, message):
    if not condition:raise RuntimeError(message)


def forbidden(*args, **kwargs):
    raise AssertionError('环境检查禁止连接硬件或发送运动/烧录指令')


def destroy(app):
    app.destroyed = True
    for token in app.tk.call('after', 'info'):app.after_cancel(token)
    app.destroy()


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work-dir', type=Path, help='离线检查的临时输出与缓存目录')
    options = parser.parse_args()
    if options.work_dir is not None:
        options.work_dir = options.work_dir.resolve()
        options.work_dir.mkdir(parents=True, exist_ok=True)
        os.environ['MPLCONFIGDIR'] = str(options.work_dir/'matplotlib')
    print('便携包环境检查（不连接任何硬件）', flush=True)
    require(struct.calcsize('P') == 8, '必须使用64位运行环境')
    require(Path(sys.executable).resolve().is_relative_to(RUNTIME),
            '请通过环境检查.bat运行，以使用包内Python')
    require(sys.flags.isolated and not __import__('site').ENABLE_USER_SITE,
            '运行环境未隔离，可能混入本机Python依赖')
    for entry in sys.path:
        if entry:require(Path(entry).resolve().is_relative_to(ROOT), '发现包外Python搜索路径：'+entry)
    print('通过：独立64位Python，搜索路径均在便携包内', flush=True)
    # A fresh process must resolve imports exactly as it does when the BAT starts the GUI.
    startup = subprocess.run(
        [sys.executable, '-B', '-X', 'utf8', str(APP/'生产上位机.pyw'), '--界面自检'],
        cwd=ROOT, capture_output=True, encoding='utf-8', timeout=60,
        creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),
    )
    require(startup.returncode == 0, '生产上位机入口启动失败\n' + startup.stderr)
    print('通过：独立进程从正式入口启动并构建界面', flush=True)
    for name in ('tkinter', 'serial', 'numpy', 'matplotlib', 'PIL', 'contourpy', 'cycler',
                 'fontTools', 'kiwisolver', 'packaging', 'pyparsing', 'dateutil', 'six'):
        module = importlib.import_module(name)
        require(Path(module.__file__).resolve().is_relative_to(RUNTIME), '组件来自包外：'+name)
    print('通过：Tk、串口、数值计算和绘图依赖完整', flush=True)
    import hcanbus_fd
    dll, dll_path = hcanbus_fd.get_hcanbus_dll()  # Load exports only; never scan/open a device.
    require(dll_path.is_relative_to(ROOT), 'CAN DLL来自包外')
    for name in ('CAN_ScanDevice', 'CAN_OpenDevice', 'CANFD_Init', 'CANFD_Transmit', 'CANFD_Receive'):
        require(hasattr(dll, name), 'CAN DLL缺少接口：'+name)
    print('通过：包内64位CAN DLL及其系统依赖可加载', flush=True)
    from prod_firmware import FirmwareCatalog, DEFAULT_OTA_APP, create_ota_request, _ota_bridge
    require(DEFAULT_OTA_APP == ROOT/'x64'/'LinearMotor_OTA.pyw', '自动烧录路径未指向包内工具')
    catalog = FirmwareCatalog()
    for kind in ('unified', 'original'):
        for image in catalog.images(kind):
            require(image.locally_valid, image.filename+'：'+(image.error or image.manifest_note))
            require(Path(image.path).is_relative_to(ROOT), '固件来自包外')
    with tempfile.TemporaryDirectory(prefix='portable_check_', dir=options.work_dir) as temporary:
        temp = Path(temporary)
        for kind in ('unified', 'original'):
            for small in (False, True):
                request = create_ota_request(kind, small=small, node=1 if small else 3,
                    channel='0', serial='环境检查', request_path=temp/f'{kind}_{small}'/'request.json')
                checked = _ota_bridge().load_request(request['request_path'])
                require(checked['request_id'] == request['request_id'], '烧录请求桥接校验失败')
        print('通过：8个固件文件、大小电机选择及4组A/B烧录请求', flush=True)
        # Exercise actual export dependencies, not just successful imports.
        import matplotlib
        matplotlib.use('Agg')
        from matplotlib import pyplot as plt
        fig, ax = plt.subplots()
        ax.plot([0, 1, 2], [0, 1, .5])
        fig.savefig(temp/'check.png')
        plt.close(fig)
        require((temp/'check.png').stat().st_size > 1000, '绘图导出失败')
        from prod_config import load_config
        from prod_app import ProductionApp
        with patch('prod_devices.CanLink.connect', forbidden), patch('prod_devices.BenchLink.connect', forbidden):
            app = ProductionApp(config=load_config()[0], simulate=True, results=temp/'results')
            app.withdraw()
            try:
                for page in app.pages:
                    app.show_page(page)
                    app.update_idletasks()
            finally:destroy(app)
        print('通过：生产上位机全部页面构建及图片导出', flush=True)
        loader = SourceFileLoader('_portable_ota_check', str(DEFAULT_OTA_APP))
        spec = importlib.util.spec_from_loader(loader.name, loader)
        ota = importlib.util.module_from_spec(spec)
        sys.modules[loader.name] = ota
        loader.exec_module(ota)
        with patch.object(ota.CanOtaApp, '_startup_can_hint'), patch.object(ota, 'check_can_runtime', forbidden):
            app = ota.CanOtaApp(temp/'unified_False'/'request.json')
            app.withdraw()
            try:
                app.update_idletasks()
                require('统一测试固件' in app.var_info.get(), 'OTA界面未识别统一测试固件请求')
            finally:destroy(app)
        child = subprocess.run([sys.executable, '-X', 'utf8', str(DEFAULT_OTA_APP), '--help'],
            cwd=DEFAULT_OTA_APP.parent, capture_output=True, text=True, encoding='utf-8',
            timeout=30, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        require(child.returncode == 0 and '--production-auto' in child.stdout,
                '自动烧录子进程无法启动：'+child.stderr)
        print('通过：独立OTA界面和包内Python子进程入口', flush=True)
    print('全部通过。未连接串口/CAN，未执行烧录或运动。', flush=True)
    return 0


if __name__ == '__main__':
    try:sys.exit(main())
    except Exception as exc:
        import traceback
        print('检查失败：'+str(exc), flush=True)
        traceback.print_exc()
        sys.exit(1)
