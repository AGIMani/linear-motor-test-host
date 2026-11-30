"""只读环境检查，不连接串口、不打开 CAN。"""
import importlib
from pathlib import Path
import sys

def main():
    print('Python:',sys.version.split()[0], '64 位' if sys.maxsize>2**32 else '32 位（需要 64 位）')
    errors=[]
    if sys.maxsize<=2**32:errors.append('请使用 64 位 Python')
    for name in ('tkinter','serial','numpy','matplotlib'):
        try:importlib.import_module(name);print(name,'OK')
        except Exception as exc:errors.append(f'{name}: {exc}')
    try:
        from prod_env import ensure_tools_on_path,resolve_tools_dir
        ensure_tools_on_path(resolve_tools_dir())
        for name in ('bench_stepper','bench_travel','bench_hall_steps','prod_app','prod_positioning'):
            importlib.import_module(name);print(name,'OK')
        import hcanbus_fd
        print('CAN DLL:',hcanbus_fd.resolve_hcanbus_dll())
    except Exception as exc:errors.append(str(exc))
    for error in errors:print('检查失败:',error)
    if errors:print('请核对 requirements.txt、tools 目录及 64 位 CAN DLL。')
    else:print('环境检查通过。本检查未连接任何硬件。')
    return bool(errors)

if __name__=='__main__':sys.exit(main())
