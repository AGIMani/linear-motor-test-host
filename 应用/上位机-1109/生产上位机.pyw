"""生产测试上位机入口：双击运行。

参数：
  生产上位机.pyw                 正常模式（连接真实设备）
  生产上位机.pyw --模拟          模拟模式：不打开任何串口/CAN，用本地数据演示
  生产上位机.pyw --界面自检      只构建界面后退出（用于验证环境，不连接设备）
"""
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))


def _show_error(details: str) -> None:
    log = HERE / "启动错误.log"
    try:
        log.write_text(details, encoding="utf-8")
    except OSError:
        log = None
    try:
        import tkinter as tk
        from tkinter import messagebox
        root = tk.Tk()
        root.withdraw()
        messagebox.showerror("生产上位机启动失败",
                             details + (f"\n\n日志：{log}" if log else ""))
        root.destroy()
    except Exception:
        print(details, file=sys.stderr)


if __name__ == "__main__":
    try:
        from prod_app import main
        sys.exit(main(sys.argv[1:]))
    except SystemExit:
        raise
    except Exception:
        if '--界面自检' in sys.argv[1:] and sys.stderr is not None:
            traceback.print_exc()
        else:
            _show_error(traceback.format_exc())
        sys.exit(1)
