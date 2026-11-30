"""只读 RS485 压力测试：按生产轮询节奏读三台设备，不发任何写命令。

用途：在不跑采集任务时测 CRC/超时的发生率，并把失败帧的请求/已收字节留档，
用于区分“链路本身低频出错”与“某个页面/动作才触发”。

运行前必须关闭生产上位机（COM 口只能有一个占用者）。
功率电源状态、电机使能状态请按台架安全规程确认；本工具只发 Modbus 功能 03。

示例：
  python tools\\bench_rs485_stress.py --秒 300
  python tools\\bench_rs485_stress.py --秒 60 --输出 tools\\captures\\crc_60s.json
"""
import argparse
import json
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for path in (str(ROOT), str(HERE)):
    if path not in sys.path:
        sys.path.insert(0, path)

from bench_rs485 import Endpoint  # noqa: E402
from bench_stepper import MotionBench  # noqa: E402

READS_PER_POLL = {"stepper": 3, "scale": 1, "force": 2}


def load_endpoints():
    config = json.loads((ROOT / "生产配置.json").read_text(encoding="utf-8"))
    return [Endpoint(**item) for item in config["bench"]["devices"]]


def timing(history):
    times = [sample.t for sample in history]
    gaps = [round((b-a)*1000, 2) for a, b in zip(times, times[1:])]
    if not gaps:
        return {}
    return dict(samples=len(times), gap_ms_min=min(gaps), gap_ms_median=round(statistics.median(gaps), 2),
                gap_ms_p95=round(sorted(gaps)[int(len(gaps)*.95)], 2), gap_ms_max=max(gaps))


def main(argv=None):
    parser = argparse.ArgumentParser(description="只读 RS485 压力测试（不写寄存器、不运动）")
    parser.add_argument("--秒", type=float, default=120., dest="seconds", help="测试时长，默认 120 s")
    parser.add_argument("--输出", dest="output", default="", help="结果 JSON 路径")
    args = parser.parse_args(argv)
    if not 1 <= args.seconds <= 3600:
        parser.error("--秒 须在 1..3600")

    endpoints = load_endpoints()
    ports = [e.port for e in endpoints]
    print("只读轮询：", ", ".join(f"{e.role}={e.port}/{e.baud}" for e in endpoints))
    print("开始前请确认生产上位机已关闭、三个 COM 口未被占用；本工具不发任何写命令。")
    service = MotionBench(endpoints, log=lambda text: print("  ", text))
    started = time.time()
    try:
        service.start()
        print(f"轮询 {args.seconds:g} s…（Ctrl+C 可提前结束并保存）")
        deadline = time.monotonic()+args.seconds
        while time.monotonic() < deadline:
            time.sleep(min(1., max(0., deadline-time.monotonic())))
    except KeyboardInterrupt:
        print("提前结束。")
    except Exception as exc:
        print("打开/轮询失败：", exc)
        try:
            service.close()
        except Exception:
            pass
        return 2

    samples, errors = service.snapshot()
    totals = service.error_totals()
    recent = list(service.io_errors)
    history = {role: list(samples_) for role, samples_ in service.histories.items()}
    try:
        service.close()
    except Exception as exc:
        print("关闭串口异常：", exc)

    polls = {role: len(rows) for role, rows in history.items()}
    transactions = {role: polls.get(role, 0)*READS_PER_POLL[role] for role in READS_PER_POLL}
    total_tx = sum(transactions.values())
    total_err = sum(totals.values())
    rate = (total_err/total_tx*100) if total_tx else None
    result = dict(
        started_host_s=started, duration_s=round(time.time()-started, 3),
        ports={e.role: dict(port=e.port, baud=e.baud, address=e.address) for e in endpoints},
        polls=polls, transactions=transactions, error_counts=totals,
        error_rate_percent=None if rate is None else round(rate, 5),
        timing={role: timing(rows) for role, rows in history.items()},
        current_errors=errors, io_errors=recent,
        note=("只读功能 03；io_errors 保存失败交易的请求/已收字节、分类、距上条成功交易时间和最近成功交易。"
              "整帧 CRC 错倾向于线路/接地/适配器；received_len=0 倾向超时/无回复；长度不符倾向回显或错帧。"))

    stamp = time.strftime("%Y%m%d_%H%M%S")
    output = Path(args.output) if args.output else HERE/"captures"/f"rs485_stress_{stamp}.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    print("\n=== 结果 ===")
    print("轮询样本：", polls)
    print("失败次数：", totals, f"（约 {total_err}/{total_tx} 次交易）")
    if rate is not None:
        print(f"失败率：{rate:.4f}%")
    for role, stats in result["timing"].items():
        print(f"{role} 间隔 ms：", stats)
    if recent:
        first = recent[0]
        print("首发失败：", first.get("role"), first.get("register"), first.get("kind"),
              "已收", first.get("received_len"), "字节", first.get("received_hex"))
        print("距上条成功交易 ms：", first.get("since_ok_ms"))
    else:
        print("本次没有通信失败。若现场仍偶发失败，请延长时长或在相同工位/线缆下重复。")
    print("完整报文：", output)
    return 0 if not total_err else 1


if __name__ == "__main__":
    sys.exit(main())
