#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sp_monitor.py —— 经典蓝牙 SPP 串口(H C-06/HC-05)调试工具

用途:
  1) 监视: 打开 COM 口纯接收，判断模块 UART 侧是否在透传数据
  2) 交互: 边收边发
  3) 探活: 反复发 AT，看模块/板子是否有回应

用法:
  python sp_monitor.py -p COM17                 # 交互(默认 9600)
  python sp_monitor.py -p COM17 --monitor 15    # 只监听 15 秒
  python sp_monitor.py -p COM17 --at            # 每秒发 AT，看回什么
  python sp_monitor.py -p COM17 -b 115200 --hex # 换波特率 + 十六进制
"""
import argparse
import sys
import threading
import time

import serial


def render(data: bytes, hexmode: bool) -> str:
    if hexmode:
        return " ".join(f"{b:02X}" for b in data)
    return data.decode("utf-8", errors="replace").replace("\r", "\\r").replace("\n", "\\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="COM17")
    ap.add_argument("-b", "--baud", type=int, default=9600)
    ap.add_argument("--monitor", type=float, default=None, help="只监听 N 秒")
    ap.add_argument("--at", action="store_true", help="每秒发一次 AT")
    ap.add_argument("--hex", action="store_true")
    ap.add_argument("--send", default=None, help="上电后先发这段文本")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.2)
    except Exception as e:
        print(f"[!] 打开 {args.port}@{args.baud} 失败: {type(e).__name__} {e}")
        return
    print(f"[+] {args.port} 已打开 @{args.baud}8N1，Ctrl+C 退出")

    if args.send:
        ser.write(args.send.encode() + b"\r\n")
        ser.flush()
        print(f">> {args.send}")

    rx_total = 0
    t0 = time.time()
    last_at = 0.0
    running = True

    def reader():
        nonlocal rx_total
        while running:
            try:
                n = ser.in_waiting
                if n:
                    d = ser.read(n)
                    rx_total += len(d)
                    ts = time.time() - t0
                    print(f"[{ts:6.2f}s] {len(d):3d}B  {render(d, args.hex)}", flush=True)
                else:
                    time.sleep(0.02)
            except Exception as e:
                print(f"[!] 读异常: {e}")
                break

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    try:
        while running:
            el = time.time() - t0
            if args.monitor is not None and el >= args.monitor:
                break
            if args.at and el - last_at >= 1.0:
                last_at = el
                ser.write(b"AT")
                ser.flush()
                print(f"[{el:6.2f}s] >> AT", flush=True)
            if args.monitor is None and not args.at:
                line = sys.stdin.readline()
                if line == "":
                    break
                line = line.rstrip("\r\n")
                if line.lower() in ("q", "quit", "exit"):
                    break
                ser.write(line.encode() + b"\r\n")
                ser.flush()
            else:
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        time.sleep(0.1)
        ser.close()
        print(f"\n[+] 共收到 {rx_total} 字节，用时 {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
