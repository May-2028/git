#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bt_cmd.py —— 带链路检查的蓝牙串口发送工具

专门解决"COM 口能打开、但数据发出去没反应"这个坑：
Windows 的蓝牙虚拟串口在打开时不会报错，即使远端模块根本没连上，
写进去的字节只是被丢掉。所以必须先确认 RFCOMM 链路真的建立了。

用法:
  python bt_cmd.py 1                 # 发 '1' 并等回执
  python bt_cmd.py 0 -p COM17
  python bt_cmd.py "M1 0.5" -w 3     # 自定义等待回执秒数

流程:
  1. 检查 HC-06 的 ACL 链路状态（0=断开）
  2. 打开串口（打开动作会触发 Windows 主动去连模块）
  3. 轮询链路状态，最多等 10 秒，看它有没有变成 1
  4. 链路起来才发数据，然后收 2 秒回执
"""
import argparse
import asyncio
import sys
import time

import serial

ADDR = 0x00250401237F   # HC-06  00:25:04:01:23:7F


async def link_state():
    from winrt.windows.devices.bluetooth import BluetoothDevice
    d = await BluetoothDevice.from_bluetooth_address_async(ADDR)
    return d.connection_status


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", nargs="?", default="1", help="要发送的内容，默认 1")
    ap.add_argument("-p", "--port", default="COM17")
    ap.add_argument("-b", "--baud", type=int, default=9600)
    ap.add_argument("-w", "--wait", type=float, default=2.5, help="收回执的秒数")
    ap.add_argument("--no-eol", action="store_true", help="不追加 \\r\\n")
    args = ap.parse_args()

    # ---- 1. 发之前先看链路 ----
    before = asyncio.run(link_state())
    print(f"[i] 发送前链路状态: {before}  (0=断开, 1=已连接)")

    # ---- 2. 打开串口（这一步会触发 Windows 去连模块）----
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.2, write_timeout=2)
    except serial.SerialException as e:
        print(f"[!] 打不开 {args.port}: {e}")
        if "拒绝访问" in str(e) or "PermissionError" in str(e) or "Access is denied" in str(e):
            print("    -> 串口助手/其它程序还占着这个口，先把它关掉再跑本脚本")
        sys.exit(1)

    # ---- 3. 等链路真的建立 ----
    print("[i] 等待蓝牙链路建立 ...")
    up = False
    for i in range(25):                 # 最多 10 秒
        time.sleep(0.4)
        try:
            st = asyncio.run(link_state())
        except Exception:
            st = -1
        if st == 1:
            up = True
            print(f"[+] 链路已建立（用时 {0.4 * (i + 1):.1f}s）")
            break
        if i % 5 == 4:
            print(f"    还在等 ... 当前状态 {st}")

    if not up:
        print("[!] 10 秒内链路没建立起来，数据发出去不会有人收。可能原因：")
        print("    1) 模块被手机/其它设备占用了（HC-06 是从机，只能被一个主机连）")
        print("       -> 把手机上连着的蓝牙串口 APP 断开，甚至临时关掉手机蓝牙")
        print("    2) 模块没上电 / 没插好 / 超出范围")
        print("    3) 模块已经和别的电脑配对过并在连着")
        print("    看模块 LED：快速闪 = 未连接；双闪或常亮 = 已连接")
        ser.close()
        sys.exit(2)

    # ---- 4. 链路起来了，发数据 ----
    ser.reset_input_buffer()
    payload = args.cmd.encode("ascii", errors="replace")
    if not args.no_eol:
        payload += b"\r\n"
    ser.write(payload)
    ser.flush()
    print(f"[>] 已发送: {payload!r}")

    # ---- 5. 收回执 ----
    buf = b""
    t0 = time.time()
    while time.time() - t0 < args.wait:
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
        else:
            time.sleep(0.03)
    ser.close()

    if buf:
        print(f"[<] 收到 {len(buf)} 字节:")
        print(f"    ASCII: {buf!r}")
        print(f"    HEX  : {' '.join(f'{b:02X}' for b in buf)}")
    else:
        print(f"[<] {args.wait}s 内没收到任何回执")
        print("    -> 字节到不了 MCU，或 MCU 的 TX 方向没接回模块")


if __name__ == "__main__":
    main()
