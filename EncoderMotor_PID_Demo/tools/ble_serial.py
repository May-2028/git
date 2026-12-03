#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ble_serial.py —— HC-05X(BLE UART, 服务 FFE0 / 特征 FFE1) 串口桥

这类模块是 BLE 透传模块(0xFFE0 服务)，不是经典蓝牙 SPP，
所以 Windows 不会给它分配 COM 口，只能用 BLE GATT 直接收发。

用法:
  python ble_serial.py                 # 交互收发(回车发送)
  python ble_serial.py --scan          # 扫描附近的 BLE 设备
  python ble_serial.py --listen 10     # 只监听 10 秒，打印收到的数据
  python ble_serial.py -a XX:XX:...    # 指定地址
  python ble_serial.py --hex           # 收到/发送的数据用十六进制显示
  python ble_serial.py --eol crlf      # 发送时追加 \r\n (默认)，可选 lf / none

依赖: pip install bleak
"""
import argparse
import asyncio
import sys
import threading

UUID_SVC = "0000ffe0-0000-1000-8000-00805f9b34fb"
UUID_CHR = "0000ffe1-0000-1000-8000-00805f9b34fb"

DEFAULT_NAME = "HC-05"
DEFAULT_ADDR = "8C:B1:7F:8F:B5:4D"


def fmt(data: bytes, hexmode: bool) -> str:
    if hexmode:
        return " ".join(f"{b:02X}" for b in data)
    return data.decode("utf-8", errors="replace")


async def find_device(name: str, addr: str, timeout: float = 8.0):
    from bleak import BleakScanner

    if addr:
        d = await BleakScanner.find_device_by_address(addr, timeout=timeout)
        if d:
            return d
    return await BleakScanner.find_device_by_name(name, timeout=timeout)


async def do_scan():
    from bleak import BleakScanner

    print("扫描中(6 秒)...")
    devs = await BleakScanner.discover(timeout=6.0, return_adv=True)
    for addr, (d, adv) in sorted(devs.items(), key=lambda kv: -(kv[1][1].rssi or -999)):
        print(f"{d.address}  rssi={adv.rssi:>4}  {d.name or '(无名)'}")


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", "--name", default=DEFAULT_NAME, help="设备名(默认 HC-05)")
    ap.add_argument("-a", "--addr", default=None, help="设备地址，优先于名字")
    ap.add_argument("--scan", action="store_true", help="扫描设备后退出")
    ap.add_argument("--listen", type=float, default=None, help="只监听 N 秒")
    ap.add_argument("--hex", action="store_true", help="十六进制显示")
    ap.add_argument("--eol", choices=["crlf", "lf", "none"], default="crlf")
    args = ap.parse_args()

    if args.scan:
        await do_scan()
        return

    from bleak import BleakClient

    # 关掉 bleak 自己刷的日志
    import logging
    logging.getLogger("bleak").setLevel(logging.ERROR)

    # 已配对设备扫描时可能不再广播，所以先用地址直连，失败再扫描
    addr = args.addr or DEFAULT_ADDR
    try:
        client = BleakClient(addr, timeout=20)
        await client.connect()
        print(f"[+] 已连接 {addr}")
    except Exception as e:
        print(f"[!] 直连 {addr} 失败({type(e).__name__})，改为扫描...")
        target = await find_device(args.name, None)
        if target is None:
            print(f"[!] 没找到 {args.name}，请确认模块已上电，或用 --scan 看看。")
            return
        client = BleakClient(target, timeout=20)
        await client.connect()
        print(f"[+] 已连接 {target.address} ({target.name})")

    async with client:
        def on_notify(_ch, data: bytearray):
            sys.stdout.write("\r< " + fmt(bytes(data), args.hex) + "\n> ")
            sys.stdout.flush()

        # Windows BLE 栈偶发 E_ABORT，重试两次就能稳定订阅
        for attempt in range(3):
            try:
                await client.start_notify(UUID_CHR, on_notify)
                break
            except OSError as e:
                if attempt == 2:
                    raise
                print(f"[!] 订阅失败({e})，重试 {attempt + 2}/3 ...")
                await asyncio.sleep(1.5)
        print("[+] 已连接，特征 FFE1 已订阅\n")

        if args.listen is not None:
            await asyncio.sleep(args.listen)
            await client.stop_notify(UUID_CHR)
            print(f"\n[+] 监听结束({args.listen}s)")
            return

        loop = asyncio.get_running_loop()
        eol = {"crlf": b"\r\n", "lf": b"\n", "none": b""}[args.eol]

        print("输入内容回车发送；q 退出；直接回车发送空行\n")
        while client.is_connected:
            sys.stdout.write("> ")
            sys.stdout.flush()
            line = await loop.run_in_executor(None, sys.stdin.readline)
            if line == "":  # EOF
                break
            line = line.rstrip("\r\n")
            if line.lower() in ("q", "quit", "exit"):
                break
            if args.hex:
                try:
                    payload = bytes.fromhex(line.replace(" ", ""))
                except ValueError:
                    print("[!] 十六进制格式错误")
                    continue
            else:
                payload = line.encode("utf-8") + eol
            await client.write_gatt_char(UUID_CHR, payload, response=False)

        await client.stop_notify(UUID_CHR)
        print("\n[+] 已断开")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
