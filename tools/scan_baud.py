#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""扫描常见波特率，找出哪个能把主手的 VOFA 数据解成可读文本。

用法：
    python tools/scan_baud.py COM32

判据：正确的波特率下，收到的字节几乎全是可打印 ASCII
      （数字、逗号、负号、小数点），可打印率 > 0.9；
      错误的波特率会得到一堆 >0x80 的乱码，可打印率很低。

注意：跑之前先关掉串口助手 / VOFA，否则端口被占用。
"""
import sys
import time

import serial

BAUDS = [9600, 19200, 38400, 57600, 76800, 115200, 230400, 250000, 460800, 921600]


def score(data):
    """可打印率：数字/逗号/负号/小数点/换行都算可读。"""
    if not data:
        return 0.0
    ok = sum(1 for b in data if 32 <= b < 127 or b in (10, 13))
    return ok / len(data)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    port = sys.argv[1]

    print("扫描 %s（每个波特率采 0.6 秒）\n" % port)
    print("%-9s %-8s %-10s %s" % ("波特率", "字节数", "可打印率", "样例"))
    print("-" * 88)

    best = None
    for b in BAUDS:
        try:
            s = serial.Serial(port, b, timeout=0.6)
        except Exception as e:
            print("%-9d 打不开：%s" % (b, e))
            continue
        try:
            s.reset_input_buffer()
            time.sleep(0.3)
            data = s.read(800)
        finally:
            s.close()

        r = score(data)
        sample = data[:40].decode("ascii", errors="replace").replace("\r", " ").replace("\n", " ")
        flag = ""
        if r > 0.9 and len(data) > 20:
            flag = "  <== 很可能是这个"
            if best is None or r > best[1]:
                best = (b, r)
        print("%-9d %-8d %-10.2f %s%s" % (b, len(data), r, sample[:44], flag))

    print()
    if best:
        print("★ 建议用波特率 %d（可打印率 %.2f）" % best)
        print("  下一步：python tools/collect_telemetry.py %s tools/data/raw.csv %d" % (port, best[0]))
    else:
        print("★ 没有找到能解出可读文本的波特率。")
        print("  说明不是速率问题，而是电气/接线：")
        print("    · PD8 到 TTL-RX 接触不良或接错脚")
        print("    · GND 没有共地")
        print("    · 转接器不是 TTL 电平（是 RS232 那种 ±12V 反相）")


if __name__ == "__main__":
    main()
