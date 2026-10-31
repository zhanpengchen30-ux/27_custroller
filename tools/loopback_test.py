#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""USB-TTL 环回自检 —— 判断模块本身能不能收自己发的东西。

用法：
    1. 把 TTL 接到主手的所有线全部拔掉
    2. 用一根杜邦线把 TTL 模块的 RX 和 TX 直接短接
    3. python tools/loopback_test.py COM32

判据：
    收到完整回显  -> 模块正常，问题在到主手那段线
    收到乱码/空   -> 模块的接收坏了（或短接没做好）
"""
import sys
import time

import serial

MSG = b"LOOPBACK_TEST_12345"


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    port = sys.argv[1]

    print("端口 %s，短接 RX-TX 后再跑本脚本。\n" % port)
    try:
        s = serial.Serial(port, 115200, timeout=0.8)
    except Exception as e:
        print("打不开端口：%s" % e)
        print("（可能还被串口助手占着，先关掉）")
        return

    try:
        s.reset_input_buffer()
        time.sleep(0.2)
        s.write(MSG)
        s.flush()
        time.sleep(0.2)
        got = s.read(200)
    finally:
        s.close()

    print("发出：%r" % MSG)
    print("收回：%r（%d 字节）\n" % (got, len(got)))

    if MSG in got:
        print("✅ 模块正常。问题在「主手 -> TTL」这段：")
        print("   · GND 有没有共地（用万用表蜂鸣档量）")
        print("   · RX 是不是真的接到了 TX 脚（PD8 / PG14 / PE8）")
        print("   · 有没有接到 RX 脚上去了（同向连接收不到）")
    elif len(got) == 0:
        print("❌ 一个字节都没收到 —— RX 和 TX 没有短接，或者模块的接收坏了")
    else:
        print("❌ 收到乱码，不是自己的回显 —— 模块基本可以判定是坏的，换一个")


if __name__ == "__main__":
    main()
