#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采集主手 USART3 的 VOFA 文本流，存成重力辨识用的原始 CSV。

固件已经以 20Hz 输出一行 39 个字段（Apps/vofa_debug.c）：
    q1..q6, tor1..tor6, 之后是状态计数
本工具只取前 12 个浮点数，其余丢弃。

用法：
    python tools/collect_telemetry.py COM5 out_raw.csv
    python tools/collect_telemetry.py COM5 out_raw.csv 115200

接线：USB-TTL 的 RX 接 PD8(USART3_TX)，GND 共地。115200 8N1。
按 Ctrl+C 结束并保存。
"""
import sys
import time
import csv
import os

try:
    import serial
except ImportError:
    print("缺 pyserial：pip install pyserial")
    raise SystemExit(1)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return

    port = sys.argv[1]
    out_path = sys.argv[2]
    baud = int(sys.argv[3]) if len(sys.argv) > 3 else 115200

    ser = serial.Serial(port, baud, timeout=0.5)
    print("已连接 %s @ %d，开始采集。按 Ctrl+C 结束。" % (port, baud))

    # 边收边写：Ctrl+C 或崩溃都不会丢已采的数据，也方便中途用 gid_prepare 检查
    out_dir = os.path.dirname(out_path)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    fout = open(out_path, "w", newline="", encoding="utf-8")
    writer = csv.writer(fout)
    writer.writerow(["t"] + ["q%d" % i for i in range(1, 7)] + ["tor%d" % i for i in range(1, 7)])
    fout.flush()

    rows = 0
    bad = 0
    t0 = time.time()
    last_print = t0

    try:
        while True:
            line = ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                continue

            parts = line.split(",")
            if len(parts) < 12:
                bad += 1
                continue

            try:
                vals = [float(x) for x in parts[:12]]
            except ValueError:
                bad += 1
                continue

            t_now = time.time() - t0
            writer.writerow(["%.3f" % t_now] + ["%.6f" % v for v in vals])
            fout.flush()
            rows += 1

            now = time.time()
            if now - last_print > 2.0:
                last_print = now
                print("  %.1f s，%d 行，q2=%.3f  tor2=%.3f  bad=%d"
                      % (t_now, rows, vals[1], vals[7], bad))
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        fout.close()

    dur = time.time() - t0
    print("\n保存 %d 行（%.1f s，丢弃 %d 行）到 %s" % (rows, dur, bad, out_path))
    if dur > 0:
        print("平均 %.1f Hz" % (rows / dur))


if __name__ == "__main__":
    main()
