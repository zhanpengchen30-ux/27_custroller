#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把采集到的原始遥测 CSV 转成 gravity_identification-main 要的格式。

原始列：t, q1..q6（电机角，rad）, tor1..tor6（电机实测力矩，N·m）
输出列：theta1..theta6, tau1..tau6

角度变换（本臂专用的 1-based 约定，和固件 gravity_model.c 一致）：
    theta1 = q1                      J1 偏航
    theta2 = θA = q2                 J2 肩（大臂仰角）
    theta3 = θB = q2 - q3            J3 肘（前臂仰角）
    theta4 = q4                      J4 滚转
    theta5 = θC = θB + q5            J5 腕（末端仰角）
    theta6 = q6                      J6 滚转

这样 J2 的基函数就是 cos(theta2)/cos(theta3)/cos(theta5)，
不需要框架支持减法，拟合脚本用默认的 "+" 解析就够。

用法：
    python tools/gid_prepare.py out_raw.csv tools/data_custroller.csv
    python tools/gid_prepare.py out_raw.csv tools/data_custroller.csv --vmax 0.4
"""
import csv
import sys
import math


def read_raw(path):
    rows = []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        r = csv.reader(f)
        header = next(r)
        n_q = sum(1 for h in header if h.startswith("q"))
        for row in r:
            if len(row) < 1 + 2 * n_q:
                continue
            try:
                t = float(row[0])
                q = [float(x) for x in row[1:1 + n_q]]
                tor = [float(x) for x in row[1 + n_q:1 + 2 * n_q]]
            except ValueError:
                continue
            rows.append((t, q, tor))
    return rows


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return

    src, dst = sys.argv[1], sys.argv[2]
    vmax = 0.4
    if "--vmax" in sys.argv:
        vmax = float(sys.argv[sys.argv.index("--vmax") + 1])

    raw = read_raw(src)
    if len(raw) < 50:
        print("样本太少（%d 行），先把臂慢慢拖一会儿再采。" % len(raw))
        return

    out = []
    speeds = []
    for i in range(len(raw)):
        t, q, tor = raw[i]

        if i > 0 and i < len(raw) - 1:
            dt = raw[i + 1][0] - raw[i - 1][0]
            if dt <= 1e-3:
                continue
            v = max(abs((raw[i + 1][1][k] - raw[i - 1][1][k]) / dt) for k in range(1, 6)
                    if k != 3 and k != 5)
        else:
            continue
        speeds.append(v)

        if v > vmax:
            continue
        if all(abs(x) < 1e-6 for x in tor[:3]):
            continue

        thA = q[1]
        thB = q[1] - q[2]
        thC = thB + q[4]
        theta = [q[0], thA, thB, q[3], thC, q[5]]
        out.append(theta + tor[:6])

    with open(dst, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["theta%d" % i for i in range(1, 7)] + ["tau%d" % i for i in range(1, 7)])
        w.writerows(out)

    print("原始 %d 行 -> 准静态 %d 行（|v| <= %.2f rad/s）-> %s"
          % (len(raw), len(out), vmax, dst))
    if not out:
        return

    def stat(idx):
        vals = [r[idx] for r in out]
        return min(vals) * 57.29578, max(vals) * 57.29578

    print("\n覆盖角度范围（度）：")
    for name, idx in (("θA J2", 1), ("θB J3", 2), ("θC J5", 4), ("q4 J4", 3)):
        lo, hi = stat(idx)
        print("  %-7s %8.1f .. %8.1f   跨度 %6.1f" % (name, lo, hi, hi - lo))

    print("\n力矩均值 / 最大绝对值（N·m）：")
    for j in range(6):
        vals = [abs(r[6 + j]) for r in out]
        mean = sum(r[6 + j] for r in out) / len(out)
        print("  J%d   mean %+7.3f   max|τ| %6.3f" % (j + 1, mean, max(vals)))

    # 共线性检查：J2 的三项 cos 若互相接近，ridge 会把系数摊开，模型就不唯一
    cols = [[math.cos(r[1]) for r in out],
            [math.cos(r[2]) for r in out],
            [math.cos(r[4]) for r in out]]
    n = len(out)

    def corr(a, b):
        ma = sum(a) / n
        mb = sum(b) / n
        sab = sum((x - ma) * (y - mb) for x, y in zip(a, b))
        saa = sum((x - ma) ** 2 for x in a)
        sbb = sum((y - mb) ** 2 for y in b)
        if saa <= 0 or sbb <= 0:
            return 0.0
        return sab / math.sqrt(saa * sbb)

    print("\nJ2 基函数相关性（越接近 0 越好，>0.95 说明这块姿态没采到）：")
    print("  cosθA~cosθB  %+.3f" % corr(cols[0], cols[1]))
    print("  cosθA~cosθC  %+.3f" % corr(cols[0], cols[2]))
    print("  cosθB~cosθC  %+.3f" % corr(cols[1], cols[2]))


if __name__ == "__main__":
    main()
