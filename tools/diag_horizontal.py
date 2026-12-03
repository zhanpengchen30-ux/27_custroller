#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""拿 tools/data/raw.csv 的实测力矩验 gravity_model.c 里的段参数。

## 判据

把 CAD/SW 算出的 K1/K2/K3 代入模型，逐行和实测力矩比，把行分成三类：

  吻合   |实测 - 预测| < 0.15 N·m   电机在出力，这行有效
  偏小   实测 < 预测 - 0.3          电机根本没出力（实测≈0.4，预测≈2.0），整段作废
  偏大   实测 > 预测 + 0.3          多半在快速运动或有外力

然后**只用"吻合"行**重新做最小二乘解 K，和 CAD 的 K 对比。
两组数一致 = 段参数对；差得多 = 质心或质量错。

## 为什么不直接全量拟合

全量拟合 R² 只有 0.65，因为四成行是"电机未出力"（t=20-30 / 150-160 /
180-190 / 210-220 这几段，姿态接近水平伸直、模型该有 2~3 N·m，实测只有 0.01）。
混进去会把 K 拉到真值的一半。

## 用法

    python tools/diag_horizontal.py            # 用 tools/data/raw.csv
    python tools/diag_horizontal.py 别的.csv

⚠ tools/data/raw.csv 是 26 版旧臂采的，换 27 版主手后必须重新采集；
  否则这里的"实测 vs 预测"对比没有意义（旧力矩 2~3 N·m，新臂约 1.4406 N·m）。
"""
import csv
import math
import sys

G = 9.80665
RAW = r"D:\DM-program\27_custroller\tools\data\raw.csv"
Q4_LIM = 0.15       # |q4| 超标的行剔掉：滚转会把质量转出臂平面，污染平面模型
TOL = 0.15          # "吻合"容差，N·m
DEAD = 0.30         # 超过这个偏差算电机未出力/外力干扰
DIR_J3 = -1.0       # g_grav_dir_j3：重新拆装/标零后实机翻转为 -1

# 与 gravity_model.c 保持一致（2026-11-28 实测称重）
# 段A=1.640-1.2585=0.3815 kg；段B=1.2585-0.370=0.8885 kg；
# 随 J5 输出轴转动的 0.370 kg 归段C，质心距离用 CAD 投影。
SEG = {"mA": 0.3815, "LA": 0.1500, "lcA": 0.1233,
       "mB": 0.8885, "LB": 0.1940, "lcB": 0.0860,
       "mC": 0.3700, "LC": 0.0070, "lcC": -0.0055}


def solve(A, y):
    m, n = len(A[0]), len(A)
    AtA = [[sum(A[k][i] * A[k][j] for k in range(n)) for j in range(m)] for i in range(m)]
    Aty = [sum(A[k][i] * y[k] for k in range(n)) for i in range(m)]
    M = [AtA[i][:] + [Aty[i]] for i in range(m)]
    for i in range(m):
        p = max(range(i, m), key=lambda r: abs(M[r][i]))
        if abs(M[p][i]) < 1e-12:
            return None
        M[i], M[p] = M[p], M[i]
        for r in range(i + 1, m):
            f = M[r][i] / M[i][i]
            for c in range(i, m + 1):
                M[r][c] -= f * M[i][c]
    x = [0.0] * m
    for i in range(m - 1, -1, -1):
        x[i] = (M[i][m] - sum(M[i][j] * x[j] for j in range(i + 1, m))) / M[i][i]
    return x


def load(path):
    K1 = G * (SEG["mA"] * SEG["lcA"] + (SEG["mB"] + SEG["mC"]) * SEG["LA"])
    K2 = G * (SEG["mB"] * SEG["lcB"] + SEG["mC"] * SEG["LB"])
    K3 = G * SEG["mC"] * SEG["lcC"]
    rec = []
    for r in csv.DictReader(open(path, encoding="utf-8-sig")):
        q = [float(r["q%d" % k]) for k in range(1, 7)]
        tor = [float(r["tor%d" % k]) for k in range(1, 7)]
        # 仰角约定与 gid_prepare.py / gravity_model.c 一致
        th = (q[1], q[1] - q[2], q[1] - q[2] + q[4])
        rec.append({
            "t": float(r["t"]), "q": q, "tor": tor, "th": th,
            "p2": K1 * math.cos(th[0]) + K2 * math.cos(th[1]) + K3 * math.cos(th[2]),
            "p3": DIR_J3 * (K2 * math.cos(th[1]) + K3 * math.cos(th[2])),
        })
    return rec, (K1, K2, K3)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else RAW
    rec, (K1, K2, K3) = load(path)
    span = rec[-1]["t"] - rec[0]["t"]
    print("%s\n  %d 行, %.0f s, %.1f Hz" % (path, len(rec), span, (len(rec) - 1) / span))
    print("  CAD/SW 系数  K1=%.3f  K2=%.3f  K3=%.3f N·m" % (K1, K2, K3))
    print("  满值力矩     J2=%.3f   J3=%.3f   J5=%.4f N·m"
          % (K1 + K2 + K3, K2 + K3, K3))

    use = [x for x in rec if abs(x["q"][3]) < Q4_LIM]
    print("  剔掉 |q4|>%.2f 的 %d 行，剩 %d 行\n" % (Q4_LIM, len(rec) - len(use), len(use)))

    for j, nm, pk, basis, ref in (
            (1, "tor2 (J2)", "p2",
             lambda x: [math.cos(x["th"][0]), math.cos(x["th"][1]), math.cos(x["th"][2])],
             (K1, K2, K3)),
            (2, "tor3 (J3)", "p3",
             lambda x: [math.cos(x["th"][1]), math.cos(x["th"][2])],
             (DIR_J3 * K2, DIR_J3 * K3))):
        agree = [x for x in use if abs(x["tor"][j] - x[pk]) < TOL]
        low = [x for x in use if x["tor"][j] - x[pk] < -DEAD]
        high = [x for x in use if x["tor"][j] - x[pk] > DEAD]
        n = len(use)
        print("=== %s ===" % nm)
        print("  吻合 %4d 行 (%4.1f%%)   偏小 %4d (%4.1f%%)   偏大 %4d (%4.1f%%)"
              % (len(agree), 100 * len(agree) / n, len(low), 100 * len(low) / n,
                 len(high), 100 * len(high) / n))
        if low:
            print("  偏小行: 实测均值 %+.3f  预测均值 %+.3f  -> 电机没在出力，作废"
                  % (sum(x["tor"][j] for x in low) / len(low),
                     sum(x[pk] for x in low) / len(low)))
        if len(agree) < 50:
            print("  吻合行太少，标不出来\n")
            continue
        ma = sum(x["tor"][j] for x in agree) / len(agree)
        pa = sum(x[pk] for x in agree) / len(agree)
        ratio = "%+.3f" % (ma / pa) if abs(pa) > 0.2 else "  -  "
        print("  吻合行: 实测均值 %+.3f  预测均值 %+.3f  比 %s" % (ma, pa, ratio))

        A = [basis(x) for x in agree]
        y = [x["tor"][j] for x in agree]
        K = solve(A, y)
        e = [y[k] - sum(A[k][i] * K[i] for i in range(len(K))) for k in range(len(y))]
        rms = math.sqrt(sum(v * v for v in e) / len(e))
        mu = sum(y) / len(y)
        sd = math.sqrt(sum((v - mu) ** 2 for v in y) / len(y))
        print("  只用吻合行解 K = %s   RMSE=%.3f  R2=%.3f"
              % (" ".join("%+.3f" % v for v in K), rms, 1 - (rms / sd) ** 2))
        print("  CAD 的 K       = %s" % " ".join("%+.3f" % v for v in ref))
        print("  逐项偏差       = %s"
              % "  ".join("%+.1f%%" % (100 * (K[i] / ref[i] - 1)) if abs(ref[i]) > 0.1
                          else "  n/a " for i in range(len(K))))
        print("  K3 那项量级只有 %.3f，和 RMSE 同级，解不准是正常的\n" % abs(ref[-1]))

    # 电机未出力的时间段
    dead = [x["t"] for x in use if abs(x["p2"]) > 0.5 and abs(x["tor"][1]) < 0.15]
    if dead:
        seg, start, prev = [], dead[0], dead[0]
        for t in dead[1:]:
            if t - prev > 2.0:
                seg.append((start, prev))
                start = t
            prev = t
        seg.append((start, prev))
        print("电机未出力的时间段（%.0f 行）：%s"
              % (len(dead), ", ".join("%.0f-%.0fs" % s for s in seg)))
        print("这些段姿态接近水平伸直、模型该有 2~3 N·m，实测却只有 0.01。")
        print("重采数据时全程别用手扶、别关使能，否则四成数据作废。")

    y5 = [x["tor"][4] for x in use]
    mu = sum(y5) / len(y5)
    sd = math.sqrt(sum((v - mu) ** 2 for v in y5) / len(y5))
    print("\ntor5 通道: mean %+.4f  std %.4f  -> 模型预测满值 %.3f N·m，%s"
          % (mu, sd, K3, "量不出来，J5 补偿保持关闭" if sd < K3 else "有信号，可以标 J5"))


if __name__ == "__main__":
    main()
