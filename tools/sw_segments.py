#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 SolidWorks 导出的 URDF + CSV 反算固件三段重力模型的 m / lc。

SW 的 CSV 里每个 link 的 mass / COM 是按真实材料算的（总 2.0086 kg），
这是整条链唯一可信的质量来源。CAD2URDF 那份给全部零件统一套 1.2 g/cm³，
末端会被算重 2.8 倍，不能用。

## 关节编号映射（SW URDF 的 joint 号 ≠ 电机号）

    SW joint1/2  偏航          joint2 与 joint1 同轴同原点，是重复自由度
    SW joint3    固件 J2  肩俯仰
    SW joint4    固件 J3  肘俯仰
    SW joint5    固件 J4  前臂滚转（轴与前臂共线，平面模型里不影响）
    SW joint6    固件 J5  腕俯仰
    SW joint7    固件 J6  末端滚转

于是三段 = 关节链上夹在两个俯仰轴之间的 link：
    段A  Empty_Link3                    J2 轴 → J3 轴
    段B  Empty_Link4 + Empty_Link5      J3 轴 → J5 轴
    段C  Empty_Link6 + Empty_Link7      J5 轴 → 末端

## 用法

    python tools/sw_segments.py <sw导出目录>
    python tools/sw_segments.py            # 用 DEFAULT_DIR

lc 只取"沿 link 轴向"的分量：SW 那份 joint3 的 axis 选错了（选成了大臂方向），
但 frame 朝向的歧义只剩"绕大臂轴转"这一种，绕轴转不改变轴向分量，所以 lc 仍可信。

垂直于轴的那份偏距要再拆两半（见 seg_props）：竖直的 e 产生 sin 项，
水平横向的只影响 J4。判断"哪根是竖直"不靠那份乱掉的 axis，靠两件事：
  1) j1/j2（底座偏航，真值方向=竖直）世界轴精确 ±Y，j3/j4/j6（俯仰，真值方向
     =水平）世界轴 Y 分量精确为 0；只有 UP=+Y 能让这两组同时成立；
  2) 三段的 e 各占其垂直偏距的 97~99%，横向只剩 0.6mm 级。偏距真要是随机方向，
     不可能三段都压在同一根轴上。
所以 SW 那份虽然轴是坏的，e 依然能用。
"""
import csv
import math
import os
import re
import sys

G = 9.80665

DEFAULT_DIR = (r"D:\Users\ThinkPad\Desktop\26\26工程 自定义控制器"
               r"\26工程电机自定义控制器.SLDASM\26工程电机自定义控制器.SLDASM\urdf")

# 固件 gravity_model.c 现在的值，用来对比
FW = {"mA": 0.3172, "LA": 0.1500, "lcA": 0.1417,
      "mB": 0.6227, "LB": 0.1540, "lcB": 0.0860,
      "mC": 0.3446, "LC": 0.0348, "lcC": 0.0097}

SEG_LINKS = {
    "A": ["Empty_Link3"],
    "B": ["Empty_Link4", "Empty_Link5"],
    "C": ["Empty_Link6", "Empty_Link7"],
}
# 每段的近端关节（SW joint 号）和远端关节
SEG_JOINTS = {"A": (3, 4), "B": (4, 6), "C": (6, 7)}

# SW2URDF 这份导出里哪根轴是"天"。
# 依据：肩→肘 joint 原点 j3(-0.0033, 0.0250, -0.0635) → j4(-0.0558, 0.0250, -0.2040)
# ΔY 精确为 0，臂长全展开在 Z 上 → Y 是竖直、Z 是水平。
# 这份的轴号/轴向是乱的，但算重力偏移只需要"轴心位置 + 竖直方向"，不需要修轴。
UP = (0.0, 1.0, 0.0)


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(A, v):
    return tuple(sum(A[i][k] * v[k] for k in range(3)) for i in range(3))


def rpy_mat(r, p, y):
    """URDF 约定：Rz(y) · Ry(p) · Rx(r)"""
    def ax(axis, th):
        c, s = math.cos(th), math.sin(th)
        if axis == 0:
            return [[1, 0, 0], [0, c, -s], [0, s, c]]
        if axis == 1:
            return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        return [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return mat_mul(ax(2, y), mat_mul(ax(1, p), ax(0, r)))


def norm(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v) if n > 1e-12 else (0.0, 0.0, 0.0)


def sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def parse_urdf(path):
    s = open(path, encoding="utf-8", errors="ignore").read()
    joints = []
    for m in re.finditer(r'<joint\s+name="([^"]+)"\s+type="([^"]+)"(.*?)</joint>', s, re.S):
        body = m.group(3)
        om = re.search(r'<origin\s+xyz="([^"]+)"\s+rpy="([^"]+)"', body)
        am = re.search(r'<axis\s+xyz="([^"]+)"', body)
        pm = re.search(r'<parent\s+link="([^"]+)"', body)
        cm = re.search(r'<child\s+link="([^"]+)"', body)
        xyz = [float(v) for v in om.group(1).split()]
        rpy = [float(v) for v in om.group(2).split()]
        joints.append({
            "name": m.group(1), "type": m.group(2),
            "xyz": tuple(xyz), "rpy": tuple(rpy),
            "axis": tuple(float(v) for v in am.group(1).split()) if am else (0, 0, 1),
            "parent": pm.group(1), "child": cm.group(1),
        })
    return joints


def parse_csv(path):
    """link 名 -> (mass, com 在 link 局部坐标, m)"""
    out = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            out[row["Link Name"]] = (
                float(row["Mass"]),
                (float(row["Center of Mass X"]),
                 float(row["Center of Mass Y"]),
                 float(row["Center of Mass Z"])),
            )
    return out


def fk(joints, props):
    """零位（SW 保存时的装配姿态）下的关节原点、世界轴、link 世界质心"""
    frames = {"base_link": ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], (0.0, 0.0, 0.0))}
    joint_origin, joint_axis, link_com = {}, {}, {}

    for j in joints:
        Rp, pp = frames[j["parent"]]
        o = tuple(pp[k] + sum(Rp[k][t] * j["xyz"][t] for t in range(3)) for k in range(3))
        R = mat_mul(Rp, rpy_mat(*j["rpy"]))
        joint_origin[j["name"]] = o
        joint_axis[j["name"]] = norm(mat_vec(R, j["axis"]))
        frames[j["child"]] = (R, o)

    for name, (R, p) in frames.items():
        if name in props:
            m, com = props[name]
            link_com[name] = (m, tuple(p[k] + sum(R[k][t] * com[t] for t in range(3))
                                       for k in range(3)))
    return frames, joint_origin, joint_axis, link_com


def seg_props(names, link_com, o_near, axis_dir):
    """一段的总质量、总质心，和质心相对近端轴心的三段分解。

    r = com - o_near 拆成三份：
        lc   沿段轴（两轴心连线）     → cos 项，模型现在唯一保留的
        e    竖直（沿 UP）            → sin 项，模型完全没有
        out  水平横向（垂直于臂平面）  → 只影响 J4 滚转，平面模型里忽略

    水平力臂 = lc·cosθ − e·sinθ = R·cos(θ + φ)
        R = √(lc²+e²)   φ = atan(e/lc)
    φ 就是博主说的 offset：模型的重力矩过零点钉死在 90°，真实的在 90°−φ。
    """
    m = sum(link_com[n][0] for n in names)
    com = tuple(sum(link_com[n][0] * link_com[n][1][k] for n in names) / m for k in range(3))
    r = sub(com, o_near)
    lc = dot(r, axis_dir)
    perp_vec = sub(r, [lc * x for x in axis_dir])
    e = dot(perp_vec, UP)
    out = math.sqrt(max(dot(perp_vec, perp_vec) - e * e, 0.0))
    return m, com, lc, e, out


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_DIR
    files = os.listdir(d)
    urdf = next(os.path.join(d, f) for f in files if f.endswith(".urdf"))
    csvp = next(os.path.join(d, f) for f in files if f.endswith(".csv"))

    joints = parse_urdf(urdf)
    props = parse_csv(csvp)
    frames, jo, ja, lc = fk(joints, props)

    print("URDF : %s" % os.path.basename(urdf))
    print("CSV  : %s" % os.path.basename(csvp))

    print("\n=== 关节（零位）===")
    print("%-6s %-14s %-26s %-22s %s" % ("joint", "type", "原点(m)", "世界轴", "父→子"))
    for j in joints:
        o, a = jo[j["name"]], ja[j["name"]]
        print("%-6s %-14s (%7.4f,%7.4f,%7.4f)  (%6.3f,%6.3f,%6.3f)  %s→%s"
              % (j["name"], j["type"], o[0], o[1], o[2], a[0], a[1], a[2],
                 j["parent"], j["child"]))

    print("\n=== link 质量 / 世界质心 ===")
    tot = 0.0
    order = ["base_link"] + [j["child"] for j in joints]
    for name in order:
        if name not in lc:
            continue
        m, com = lc[name]
        tot += m
        print("  %-14s m=%.4f kg  COM (%7.4f,%7.4f,%7.4f)" % (name, m, com[0], com[1], com[2]))
    print("  合计 %.4f kg" % tot)

    # 三个俯仰轴必须互相平行，否则零位姿态或轴选错
    print("\n=== 三个俯仰轴是否平行（固件 J2/J3/J5 = SW joint3/4/6）===")
    for a, b in (("3", "4"), ("4", "6"), ("3", "6")):
        print("  joint%s·joint%s = %+0.4f   %s" % (a, b, dot(ja[a], ja[b]),
              "平行" if abs(abs(dot(ja[a], ja[b])) - 1) < 0.01 else "<== 不平行"))

    print("\n=== 三段参数 ===")
    print("    lc = 沿段轴（cos 项，模型有）   e = 竖直偏距（sin 项，模型没有）")
    print("    φ  = 该段重力矩过零点相对 90° 的偏移，θ_neutral = 90° − φ")
    res = {}
    for seg in ("A", "B", "C"):
        near, far = SEG_JOINTS[seg]
        o_near = jo[str(near)]
        axis_dir = norm(sub(jo[str(far)], o_near))
        L = math.sqrt(sum((jo[str(far)][k] - o_near[k]) ** 2 for k in range(3)))
        m, com, l_c, e, out = seg_props(SEG_LINKS[seg], lc, o_near, axis_dir)
        phi = math.degrees(math.atan2(e, l_c))
        res[seg] = {"m": m, "lc": l_c, "L": L, "e": e, "out": out,
                    "phi": phi, "R": math.hypot(l_c, e), "com": com,
                    "links": SEG_LINKS[seg], "axis": axis_dir}
        perp = math.hypot(e, out)
        print("  段%s  %-32s" % (seg, " + ".join(SEG_LINKS[seg])))
        print("       m = %.4f kg    L(轴间距) = %.4f m" % (m, L))
        print("       lc = %.4f m (%.1f%% of L)   e = %+.4f m   φ = %+5.1f°   R = %.4f m"
              % (l_c, l_c / L * 100, e, phi, res[seg]["R"]))
        print("       偏距合计 %.4f m，其中竖直 %.0f%%、水平横向 %.4f m"
              % (perp, 100 * abs(e) / perp if perp > 1e-9 else 0.0, out))
        if perp > 0.010 and abs(e) / perp > 0.9:
            print("       偏距几乎全在竖直方向 → 说明 UP=%s 判对了，e 可信" % ("+Y" if UP[1] else "+Z"))
        if abs(axis_dir[1]) > 0.15:
            print("       [!] 两轴心连线本身偏离水平 %.1f°（SW 轴心位置有噪声），e 里含这点误差"
                  % math.degrees(math.asin(max(-1.0, min(1.0, axis_dir[1])))))

    K1 = G * (res["A"]["m"] * res["A"]["lc"]
              + (res["B"]["m"] + res["C"]["m"]) * res["A"]["L"])
    K2 = G * (res["B"]["m"] * res["B"]["lc"] + res["C"]["m"] * res["B"]["L"])
    K3 = G * res["C"]["m"] * res["C"]["lc"]

    fK1 = G * (FW["mA"] * FW["lcA"] + (FW["mB"] + FW["mC"]) * FW["LA"])
    fK2 = G * (FW["mB"] * FW["lcB"] + FW["mC"] * FW["LB"])
    fK3 = G * FW["mC"] * FW["lcC"]

    print("\n=== 力矩系数（水平伸直、θ=0 时的满值力矩，N·m）===")
    print("        CAD/SW      固件现值    比值")
    print("  K1(J2) %8.4f  %10.4f  %6.3f" % (K1, fK1, K1 / fK1))
    print("  K2(J3) %8.4f  %10.4f  %6.3f" % (K2, fK2, K2 / fK2))
    print("  K3(J5) %8.4f  %10.4f  %6.3f" % (K3, fK3, K3 / fK3))

    # sin 项系数 S：τ = K·cosθ − S·sinθ，S = g·Σ(m·e)。
    # 模型里没有 S，所以它的过零点钉死在 90°；真实的在 atan2(K, S)。
    S1 = G * (res["A"]["m"] * res["A"]["e"] + res["B"]["m"] * res["B"]["e"]
              + res["C"]["m"] * res["C"]["e"])
    S2 = G * (res["B"]["m"] * res["B"]["e"] + res["C"]["m"] * res["C"]["e"])
    S3 = G * res["C"]["m"] * res["C"]["e"]

    print("\n=== sin 项：整条臂全竖直（θA=θB=θC=90°）时模型漏掉的力矩 ===")
    print("    正 = 往回拉（还要靠摩擦撑）  负 = 往前推")
    print("  J2 模型 %.4f   真实 %+.4f   差 %+.4f N·m" % (0.0, -S1, -S1))
    print("  J3 模型 %.4f   真实 %+.4f   差 %+.4f N·m" % (0.0, -S2, -S2))
    print("  J5 模型 %.4f   真实 %+.4f   差 %+.4f N·m" % (0.0, -S3, -S3))

    print("\n=== 对全伸直姿态的预测（这才是能跟实机比的东西）===")
    slope = K1 + K2 + K3
    print("  90° 附近模型斜率 dτ/dθ = %.3f N·m/rad = %.4f N·m/度" % (slope, slope * math.pi / 180))
    for tag, kk, ss in (("J2", K1 + K2 + K3, S1), ("J3", K2 + K3, S2), ("J5", K3, S3)):
        neutral = math.degrees(math.atan2(kk, ss))
        print("  %s 真实过零点 = %.2f°（模型认为是 90.00°，偏 %+.2f°）"
              % (tag, neutral, neutral - 90.0))
    n2 = math.degrees(math.atan2(K1 + K2 + K3, S1))
    push = abs((K1 + K2 + K3) * math.cos(math.radians(n2)))
    print("\n  → 全伸直时真实翻倒角约 %.1f°；%.1f° 之前模型还在给正力矩，"
          % (n2, n2))
    print("    过了 90.0° 模型就转负，等于在 90°~%.1f° 这段【主动往前推】，" % n2)
    print("    推到真实过零点处最大，约 %.3f N·m。" % push)
    ok = 84.8 <= n2 <= 93.2
    print("    实机边界：84.8° 不倒、93.2° 倒 → 真实翻倒角应在 84.8~93.2°，预测 %.1f° %s"
          % (n2, "对上了 ✓" if ok else "<== 对不上，还要查"))

    print("\n=== 可直接填进 gravity_model.c ===")
    for seg, tag in (("A", "A"), ("B", "B"), ("C", "C")):
        r = res[seg]
        print("volatile float g_seg%s_m  = %.4ff;   /* SW CSV 实测 */" % (tag, r["m"]))
        print("volatile float g_seg%s_L  = %.4ff;" % (tag, r["L"]))
        print("volatile float g_seg%s_lc = %.4ff;" % (tag, r["lc"]))
        print("volatile float g_seg%s_e  = %+.4ff;  /* 竖直偏距 → sin 项，φ=%+.1f° */"
              % (tag, r["e"], r["phi"]))
    print("\n段C 的 L 用的是 joint6→joint7 轴间距，末端构件还往外伸，")
    print("lc 已经按质心算进去了，L 只影响 K2 里 mC·LB 那一项。")
    print("\n不改公式的临时办法：e 等效于给该段仰角加 φ 的相位偏移，")
    print("固件里 g_gravity_zero[1]/[2]/[4] 就是干这个的（θ 的偏移，不是力矩）。")


if __name__ == "__main__":
    main()
