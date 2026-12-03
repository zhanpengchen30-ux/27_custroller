#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 SolidWorks 导出的 URDF + CSV 反算固件三段重力模型的 m / L / lc。

支持两套装配体（按 joint 名自动识别）：

  v26（26工程电机自定义控制器）：
      SW joint1/2 偏 yaw（重复自由度）；joint3=J2 肩、joint4=J3 肘、
      joint6=J5 腕、joint7=J6 末端；世界竖直方向 +Y。
      段A Empty_Link3 / 段B Empty_Link4+5 / 段C Empty_Link6+7。

  v27（单臂自定义控制器11，当前主手结构）：
      SW joint2=物理 J1 偏航、joint3=J2 肩、joint4=J3 肘、joint5=J4 滚转、
      joint6=J5 腕、joint7=J6 末端；世界竖直方向 +Z（装配保存姿态是抬臂位）。
      按零件在装配里的归属：
        段A Empty_Link2                   大臂 + J3 电机（装在 J2→J3 段）
        段B Empty_Link3 + Empty_Link4     肘后组件、小臂及 J5 输入侧结构
        段C Empty_Link5 + Empty_Link6     随 J5 输出轴转动的末端与固定件
      注意：SW 给 v27 的 6 个 <axis> 全填了 0 0 1，但世界轴并不互相平行
      （J2·J3≈-0.94、J3·J4≈-1、J5 还歪了 30°），说明导出轴仍不可信。
      本脚本只用【关节轴心位置 + link 质心 + 竖直方向】算重力力臂，
      不依赖 axis 向量；这也是 v26 那套已经验证过的做法。

## 用法

    python tools/sw_segments.py [SW 导出目录]     # 目录里要有 .urdf 和 .csv
"""
import csv
import math
import os
import re
import sys

G = 9.80665
DEFAULT_DIR = r"D:\DM-program\单臂自定义控制器11.SLDASM\urdf"

# 段参数：固件 gravity_model.c 的当前值，用于打印对比
FW_V26 = {"A": (0.3172, 0.1500, 0.1417),
          "B": (0.6227, 0.1540, 0.0860),
          "C": (0.3446, 0.0348, 0.0097)}
FW_V27 = {"A": (0.3815, 0.1500, 0.1233),
          "B": (0.8885, 0.1940, 0.0860),
          "C": (0.3700, 0.0070, -0.0055)}

CONFIGS = {
    "v26": {
        "up": (0.0, 1.0, 0.0),
        "segments": {
            "A": ((3, 4), ["Empty_Link3"]),
            "B": ((4, 6), ["Empty_Link4", "Empty_Link5"]),
            "C": ((6, 7), ["Empty_Link6", "Empty_Link7"]),
        },
        "fw": FW_V26,
        "pitch_joints": ("3", "4", "6"),
    },
    "v27": {
        "up": (0.0, 0.0, 1.0),
        "segments": {
            "A": ((3, 4), ["Empty_Link2"]),
            "B": ((4, 6), ["Empty_Link3", "Empty_Link4"]),
            "C": ((6, 7), ["Empty_Link5", "Empty_Link6"]),
        },
        "fw": FW_V27,
        "pitch_joints": ("3", "4", "6"),
    },
}


def detect(path, joints):
    names = {j["name"] for j in joints}
    if "2" in names and "7" in names and "1" not in names:
        return "v27"
    if "1" in names and "7" in names:
        return "v26"
    raise SystemExit("无法识别 URDF 版本：joint 名 = %s" % sorted(names))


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
        xyz = [float(v) for v in om.group(1).split()] if om else [0, 0, 0]
        rpy = [float(v) for v in om.group(2).split()] if om else [0, 0, 0]
        joints.append({
            "name": m.group(1), "type": m.group(2),
            "xyz": tuple(xyz), "rpy": tuple(rpy),
            "axis": tuple(float(v) for v in am.group(1).split()) if am else (0, 0, 1),
            "parent": pm.group(1) if pm else "base_link",
            "child": cm.group(1) if cm else "",
        })
    return joints


def parse_csv(path):
    """link 名 -> (mass, com 在 link 局部坐标)"""
    out = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            out[row["Link Name"]] = (
                float(row["Mass"]),
                tuple(float(row["Center of Mass " + x]) for x in "XYZ"),
            )
    return out


def fk(joints, props):
    """零位（SW 保存时的装配姿态）下关节原点、世界轴、link 世界质心"""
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


def seg_props(names, link_com, o_near, axis_dir, up):
    """一段的总质量、总质心，以及质心相对近端轴的分解。

    lc 沿近端轴→远端轴（固件 cos 项）
    e  竖直分量（固件模型没有的 sin 项）
    out 水平横向（只影响滚转轴 J4）
    """
    m = sum(link_com[n][0] for n in names)
    com = tuple(sum(link_com[n][0] * link_com[n][1][k] for n in names) / m for k in range(3))
    r = sub(com, o_near)
    lc = dot(r, axis_dir)
    perp = sub(r, [lc * x for x in axis_dir])
    e = dot(perp, up)
    out = math.sqrt(max(dot(perp, perp) - e * e, 0.0))
    return m, com, lc, e, out


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_DIR
    files = os.listdir(d)
    urdf = next(os.path.join(d, f) for f in files if f.endswith(".urdf"))
    csvp = next(os.path.join(d, f) for f in files if f.endswith(".csv"))

    joints = parse_urdf(urdf)
    props = parse_csv(csvp)
    version = detect(urdf, joints)
    cfg = CONFIGS[version]
    print("URDF  : %s" % os.path.basename(urdf))
    print("CSV   : %s" % os.path.basename(csvp))
    print("识别为: %s   UP=%s" % (version, cfg["up"]))

    _, jo, ja, lc_world = fk(joints, props)
    print("\n=== 关节（零位）===")
    print("%-6s %-14s %-26s %-22s %s" % ("joint", "type", "原点(m)", "世界轴(导出值)", "父→子"))
    for j in joints:
        o, a = jo[j["name"]], ja[j["name"]]
        print("%-6s %-14s (%7.4f,%7.4f,%7.4f)  (%6.3f,%6.3f,%6.3f)  %s→%s"
              % (j["name"], j["type"], o[0], o[1], o[2], a[0], a[1], a[2],
                 j["parent"], j["child"]))

    print("\n=== link 质量 / 世界质心 ===")
    total = 0.0
    for name in ["base_link"] + [j["child"] for j in joints]:
        if name not in lc_world:
            continue
        m, com = lc_world[name]
        total += m
        print("  %-14s m=%.4f kg  COM (%7.4f,%7.4f,%7.4f)" % (name, m, *com))
    print("  合计 %.4f kg（含 base）" % total)

    print("\n=== 三个俯仰轴是否平行（导出轴仅供参考，别据此改模型）===")
    a_, b_, c_ = cfg["pitch_joints"]
    for x, y in ((a_, b_), (b_, c_), (a_, c_)):
        v = dot(ja[x], ja[y])
        print("  joint%s·joint%s = %+0.4f   %s" % (x, y, v, "平行" if abs(abs(v) - 1) < 0.01 else "不平行"))

    print("\n=== 三段参数 ===")
    print("    lc = 沿近端轴→远端轴（cos 项）   e = 竖直偏距（sin 项，固件没有）")
    print("    φ  = atan(e/lc)，真实过零点相对固件 90° 的偏移")
    res = {}
    for tag in ("A", "B", "C"):
        (near, far), names = cfg["segments"][tag]
        o_n, o_f = jo[str(near)], jo[str(far)]
        L_vec = sub(o_f, o_n)
        L = math.sqrt(dot(L_vec, L_vec))
        u = norm(L_vec)
        m, com, l_c, e, out = seg_props(names, lc_world, o_n, u, cfg["up"])
        phi = math.degrees(math.atan2(e, l_c))
        res[tag] = dict(m=m, L=L, lc=l_c, e=e, out=out, phi=phi, com=com)
        f_m, f_L, f_lc = cfg["fw"][tag]
        print("  段%s  %-34s" % (tag, " + ".join(names)))
        print("       m = %.4f kg（固件 %.4f）  L = %.4f m（固件 %.4f）"
              % (m, f_m, L, f_L))
        print("       lc = %+.4f m（固件 %+.4f）  e = %+.4f  φ = %+.1f°  横向 = %.4f"
              % (l_c, f_lc, e, phi, out))

    A, B, C = res["A"], res["B"], res["C"]
    K1 = G * (A["m"] * A["lc"] + (B["m"] + C["m"]) * A["L"])
    K2 = G * (B["m"] * B["lc"] + C["m"] * B["L"])
    K3 = G * C["m"] * C["lc"]
    S1 = G * (A["m"] * A["e"] + B["m"] * B["e"] + C["m"] * C["e"])
    S2 = G * (B["m"] * B["e"] + C["m"] * C["e"])
    S3 = G * C["m"] * C["e"]
    fA, fB, fC = (cfg["fw"][t] for t in ("A", "B", "C"))
    fK1 = G * (fA[0] * fA[2] + (fB[0] + fC[0]) * fA[1])
    fK2 = G * (fB[0] * fB[2] + fC[0] * fB[1])
    fK3 = G * fC[0] * fC[2]

    print("\n=== 力矩系数（N·m）===")
    print("        CAD 新值   固件现值   比值")
    for tag, k, fk_ in (("K1(J2)", K1, fK1), ("K2(J3)", K2, fK2), ("K3(J5)", K3, fK3)):
        print("  %-7s %8.4f  %9.4f  %6.3f" % (tag, k, fk_, k / fk_ if abs(fk_) > 1e-9 else 0))
    print("\n=== 固件模型漏掉的 sin 项（全竖直时）===")
    print("  S1(J2)=%+.4f  S2(J3)=%+.4f  S3(J5)=%+.4f N·m" % (S1, S2, S3))
    for tag, k, s in (("J2", K1 + K2 + K3, S1), ("J3", K2 + K3, S2), ("J5", K3, S3)):
        print("  %s 真实过零点 %.2f°（模型认为 90.00°）" % (tag, math.degrees(math.atan2(k, s))))

    print("\n=== 可直接填进 gravity_model.c ===")
    for tag in ("A", "B", "C"):
        r = res[tag]
        print("volatile float g_seg%s_m  = %.4ff;" % (tag, r["m"]))
        print("volatile float g_seg%s_L  = %.4ff;" % (tag, r["L"]))
        print("volatile float g_seg%s_lc = %.4ff;   /* e=%+.4f, phi=%+.1f deg */"
              % (tag, r["lc"], r["e"], r["phi"]))
    if version == "v27":
        print("\n[!] 段C lc 为负：手握质心在 J5 轴的近端（保存姿态里高于腕轴），")
        print("    启用 J5 补偿前必须上机确认符号；新臂的首轮 g_scale 也从 1.00 开始定。")


if __name__ == "__main__":
    main()
