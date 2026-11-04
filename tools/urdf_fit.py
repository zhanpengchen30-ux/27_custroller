#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 SW2URDF 导出的 CSV 建运动学链，先确认坐标系朝向与零位形态。

CSV 列（关键）：
  Link Name / Center of Mass X,Y,Z / Mass
  Joint Name / Joint Type / Joint Origin X,Y,Z,Roll,Pitch,Yaw / Parent / Joint Axis X,Y,Z
"""
import csv
import io
import math
import sys


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(A, v):
    return tuple(sum(A[i][k] * v[k] for k in range(3)) for i in range(3))


def rot(axis, th):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(th), math.sin(th)
    C = 1 - c
    return [
        [c + x * x * C,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C,     y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ]


def rpy_mat(r, p, y):
    return mat_mul(rot((0, 0, 1), y), mat_mul(rot((0, 1, 0), p), rot((1, 0, 0), r)))


def fnum(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return 0.0


def load(path):
    s = open(path, "rb").read().decode("utf-8-sig")
    rows = list(csv.DictReader(io.StringIO(s)))

    links = {}
    for r in rows:
        name = r["Link Name"]
        links[name] = {
            "mass": fnum(r["Mass"]),
            "com": (fnum(r["Center of Mass X"]), fnum(r["Center of Mass Y"]), fnum(r["Center of Mass Z"])),
            "joint": r["Joint Name"],
            "jtype": r["Joint Type"],
            "origin": (fnum(r["Joint Origin X"]), fnum(r["Joint Origin Y"]), fnum(r["Joint Origin Z"])),
            "rpy": (fnum(r["Joint Origin Roll"]), fnum(r["Joint Origin Pitch"]), fnum(r["Joint Origin Yaw"])),
            "axis": (fnum(r["Joint Axis X"]), fnum(r["Joint Axis Y"]), fnum(r["Joint Axis Z"])),
            "parent": r["Parent"],
            "sw": r["SW Components"],
        }

    # 按 parent 串成链
    chain, cur = [], "base_link"
    guard = 0
    while guard < 50:
        nxt = next((v for v in links.values() if v["parent"] == cur and v["jtype"] == "revolute"), None)
        if nxt is None:
            # 也允许把 base 之外的 fixed 跳过
            nxt = next((v for v in links.values() if v["parent"] == cur), None)
            if nxt is None:
                break
        # 找它的名字
        name = next(k for k, v in links.items() if v is nxt)
        chain.append((name, nxt))
        cur = name
        guard += 1
    return links, chain


def main():
    path = sys.argv[1]
    links, chain = load(path)

    print("=== 链条 ===")
    for name, v in chain:
        print("  %-14s m=%.4f  joint=%-4s type=%-9s axis=(%.3g,%.3g,%.3g)" % (
            name, v["mass"], v["joint"], v["jtype"], v["axis"][0], v["axis"][1], v["axis"][2]))

    R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    pos = (0.0, 0.0, 0.0)
    print("\n=== 零位下各关节与质心的绝对坐标 (m) ===")
    print("%-14s %-26s %-26s" % ("连杆", "关节位置", "质心位置"))
    print("-" * 74)
    for name, v in chain:
        p_j = tuple(pos[k] + sum(R[k][m] * v["origin"][m] for m in range(3)) for k in range(3))
        Rr = rpy_mat(*v["rpy"])
        R = mat_mul(R, Rr)
        pos = p_j
        p_c = tuple(pos[k] + sum(R[k][t] * v["com"][t] for t in range(3)) for k in range(3))
        print("%-14s (%7.4f,%7.4f,%7.4f)   (%7.4f,%7.4f,%7.4f)" % (
            name, p_j[0], p_j[1], p_j[2], p_c[0], p_c[1], p_c[2]))

    print("\n=== 零位下每个关节的旋转轴（世界系）===")
    R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    pos = (0.0, 0.0, 0.0)
    for name, v in chain:
        p_j = tuple(pos[k] + sum(R[k][m] * v["origin"][m] for m in range(3)) for k in range(3))
        Rr = rpy_mat(*v["rpy"])
        R = mat_mul(R, Rr)
        pos = p_j
        a = mat_vec(R, v["axis"])
        print("  %-14s axis=(%6.3f,%6.3f,%6.3f)" % (name, a[0], a[1], a[2]))


if __name__ == "__main__":
    main()
