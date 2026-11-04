#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 URDF 反算每段质心到近端关节的距离，并和固件模型对比。

不依赖 Pinocchio：URDF 里的 <origin> 就是关节相对父连杆的位置，
即使 type 被 SW2URDF 导成了 fixed，offset 依然是对的。零位下逐级累加即可。
"""
import math
import re
import sys


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(A, v):
    return tuple(sum(A[i][k] * v[k] for k in range(3)) for i in range(3))


def axis_angle(axis, th):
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


def parse(path):
    s = open(path, encoding="utf-8", errors="ignore").read()

    links = {}
    for m in re.finditer(r'<link\s+name="([^"]+)"(.*?)</link>', s, re.S):
        name, body = m.group(1), m.group(2)
        im = re.search(r"<inertial>(.*?)</inertial>", body, re.S)
        if not im:
            links[name] = (0.0, (0.0, 0.0, 0.0))
            continue
        ib = im.group(1)
        mass = float(re.search(r'<mass\s+value="([^"]+)"', ib).group(1))
        om = re.search(r'<origin\s+xyz="([^"]+)"', ib)
        com = tuple(float(v) for v in om.group(1).split()) if om else (0.0, 0.0, 0.0)
        links[name] = (mass, com)

    joints = []
    for m in re.finditer(r'<joint\s+name="([^"]+)"\s+type="([^"]+)"(.*?)</joint>', s, re.S):
        name, jtype, body = m.group(1), m.group(2), m.group(3)
        om = re.search(r'<origin\s+xyz="([^"]+)"(?:\s+rpy="([^"]+)")?', body)
        am = re.search(r'<axis\s+xyz="([^"]+)"', body)
        pm = re.search(r'<parent\s+link="([^"]+)"', body)
        cm = re.search(r'<child\s+link="([^"]+)"', body)
        if not (om and pm and cm):
            continue
        joints.append({
            "name": name, "type": jtype,
            "xyz": tuple(float(v) for v in om.group(1).split()),
            "rpy": tuple(float(v) for v in om.group(2).split()) if (om and om.group(2)) else (0.0, 0.0, 0.0),
            "axis": tuple(float(v) for v in am.group(1).split()) if am else (0, 0, 1),
            "parent": pm.group(1), "child": cm.group(1),
        })

    chain, cur, seen = [], "base_link", set()
    while True:
        nxt = next((j for j in joints if j["parent"] == cur and j["child"] not in seen), None)
        if nxt is None:
            break
        chain.append(nxt)
        seen.add(nxt["child"])
        cur = nxt["child"]
    return links, chain


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "26工程电机自定义控制器.SLDASM.urdf"
    links, chain = parse(path)

    print("URDF: %s" % path)
    print("链长 %d 节: %s\n" % (len(chain), " -> ".join(j["name"] for j in chain)))

    R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    pos = (0.0, 0.0, 0.0)

    print("%-8s %-10s %-28s %-28s %-22s" % ("关节", "类型", "关节位置(x,y,z) m", "子连杆质心(x,y,z) m", "世界轴"))
    print("-" * 104)
    rows = []
    for j in chain:
        p_joint = tuple(pos[k] + sum(R[k][m] * j["xyz"][m] for m in range(3)) for k in range(3))
        rpy = j.get("rpy", (0.0, 0.0, 0.0))
        Rr = mat_mul(axis_angle((0, 0, 1), rpy[2]),
             mat_mul(axis_angle((0, 1, 0), rpy[1]), axis_angle((1, 0, 0), rpy[0])))
        R = mat_mul(R, Rr)
        pos = p_joint
        a_world = mat_vec(R, j["axis"])

        m, com = links.get(j["child"], (0.0, (0, 0, 0)))
        p_com = tuple(pos[k] + sum(R[k][t] * com[t] for t in range(3)) for k in range(3))

        print("%-8s %-10s (%7.4f,%7.4f,%7.4f)   (%7.4f,%7.4f,%7.4f)  (%5.2f,%5.2f,%5.2f)  m=%.4f" % (
            j["name"], j["type"], p_joint[0], p_joint[1], p_joint[2],
            p_com[0], p_com[1], p_com[2], a_world[0], a_world[1], a_world[2], m))
        rows.append((j["name"], m, p_joint, p_com, a_world))

    print()
    print("=== 零位下的重力矩（Σ m·[(a × (p_com − p_joint))·g]，g=(0,0,-9.80665)）===")
    print()
    gvec = (0.0, 0.0, -9.80665)
    for i, (name, m_i, p_j, p_c, a) in enumerate(rows):
        tot_m, tot_tau = 0.0, 0.0
        for (name2, m2, p_j2, p_c2, _) in rows[i:]:
            tot_m += m2
            r = (p_c2[0] - p_j[0], p_c2[1] - p_j[1], p_c2[2] - p_j[2])
            cr = (a[1] * r[2] - a[2] * r[1],
                  a[2] * r[0] - a[0] * r[2],
                  a[0] * r[1] - a[1] * r[0])
            tot_tau += m2 * (cr[0] * gvec[0] + cr[1] * gvec[1] + cr[2] * gvec[2])
        print("J%-7s 远端总质量 %6.3f kg   τ = %6.3f N·m" % (name, tot_m, tot_tau))


if __name__ == "__main__":
    main()
