#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
用 URDF 独立算一遍重力矩，和固件里的三段模型对比。

原理（纯刚体力学，不需要 Pinocchio）：
    对每个转动关节 i，绕轴 a_i（世界系）转动，会带动远端所有连杆的质心；
    质心 p_j 对 q_i 的偏导 = a_i × (p_j - o_i)
    所以   tau_i = Σ_j  m_j · [a_i × (p_j - o_i)] · g_vec
    其中 g_vec = (0, 0, -9.81)
    只有 i 的远端连杆参与：近端连杆不随 q_i 动，偏导恒为 0。

三件必须做对的事（前两版都错在这里）：
    1. fixed 关节也要走 FK，否则挂在 fixed 子 link 上的质量（段A）整个漏掉
    2. <link name="x"/> 自闭合写法是合法 URDF，不能用 "…</link>" 配对去抓
    3. 固件的比较列要用 gravity_model.c 现在的段参数，不是早期猜的 0.075 那组

用法：
    python tools/check_urdf_gravity.py tools/master_arm.urdf
水平伸直位应得 τ_J2=2.9420 / τ_J3=1.0783 / τ_J5=0.0328，总质量 2.0086 kg。
"""
import math
import re
import sys

G = 9.80665

# 固件 gravity_model.c 的段参数（kg / m），与 tools/master_arm.urdf 必须一一对应
SEG = {
    "A": dict(m=0.3172, L=0.1500, lc=0.1417),
    "B": dict(m=0.6227, L=0.1540, lc=0.0860),
    "C": dict(m=0.3446, L=0.0348, lc=0.0097),
}
# 固件的仰角符号：θA=q2，θB=θA+g_sign_q3·q3，θC=θB+g_sign_q5·q5
SIGN_Q3, SIGN_Q5 = -1.0, +1.0


def _nums(attrs, key, default):
    m = re.search(key + r'="([^"]+)"', attrs)
    return tuple(float(v) for v in m.group(1).split()) if m else default


def load_urdf(path):
    """解析 link 的 mass/inertial origin 和 joint 的 origin/axis/parent/child"""
    s = open(path, encoding="utf-8").read()
    s = re.sub(r"<!--.*?-->", "", s, flags=re.S)

    links = {}
    for m in re.finditer(r'<link\s+name="([^"]+)"\s*(?:/>|>(.*?)</link>)', s, re.S):
        name, body = m.group(1), m.group(2) or ""
        im = re.search(r"<inertial>(.*?)</inertial>", body, re.S)
        if not im:
            links[name] = (0.0, (0.0, 0.0, 0.0))
            continue
        ib = im.group(1)
        mass = float(re.search(r'<mass\s+value="([^"]+)"', ib).group(1))
        om = re.search(r"<origin([^/>]*)/?>", ib)
        com = _nums(om.group(1), "xyz", (0.0, 0.0, 0.0)) if om else (0.0, 0.0, 0.0)
        links[name] = (mass, com)

    joints = []
    for m in re.finditer(r'<joint\s+name="([^"]+)"\s+type="([^"]+)"(.*?)</joint>', s, re.S):
        name, jtype, body = m.group(1), m.group(2), m.group(3)
        om = re.search(r"<origin([^/>]*)/?>", body)
        xyz = _nums(om.group(1), "xyz", (0.0, 0.0, 0.0)) if om else (0.0, 0.0, 0.0)
        rpy = _nums(om.group(1), "rpy", (0.0, 0.0, 0.0)) if om else (0.0, 0.0, 0.0)
        am = re.search(r'<axis\s+xyz="([^"]+)"', body)
        axis = tuple(float(v) for v in am.group(1).split()) if am else (0.0, 0.0, 0.0)
        joints.append(dict(
            name=name, type=jtype, xyz=xyz, rpy=rpy, axis=axis,
            parent=re.search(r'<parent\s+link="([^"]+)"', body).group(1),
            child=re.search(r'<child\s+link="([^"]+)"', body).group(1),
        ))
    return links, joints


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(A, v):
    return tuple(sum(A[i][k] * v[k] for k in range(3)) for i in range(3))


def rot_axis(axis, th):
    """绕单位轴 axis 旋转 th（罗德里格公式）"""
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-9:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(th), math.sin(th)
    C = 1 - c
    return [
        [c + x * x * C,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C,     y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ]


def rot_rpy(rpy):
    """URDF 约定：rpy = Rz(yaw)·Ry(pitch)·Rx(roll)"""
    r, p, y = rpy
    return mm(rot_axis((0, 0, 1), y), mm(rot_axis((0, 1, 0), p), rot_axis((1, 0, 0), r)))


def forward_kinematics(links, joints, q_rev):
    """整树 FK。返回 link 位姿、每个转动关节的世界轴/轴心、每个 link 的上游转动关节集合"""
    by_parent = {}
    for j in joints:
        by_parent.setdefault(j["parent"], []).append(j)
    by_child = {j["child"]: j for j in joints}

    ident = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    frames = {"base_link": (ident, (0.0, 0.0, 0.0))}
    jinfo, order, k = {}, ["base_link"], 0
    while order:
        cur = order.pop(0)
        Rc, pc = frames[cur]
        for j in by_parent.get(cur, []):
            pj = tuple(pc[n] + sum(Rc[n][t] * j["xyz"][t] for t in range(3)) for n in range(3))
            Rj = mm(Rc, rot_rpy(j["rpy"]))
            if j["type"] == "revolute":
                if k >= len(q_rev):
                    break
                jinfo[j["name"]] = (pj, mv(Rj, j["axis"]))
                Rj = mm(Rj, rot_axis(j["axis"], q_rev[k]))
                k += 1
            frames[j["child"]] = (Rj, pj)
            order.append(j["child"])

    ancestors = {}
    for name in frames:
        cur, rev = name, []
        while cur in by_child:
            j = by_child[cur]
            if j["type"] == "revolute":
                rev.append(j["name"])
            cur = j["parent"]
        ancestors[name] = set(rev)
    return frames, jinfo, ancestors


def gravity_torques(links, joints, q_rev):
    frames, jinfo, ancestors = forward_kinematics(links, joints, q_rev)
    gvec = (0.0, 0.0, -G)
    coms = []
    for name, (Rl, pl) in frames.items():
        m, com = links.get(name, (0.0, (0, 0, 0)))
        if m <= 1e-9:
            continue
        pc = tuple(pl[n] + sum(Rl[n][t] * com[t] for t in range(3)) for n in range(3))
        coms.append((name, m, pc, ancestors[name]))

    total_mass = sum(m for _, m, _, _ in coms)
    tau, order = {}, [j["name"] for j in joints if j["type"] == "revolute"]
    for jn in order:
        o, a = jinfo[jn]
        tot = 0.0
        for _, m, p, anc in coms:
            if jn not in anc:
                continue
            r = tuple(p[n] - o[n] for n in range(3))
            cr = (a[1] * r[2] - a[2] * r[1],
                  a[2] * r[0] - a[0] * r[2],
                  a[0] * r[1] - a[1] * r[0])
            tot += m * sum(cr[n] * gvec[n] for n in range(3))
        tau[jn] = tot
    return tau, order, jinfo, total_mass


def firmware_model(thA, thB, thC):
    """gravity_model.c 的三段模型，逐字对应 Arm_CalcGravityTorque"""
    A, B, C = SEG["A"], SEG["B"], SEG["C"]
    cA, cB, cC = (math.cos(math.radians(x)) for x in (thA, thB, thC))
    t2 = G * (A["m"] * A["lc"] * cA
              + B["m"] * (A["L"] * cA + B["lc"] * cB)
              + C["m"] * (A["L"] * cA + B["L"] * cB + C["lc"] * cC))
    t3 = G * (B["m"] * B["lc"] * cB + C["m"] * (B["L"] * cB + C["lc"] * cC))
    t5 = G * C["m"] * C["lc"] * cC
    return t2, t3, t5


def k_values():
    """三段仰角余弦的系数：水平伸直时 τ_J2 = K1+K2+K3"""
    A, B, C = SEG["A"], SEG["B"], SEG["C"]
    return (G * (A["m"] * A["lc"] + (B["m"] + C["m"]) * A["L"]),
            G * (B["m"] * B["lc"] + C["m"] * B["L"]),
            G * C["m"] * C["lc"])


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "tools/master_arm.urdf"
    links, joints = load_urdf(path)
    rev = [j["name"] for j in joints if j["type"] == "revolute"]
    print("URDF: %s" % path)
    print("转动关节 %d 个: %s" % (len(rev), " -> ".join(rev)))

    _, _, _, tm = gravity_torques(links, joints, [0.0] * len(rev))
    print("挂上活动的总质量 %.4f kg" % tm)
    K1, K2, K3 = k_values()
    print("固件系数 K1=%.4f K2=%.4f K3=%.4f  （水平伸直 τ_J2 上限 %.4f）" % (K1, K2, K3, K1 + K2 + K3))
    print()

    # URDF 的力矩符号跟着世界系轴走，固件的跟着电机方向约定走，两边可能整体差一个
    # 符号。用水平伸直位把每个关节的符号对齐一次，之后比带符号的值，这样越过
    # 90° 后 cos 变号的行为也一起在检查里，不会被 abs() 抹平。
    tau0, order, _, _ = gravity_torques(links, joints, [0.0] * len(rev))
    sgn = {}
    for jn in order:
        sgn[jn] = 1.0 if tau0[jn] >= 0 else -1.0

    # 姿态用三段仰角 θA/θB/θC 描述，再各自换算成 URDF 和固件的关节角
    cases = [
        ("全部水平（伸直）", 0, 0, 0),
        ("三段一起抬 45°", 45, 45, 45),
        ("大臂 50° 前臂 -40° 末端 -100°", 50, -40, -100),
        ("大臂 90° 前臂 90° 末端 90°", 90, 90, 90),
    ]
    print("%-32s %-24s %-24s" % ("姿态 [J2,J3,J5]", "URDF N·m", "固件模型 N·m"))
    print("-" * 84)
    worst = 0.0
    for name, a, b, c in cases:
        # URDF 里三个俯仰轴同向，仰角直接相加；固件的 g_sign_q3=-1 在这里换算掉
        q = [0.0, math.radians(a), math.radians(b - a), 0.0, math.radians(c - b), 0.0]
        q = q[:len(rev)]
        tau, order, _, _ = gravity_torques(links, joints, q)
        fw = firmware_model(a, b, c)
        ur = [sgn[order[i]] * tau[order[i]] for i in (1, 2, 4)]
        worst = max(worst, max(abs(u - f) for u, f in zip(ur, fw)))
        print("%-32s %7.4f %7.4f %7.4f    %7.4f %7.4f %7.4f" % (name, *ur, *fw))
    print()
    print("最大偏差 %.4f N·m" % worst)
    print("偏差 ≈ 0 => URDF 的关节位置/轴向/质量与固件模型一致，可直接喂 Pinocchio 做正式辨识")
    print("偏差明显 => 先查 URDF 的 origin/axis 和挂了哪段质量，不要动固件参数")


if __name__ == "__main__":
    main()
