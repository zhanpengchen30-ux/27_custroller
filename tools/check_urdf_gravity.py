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
27 版单臂（2026-11-28 实测称重）水平伸直位应得
    力矩幅值 J2≈3.746 / J3≈1.433 / J5≈0.020 N·m，活动质量 1.640 kg。
（CAD 原始 1.4406 / 0.5247、旧臂 2.9420 / 1.0783 均已作废。）
"""
import math
import re
import sys

G = 9.80665

# 固件 gravity_model.c 的段参数（kg / m），与 tools/master_arm.urdf 必须一一对应
# 2026-11-28 起：27 版单臂"单臂自定义控制器11"，由 tools/sw_segments.py 从新 CAD 反算
#
# ★ 2026-11-28 实测称重：J2 以上 1.640 kg、J3 以上 1.2585 kg；
#   J5 输出侧的 J6 电机 0.370 kg 归段C，段B 扣除这部分后为 0.8885 kg。
#   URDF 里仍保留 CAD 原始质量，因此 DENSITY_FIX 设为 1.0，避免重复放大。
#   下面的 m / lc 必须与 Algorithm/gravity_model.c 同步，否则会报假偏差。
DENSITY_FIX = 1.0
SEG = {
    "A": dict(m=0.3815, L=0.1500, lc=0.1233),   # 1.640 - 1.2585
    "B": dict(m=0.8885, L=0.1940, lc=0.0860),
    "C": dict(m=0.3700, L=0.0070, lc=-0.0055),  # J6 电机，质心用 CAD 投影
}
# URDF 仍保留 CAD 原始质量；这里按 link 名替换成实测分段质量，
# 避免用一个统一密度系数把三段同时放大（三段实测倍率并不相同）。
MEASURED_MASS = {"link_segA": SEG["A"]["m"], "link3": SEG["B"]["m"],
                 "link5": SEG["C"]["m"]}
# 固件的仰角符号：θA=q2，θB=θA+g_sign_q3·q3，θC=θB+g_sign_q5·q5
# 沿用 26 版臂已验证值（两版 DIRS 相同）。
# 注意：arm_control.c 的 g_grav_dir_j3 在 2026-11-28 重新拆装/标零后为 -1，
# 与 g_sign_q3 不是同一层；另有 g_grav_sign=-1 总闸。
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
        raw_mass = float(re.search(r'<mass\s+value="([^"]+)"', ib).group(1))
        mass = MEASURED_MASS.get(name, raw_mass * DENSITY_FIX)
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
    # 符号。用【水平伸直位固件模型的符号】当参考来对齐，而不是一律翻成正数：
    # 27 版段C 的 lc 是负的，J5 水平位本来就该是负力矩，硬翻正会掩盖符号错误。
    tau0, order, _, _ = gravity_torques(links, joints, [0.0] * len(rev))
    fw0 = firmware_model(0, 0, 0)
    sgn = {}
    ref_by_idx = {1: fw0[0], 2: fw0[1], 4: fw0[2]}  # URDF joint1..6 中的位置
    for k, jn in enumerate(order):
        ref = ref_by_idx.get(k, 0.0)
        sgn[jn] = 1.0 if (tau0[jn] >= 0) == (ref >= 0) else -1.0

    # 姿态用三段仰角 θA/θB/θC 描述，再各自换算成 URDF 和固件的关节角
    cases = [
        ("全部水平（伸直）", 0, 0, 0),
        ("三段一起抬 45°", 45, 45, 45),
        ("大臂 50° 前臂 -40° 末端 -75°", 50, -40, -75),
        ("大臂 75° 前臂 60° 末端 30°", 75, 60, 30),
        ("过竖直前 89.9°", 89.9, 89.9, 89.9),
        ("竖直 90°", 90, 90, 90),
        ("过竖直后 90.1°", 90.1, 90.1, 90.1),
        ("全部向另一侧水平", -180, -180, -180),
        ("截图姿态", -176.54, -176.97, -182.23),
        ("大臂竖直而小臂弯折", 90, 50, 40),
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
    print("注意：master_arm.urdf 是平面简化模型，未包含段B 约 46.9 mm 横向偏置；")
    print("      真实 CAD 的 J4 重力矩不为 0，当前固件该部分保持关闭。")


if __name__ == "__main__":
    main()
