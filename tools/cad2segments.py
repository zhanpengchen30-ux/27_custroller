#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cad2segments.py —— 从 CAD2URDF 导出（robot.urdf，带真实逐 link 质量/质心）
算重力模型要的三段参数，并且把【面内横向偏心】单独算出来。

为什么要单独算横向偏心：
    固件模型只有 cos(th) 项，也就是只认"质心在关节轴线上的投影 lc"。
    质心真正离轴线还有一段垂直距离 d，其中落在俯仰平面里的那一份，
    产生的力矩是 sin(th) 形状 —— 水平姿态(th=0)时为 0，
    大臂竖直(th=90°)时最大。这正是"0~90° 撑得住、过 90° 就往前倒"
    在模型里完全没有的那一项。

用法：python tools/cad2segments.py [robot.urdf 路径]
"""
import math
import sys
import xml.etree.ElementTree as ET

DEF_URDF = (r"D:\Users\ThinkPad\Desktop\26\26工程 自定义控制器"
            r"\26工程 自定义控制器\local_mw0fx67x_lda1mb_urdf_stl\robot.urdf")
G = 9.80665


def rpy_to_R(r, p, y):
    """URDF rpy = Rz(yaw)*Ry(pitch)*Rx(roll)"""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr],
    ]


def matvec(M, v):
    return [sum(M[i][j]*v[j] for j in range(3)) for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def dot(a, b):
    return sum(a[i]*b[i] for i in range(3))


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return [x/n for x in a] if n > 1e-12 else [0.0, 0.0, 0.0]


def parse(path):
    root = ET.parse(path).getroot()
    links = {}
    for l in root.findall('link'):
        name = l.get('name')
        i = l.find('inertial')
        m = float(i.find('mass').get('value'))
        xyz = [float(x) for x in i.find('origin').get('xyz').split()]
        links[name] = {'m': m, 'com': xyz}
    joints = []
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(x) for x in o.get('xyz').split()] if o is not None else [0, 0, 0]
        rpy = [float(x) for x in o.get('rpy').split()] if o is not None else [0, 0, 0]
        a = j.find('axis')
        ax = [float(x) for x in a.get('xyz').split()] if a is not None else [0, 0, 1]
        joints.append({'name': j.get('name'), 'type': j.get('type'),
                       'parent': j.find('parent').get('link'),
                       'child': j.find('child').get('link'),
                       'xyz': xyz, 'rpy': rpy, 'axis': ax})
    return links, joints


def fk_zero(links, joints):
    """零位（所有关节角 0）下每个 link 的世界变换。"""
    T = {'base_link': {'R': [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 'p': [0, 0, 0]}}
    for j in joints:
        if j['child'] in T:
            continue
        pt = T.get(j['parent'])
        if pt is None:
            continue
        Rl = rpy_to_R(*j['rpy'])
        T[j['child']] = {
            'R': [[sum(Rl[i][k]*pt['R'][k][j2] for k in range(3)) for j2 in range(3)]
                  for i in range(3)],
            'p': add(matvec(pt['R'], j['xyz']), pt['p']),
        }
    return T


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else DEF_URDF
    links, joints = parse(path)
    T = fk_zero(links, joints)

    print('=== 零位关节轴（世界系）===')
    for k, j in enumerate(joints, start=1):
        Rw = T[j['child']]['R']
        aw = unit(matvec(Rw, j['axis']))
        print(f'  joint{k} {j["name"]:16s} axis=({aw[0]:+.4f},{aw[1]:+.4f},{aw[2]:+.4f})'
              f'  origin=({T[j["child"]]["p"][0]:+.4f},{T[j["child"]]["p"][1]:+.4f},'
              f'{T[j["child"]]["p"][2]:+.4f})')

    print('\n=== 零位各 link 质心（世界系）===')
    total = 0.0
    for name in [j['child'] for j in joints]:
        m = links[name]['m']
        c = add(matvec(T[name]['R'], links[name]['com']), T[name]['p'])
        total += m
        print(f'  {name:10s} m={m:.5f}  ({c[0]:+.4f},{c[1]:+.4f},{c[2]:+.4f})')
    print(f'  活动件合计 m = {total - links["base_link"]["m"]:.5f} kg'
          f'（含 base {total:.5f}）')

    print('\n=== 三段质心分解 ===')
    print('    lc = 质心在"近端轴→远端轴"连线上的投影 → 固件模型用的，产生 cos 项')
    print('    e  = 垂直分量里的【竖直】那一份（+ = 轴线上方）')
    print('         → 产生 sin 项：水平时 0，竖直时最大，固件模型完全没有')
    print('    phi = atan(e/lc) → 模型过零点与真实过零点的角度差')

    orgs = [T[j['child']]['p'] for j in joints]
    UP = [0.0, 0.0, 1.0]

    # 段的划分：(段名, 近端轴下标, 远端轴下标, link 起始下标, link 结束下标)。
    # link joints[k]['child'] 挂在 joints[k] 的轴上、延伸到下一个轴。
    # 轴间距认得出来：j2→j3 = 0.1500（大臂），j3→j5 = 0.1655（小臂）。
    seg_defs = [('A', 1, 2, 1, 2), ('B', 2, 4, 2, 4), ('C', 4, 5, 4, 6)]
    for label, i_near, i_far, k_from, k_to in seg_defs:
        o_n, o_f = orgs[i_near], orgs[i_far]
        L_vec = sub(o_f, o_n)
        L = norm(L_vec)
        u = unit(L_vec)
        kids = [joints[k]['child'] for k in range(k_from, k_to)]
        ms = 0.0
        com = [0.0, 0.0, 0.0]
        for nm in kids:
            m = links[nm]['m']
            c = add(matvec(T[nm]['R'], links[nm]['com']), T[nm]['p'])
            ms += m
            com = add(com, [m*x for x in c])
        if ms <= 0:
            continue
        com = [x/ms for x in com]
        r = sub(com, o_n)
        lc = dot(r, u)
        perp = sub(r, [lc*x for x in u])
        e = dot(perp, UP)
        d_roll = norm(sub(perp, [e*x for x in UP]))
        phi = math.degrees(math.atan2(e, lc))
        R = math.hypot(lc, e)
        print(f'\n  段{label}  links={kids}  L(轴间距) = {L:.4f} m   m = {ms:.5f} kg')
        print(f'    lc  = {lc:+.4f} m   e = {e:+.4f} m   水平横向(进 J4) = {d_roll:.4f} m')
        print(f'    phi = {phi:+.1f}°   R = sqrt(lc²+e²) = {R:.4f} m'
              f'   比 lc 大 {(R/abs(lc)-1)*100:+.1f}%')
        print(f'    用 SW 质量时 sin 项幅值 m·g·e = '
              f'{G*ms*e:+.4f} N·m（竖直时最大，水平时 0）')


if __name__ == '__main__':
    main()
