#!/usr/bin/env python3
"""从一次或多次 EmberProbe 静态保持采样拟合 J2/J3 集总重力参数。"""

import argparse
import csv
from datetime import datetime
import math

G = 9.80665
CURRENT_K = (0.2358, 0.1482, -0.0020)
CURRENT_SCALE = (0.87, 1.20)
# 与固件当前 g_grav_sign × g_grav_dir_j2/j3 一致。
TORQUE_SIGNS = (-1.0, 1.0)

KP_MIN = 1.0
V_MAX = 0.03
POSE_TOL = 0.02
FF_MAX = 0.05
MAX_GAP_S = 5.0
# 换姿态时的漂移远大于"整定过程中的下垂"，判据只用来防整段被拖动。
SPLIT_TOL = 0.15
MIN_HOLD_S = 5.0
SETTLE_S = 1.0
MIN_SAMPLES = 20
CREEP_MAX = 0.02

ANGLE_COLS = ("g_thA_deg", "g_thB_deg", "g_thC_deg")
RAW_ANGLE_COLS = ("g_arm.q[1]", "g_arm.q[2]", "g_arm.q[4]")
KP_COLS = ("g_arm.motors[1].kp", "g_arm.motors[2].kp")
VEL_COLS = ("g_arm.v[1]", "g_arm.v[2]")
TORQUE_COLS = ("g_arm.motors[1].tor", "g_arm.motors[2].tor")
FF_COLS = ("g_arm.motors[1].t_ff", "g_arm.motors[2].t_ff")
ONLINE_COLS = ("g_arm.is_online[1]", "g_arm.is_online[2]", "g_arm.is_online[4]")


def median(values):
    ordered = sorted(values)
    size = len(ordered)
    middle = size // 2
    return ordered[middle] if size % 2 else 0.5 * (ordered[middle - 1] + ordered[middle])


def trend_per_second(times, values):
    count = len(times)
    mean_t = math.fsum(times) / count
    mean_v = math.fsum(values) / count
    variance = math.fsum((t - mean_t) ** 2 for t in times)
    if variance <= 0.0:
        return 0.0
    return math.fsum((t - mean_t) * (v - mean_v) for t, v in zip(times, values)) / variance


def read_poses(path):
    poses = []
    hold = []
    diagnostics = []

    def finish_hold():
        if not hold or hold[-1][0] - hold[0][0] < MIN_HOLD_S:
            return
        span = hold[-1][0] - hold[0][0]
        # 只取段尾：松手后 3~4 s 仍在缓慢下垂，均值会被整定段带偏，
        # 因此用尾部样本的中位数，并记录力矩漂移供判断是否真正静止。
        start = hold[0][0] + max(SETTLE_S, 0.5 * span)
        tail = [row for row in hold if row[0] >= start]
        if len(tail) < MIN_SAMPLES:
            return
        means = tuple(median([row[i] for row in tail]) for i in range(1, 6))
        creep = trend_per_second([row[0] for row in tail], [row[4] for row in tail])
        poses.append((*means, len(tail)))
        diagnostics.append((len(poses), span, start - hold[0][0], len(tail), creep))

    with open(path, newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f"{path} 是空文件")
        columns = {name.strip().split(" [", 1)[0]: name for name in reader.fieldnames}
        use_model_angles = all(name in columns for name in ANGLE_COLS)
        angle_cols = ANGLE_COLS if use_model_angles else RAW_ANGLE_COLS
        # 兼容旧导出只有 J2 kp 的格式。新采样应包含两轴 kp 和 t_ff。
        kp_cols = KP_COLS if KP_COLS[1] in columns else KP_COLS[:1]
        required = ("time", *angle_cols, *kp_cols, *VEL_COLS, *TORQUE_COLS)
        missing = [name for name in required if name not in columns]
        if missing:
            raise ValueError(f"{path} 缺少列 {', '.join(missing)}")
        optional = (*FF_COLS, *ONLINE_COLS, "g_arm.v[4]", "g_grav_stat")
        optional = [name for name in optional if name in columns]
        if not use_model_angles:
            print(f"{path} 使用原始 q，按固件默认零位和角度方向计算角度。")
        if kp_cols != KP_COLS or any(name not in columns for name in FF_COLS):
            print(f"{path} 缺少部分 kp/t_ff，采样时需确认 J2/J3 均在静态保持、前馈已归零。")

        for row in reader:
            try:
                time = datetime.fromisoformat(row[columns["time"]].replace("Z", "+00:00")).timestamp()
                values = {name: float(row[columns[name]]) for name in required[1:] + tuple(optional)}
                valid = all(math.isfinite(value) for value in values.values())
                valid = valid and all(values[name] >= KP_MIN for name in kp_cols)
                valid = valid and all(abs(values.get(name, 0.0)) <= V_MAX
                                      for name in (*VEL_COLS, "g_arm.v[4]"))
                valid = valid and all(abs(values.get(name, 0.0)) <= FF_MAX for name in FF_COLS)
                valid = valid and all(values.get(name, 1.0) == 1.0 for name in ONLINE_COLS)
                # arm_control.c 的限幅、斜坡、全局停止及热降额标志。
                valid = valid and not (int(values.get("g_grav_stat", 0.0)) & 0x186)
            except (ValueError, TypeError, AttributeError, OverflowError):
                valid = False

            if not valid:
                # 单帧无效（速度噪声/瞬时丢帧）直接跳过，不打断整段保持；
                # 真正换姿态会由下面的角度漂移判据切段。
                continue

            angles = tuple(values[name] for name in angle_cols)
            if use_model_angles:
                angles = tuple(math.radians(angle) for angle in angles)
            else:
                q2, q3, q5 = angles
                angles = (q2, q2 - q3, q2 - q3 + q5)
            if hold and (not 0 <= time - hold[-1][0] <= MAX_GAP_S
                         or any(abs(a - b) > SPLIT_TOL for a, b in zip(angles, hold[0][1:4]))):
                finish_hold()
                hold.clear()
            hold.append((time, *angles, *(values[name] for name in TORQUE_COLS)))

    finish_hold()
    print(f"{path} 获得 {len(poses)} 个有效静态保持段。")
    drifting = [item for item in diagnostics if abs(item[4]) > CREEP_MAX]
    if drifting:
        print(f"有 {len(drifting)} 段在取样窗内仍在下垂（|dτ/dt|>{CREEP_MAX} N·m/s），"
              "拟合会被摩擦带偏。常见根因是标定模式阻尼太小（走的是 g_drag_kd），"
              "换成 g_calib_kd 3~5 后重采:")
        for index, span, offset, count, creep in drifting:
            print(f"  姿态{index}  段长 {span:.1f}s  尾部{count:3d}点(从{offset:.1f}s起)  "
                  f"dτ/dt={creep:+.4f} N·m/s")
    return poses


def merge_repeated_poses(holds):
    groups = []
    for hold in holds:
        for group in groups:
            reference = group[0]
            differences = [math.remainder(a - b, math.tau) for a, b in zip(hold[:3], reference[:3])]
            if all(abs(value) <= POSE_TOL for value in differences):
                angles = [angle + delta for angle, delta in zip(reference[:3], differences)]
                group.append((*angles, *hold[3:]))
                break
        else:
            groups.append([hold])

    poses = []
    for group in groups:
        sample_count = sum(hold[-1] for hold in group)
        means = [
            math.fsum(hold[i] * hold[-1] for hold in group) / sample_count
            for i in range(5)
        ]
        poses.append((*means, sample_count))
    return poses


def solve(matrix, rhs):
    size = len(rhs)
    augmented = [row + [value] for row, value in zip(matrix, rhs)]
    tolerance = max(matrix[i][i] for i in range(size)) * 1e-8
    for column in range(size):
        pivot = max(range(column, size), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) <= tolerance:
            raise ValueError("姿态覆盖不足，无法稳定区分参数。多改变 J2/J3 角度。"
                             "若 J5 角度变化小，可加 --fix-k3 -0.0020。")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        for row in range(column + 1, size):
            factor = augmented[row][column] / augmented[column][column]
            for j in range(column, size + 1):
                augmented[row][j] -= factor * augmented[column][j]

    result = [0.0] * size
    for i in reversed(range(size)):
        remainder = sum(augmented[i][j] * result[j] for j in range(i + 1, size))
        result[i] = (augmented[i][-1] - remainder) / augmented[i][i]
    return result


def fit(poses, with_offsets, fixed_k3):
    k_count = 3 if fixed_k3 is None else 2
    size = k_count + 2 * with_offsets
    matrix = [[0.0] * size for _ in range(size)]
    rhs = [0.0] * size

    for th_a, th_b, th_c, t2, t3, _ in poses:
        c_a, c_b, c_c = math.cos(th_a), math.cos(th_b), math.cos(th_c)
        features = ((c_a, c_b, c_c), (0.0, c_b, c_c))
        for axis, (feature, torque, sign) in enumerate(zip(features, (t2, t3), TORQUE_SIGNS)):
            row = list(feature[:k_count])
            y = torque / G
            if fixed_k3 is not None:
                y -= sign * fixed_k3 * c_c
            row = [sign * value for value in row]
            if with_offsets:
                row.extend((float(axis == 0), float(axis == 1)))
            for i in range(size):
                rhs[i] += row[i] * y
                for j in range(size):
                    matrix[i][j] += row[i] * row[j]

    result = solve(matrix, rhs)
    k = result[:k_count] if fixed_k3 is None else [*result[:k_count], fixed_k3]
    offsets = tuple(value * G for value in result[k_count:]) if with_offsets else (0.0, 0.0)
    return k, offsets


def residual(pose, k, offsets, scales=(1.0, 1.0)):
    th_a, th_b, th_c, t2, t3, _ = pose
    distal = k[1] * math.cos(th_b) + k[2] * math.cos(th_c)
    p2 = scales[0] * (-G * (k[0] * math.cos(th_a) + distal) + offsets[0])
    p3 = scales[1] * (G * distal + offsets[1])
    return t2 - p2, t3 - p3


def rms(errors):
    return tuple(math.sqrt(math.fsum(e * e for e in axis) / len(axis))
                 for axis in zip(*errors))


def validate(poses, with_offsets, fixed_k3):
    errors = []
    for i, pose in enumerate(poses):
        k, offsets = fit(poses[:i] + poses[i + 1:], with_offsets, fixed_k3)
        errors.append(residual(pose, k, offsets))
    return rms(errors)


def report(poses, label, k, offsets, holdout):
    err = rms([residual(pose, k, offsets) for pose in poses])
    print(f"\n{label}")
    print(f"K1={k[0]:.6f}  K2={k[1]:.6f}  K3={k[2]:.6f} kg·m")
    print(f"电机坐标偏置 J2={offsets[0]:+.4f}  J3={offsets[1]:+.4f} N·m")
    print(f"拟合 RMS J2/J3 {err[0]:.3f}/{err[1]:.3f} N·m")
    if holdout is not None:
        print(f"逐姿态留出 RMS J2/J3 {holdout[0]:.3f}/{holdout[1]:.3f} N·m")
    if k[0] <= 0 or k[1] <= 0:
        print("K1/K2 非正，检查实机符号、零位与姿态覆盖。")
    if max(holdout or err) > 0.15:
        print("残差超过 0.15 N·m，检查姿态覆盖和外力后再评估。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+", help="一个或多个 EmberProbe CSV 文件")
    parser.add_argument("--fix-k3", type=float, metavar="KG_M",
                        help="将 K3 固定为给定值，适用于 J5 姿态变化小的采样")
    args = parser.parse_args()
    if args.fix_k3 is not None and not math.isfinite(args.fix_k3):
        parser.error("--fix-k3 必须是有限数值")

    try:
        holds = [pose for path in args.csv for pose in read_poses(path)]
        poses = merge_repeated_poses(holds)
        print(f"共 {len(holds)} 个保持段，合并后 {len(poses)} 个独立姿态。")
        if len(poses) < 3:
            raise ValueError("至少采 3 个不同姿态才能初步拟合。等待前馈归零后松手采样。")
        if len(poses) < 6:
            print("当前姿态较少，结果仅供诊断。建议补足 6 个以上独立姿态再验收。")
        baseline = rms([residual(pose, CURRENT_K, (0.0, 0.0), CURRENT_SCALE) for pose in poses])
        print(f"\n当前固件默认参数 RMS J2/J3 {baseline[0]:.3f}/{baseline[1]:.3f} N·m")
        results = []
        for with_offsets, label in ((False, "无偏置"), (True, "带偏置")):
            k, offsets = fit(poses, with_offsets, args.fix_k3)
            try:
                holdout = validate(poses, with_offsets, args.fix_k3)
            except ValueError:
                holdout = None
                print(f"\n{label}模型逐姿态留出时参数不可分，需补采独立姿态。")
            report(poses, label, k, offsets, holdout)
            results.append((k, offsets))

        base_k, _ = results[0]
        offset_k, offsets = results[1]
        print("\n加入偏置后的 K 变化（kg·m，百分比以无偏置结果为基准）")
        for i, (base, candidate) in enumerate(zip(base_k, offset_k), 1):
            percent = f"{abs(candidate - base) / abs(base):.1%}" if abs(base) >= 1e-6 else "基准近零"
            print(f"K{i} {candidate - base:+.6f}  {percent}")
        print("\n姿态      θA      θB      θC       J2实测  J3实测    无偏置残差     带偏置残差")
        for i, pose in enumerate(poses, 1):
            a, b, c, t2, t3, n = pose
            base_err = residual(pose, *results[0])
            offset_err = residual(pose, *results[1])
            print(f"{i:2d} ({n:3d}) {math.degrees(a):7.1f} {math.degrees(b):7.1f} {math.degrees(c):7.1f}"
                  f"  {t2:+7.3f} {t3:+7.3f}   {base_err[0]:+6.3f}/{base_err[1]:+6.3f}"
                  f"   {offset_err[0]:+6.3f}/{offset_err[1]:+6.3f}")
        print("\n如选用带偏置模型，按当前轴方向换算为固件模型坐标（N·m）")
        print(f"g_grav_offset_j2={offsets[0]:+.6f}  g_grav_offset_j3={-offsets[1]:+.6f}")
        print("拟合使用电机绝对力矩，试跑拟合参数时将 g_scale_j2 和 g_scale_j3 设为 1。")
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
