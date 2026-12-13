#!/usr/bin/env python3
"""从 URDF 生成 inc/ArmParams.hpp（重力补偿用的紧凑参数表）。

用法：
    python3 tools/gen_arm_params.py                      # 用默认 URDF
    python3 tools/gen_arm_params.py path/to/robot.urdf   # 指定

默认输入：../../A_Model/robot_with_inertial.urdf
（没有 inertial 的 robot.urdf 也能生成，但质量全是 0，重力项恒为 0）

为什么生成成 .hpp 而不是运行时解析 URDF：
    1kHz 的 worker 线程里不能有 XML 解析、内存分配、文件 IO；
    参数是常量，编进可执行文件最省事，也不会因为路径/环境变量在别的机器上跑挂。
"""

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # DM_ARM/
DEFAULT_URDF = ROOT.parent / "A_Model" / "robot_with_inertial.urdf"
OUT = ROOT / "inc" / "ArmParams.hpp"

# ── 电机侧 ↔ 模型关节侧的换算 ──────────────────────────────────────────────
# main.cpp 的 can0_rx_callback 现在写进 g_arm 的已经是“关节侧角度”：
# 减掉 fk_reset_angle、J2/J4 取负、J3 除过 1.5，和 cs.c 的 fk_motor_angle 对齐。
# 所以这里只剩两件事要管：
#   1) 符号   —— g_arm 的正方向对不对得上 URDF 的关节正方向
#   2) 零点残差 —— cs.c 的零位与 URDF 零位之间还差多少
# 角度和力矩各一组，互不干扰：改传动比只动 TORQUE_SCALE。
# 轴反向（电机正方向与 URDF 相反）时，角度/力矩必须成对取负，二选一：
#   (a) 取负放在 main.cpp 回调 → ANGLE_SCALE= 1，TORQUE_SCALE=-1（J2、J4）
#   (b) 取负放在 scale 表     → ANGLE_SCALE=-1，TORQUE_SCALE=-1（J5）
ANGLE_SCALE = [1.0, 1.0, 1.0, 1.0, -1.0, 1.0]   # q_joint = kAngleScale * q_motor + kAngleOffset
# 台大 DH 零位 ↔ CAD 零位（用户 m00804：CAD 里 joint2 转 -160°、joint3 转 +76° 就是台大零位）。
# 含义是 q_motor = 0 时 q_urdf 应该等于下面这组值；J1/J4/J5/J6 两套零位重合。
ANGLE_OFFSET = [0.0, -2.7925268, 1.3264502, 0.0, 0.0, 0.0]
TORQUE_SCALE = [1.0, -1.0, 1.5, -1.0, -1.0, 1.0]   # tau_motor = tau_joint / kTorqueScale；-1 = 轴反向（J2/J4 取负在 main.cpp，J5 在此表取负）
TORQUE_LIMIT = [28.0, 120.0, 28.0, 10.0, 10.0, 10.0]   # MIT 帧的 T_MAX，见 main.cpp

# 连杆质量修正：URDF inertial 漏了关节电机/减速器质量，按真机重力补偿实测放大。
#   Joint_2（上臂）：J2 保持力矩实测 +5.0 N·m vs 模型 +3.79 N·m，折算 Link_2 质量 ×1.6347（0.776 → 1.268 kg）。
MASS_SCALE = {"Joint_2": 1.6347}


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rpy_to_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ]


def fnum(x):
    return f"{x:.9g}f"


def dnum(x):
    """double 常量：全精度、无后缀"""
    return f"{x:.12g}"


def vec(v):
    return "{" + ", ".join(dnum(x) for x in v) + "}"


def dnum(x):
    """给 double 常量用的干净写法（不用 f 后缀）"""
    return f"{x:.12g}"


def main():
    urdf = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_URDF
    if not urdf.exists():
        sys.exit(f"找不到 URDF: {urdf}")

    root = ET.parse(urdf).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = {j.get("name"): j for j in root.findall("joint")}
    children = {}
    for j in joints.values():
        children.setdefault(j.find("parent").get("link"), []).append(j.get("name"))

    # 根 link = 从来没当过任何 joint 的 child 的那个
    child_links = {j.find("child").get("link") for j in joints.values()}
    roots = [n for n in links if n not in child_links]
    if len(roots) != 1:
        sys.exit(f"URDF 树应该只有一个根 link，实际 {roots}")
    robot_link = roots[0]

    # 广度优先：保证父关节一定排在子关节前面
    order = []
    queue = [robot_link]
    while queue:
        link = queue.pop(0)
        for jn in children.get(link, []):
            order.append(jn)
            queue.append(joints[jn].find("child").get("link"))

    if not order:
        sys.exit("URDF 里没有任何 joint")

    # joint name -> 下标
    idx = {n: i for i, n in enumerate(order)}
    # link name -> 承载它的关节（根 link 没有）
    link_joint = {}
    for jn, j in joints.items():
        link_joint[j.find("child").get("link")] = jn

    rows, mass_total = [], 0.0
    for jn in order:
        j = joints[jn]
        par_link = j.find("parent").get("link")
        parent = idx[link_joint[par_link]] if par_link in link_joint else -1

        o = j.find("origin")
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if o is not None:
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]

        axis_el = j.find("axis")
        axis = [0.0, 0.0, 1.0] if axis_el is None else [float(v) for v in axis_el.get("xyz", "0 0 1").split()]
        n = math.sqrt(sum(a * a for a in axis))
        axis = [a / n for a in axis] if n > 0 else [0.0, 0.0, 1.0]

        child = j.find("child").get("link")
        inertial = links[child].find("inertial")
        if inertial is None:
            mass, com, I = 0.0, [0.0, 0.0, 0.0], [0.0] * 6
        else:
            mass = float(inertial.find("mass").get("value"))
            io = inertial.find("origin")
            com = [float(v) for v in io.get("xyz", "0 0 0").split()] if io is not None else [0.0, 0.0, 0.0]
            scale = MASS_SCALE.get(jn, 1.0)   # 真机标定修正（见 MASS_SCALE 定义）
            mass *= scale
            mass_total += mass
            in_el = inertial.find("inertia")
            if in_el is None:
                I = [0.0] * 6
            else:
                I = [float(in_el.get(k, "0")) * scale
                     for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")]

        mimic = j.find("mimic")
        rows.append(dict(
            name=jn, type=j.get("type"), parent=parent, xyz=xyz, rpy=rpy, axis=axis,
            mass=mass, com=com, I=I, child=child,
            mimic=(mimic.get("joint"), float(mimic.get("multiplier", "1")),
                   float(mimic.get("offset", "0"))) if mimic is not None else None,
        ))

    # ---- 四连杆从动关节（mimic）----
    mimic_rows = [r for r in rows if r["mimic"]]
    if len(mimic_rows) != 1:
        sys.exit(f"期望恰好 1 个 mimic 关节，实际 {len(mimic_rows)} 个")
    mz = mimic_rows[0]
    mimic_idx = rows.index(mz)
    mimic_joint = idx[mz["mimic"][0]]
    mimic_mult, mimic_off = mz["mimic"][1], mz["mimic"][2]

    actuated = [i for i in range(len(rows)) if not rows[i]["mimic"]]
    if len(actuated) != 6:
        sys.exit(f"受控关节应为 6 个，实际 {len(actuated)} 个: {[rows[i]['name'] for i in actuated]}")

    n_joint = len(rows)
    max_name = max(len(r["name"]) for r in rows) + 1

    out = []
    out.append("#ifndef ARM_PARAMS_HPP")
    out.append("#define ARM_PARAMS_HPP")
    out.append("// ═══════════════════════════════════════════════════════════════════════════")
    out.append("//  自动生成，请勿手改。")
    out.append(f"//  生成器：DM_ARM/tools/gen_arm_params.py")
    out.append(f"//  来源  ：{urdf.name}")
    out.append("//")
    out.append("//  关节顺序 = 树的广度优先序（父关节一定排在子关节前），")
    out.append("//  从动关节（mimic）按树的顺序插在中间，靠 kMotorJoint 把电机下标映射过去。")
    out.append("//  每个关节的参数都挂在它驱动的子连杆上（URDF 的 <inertial> 就在子连杆里）。")
    out.append("// ═══════════════════════════════════════════════════════════════════════════")
    out.append("")
    out.append("namespace arm_params {")
    out.append("")
    out.append(f"inline constexpr int kJoint = {n_joint};   // 模型关节数（6 受控 + 1 从动）")
    out.append(f"inline constexpr int kMotor = {len(actuated)};   // 受控电机数")
    out.append("")
    out.append("struct Joint")
    out.append("{")
    out.append("    const char* name;   // URDF 里的关节名")
    out.append("    int         parent; // 父关节下标，-1 = 挂在 base_link 上")
    out.append("    double      xyz[3]; // 父连杆系 → 关节系（平移）")
    out.append("    double      rpy[3]; // 父连杆系 → 关节系（固定轴 xyz，弧度）")
    out.append("    double      axis[3];// 关节轴（关节系内，已单位化）")
    out.append("    double      mass;   // 子连杆质量 [kg]")
    out.append("    double      com[3]; // 子连杆系内质心 [m]")
    out.append("    double      I[6];   // 质心系惯性张量 {Ixx,Ixy,Ixz,Iyy,Iyz,Izz} [kg·m²]，连杆系表达")
    out.append("};")
    out.append("")
    out.append("inline constexpr Joint kJoints[kJoint] = {")
    for r in rows:
        out.append("    {")
        out.append(f'        /* {r["name"]:<{max_name}} */ "{r["name"]}", {r["parent"]},')
        out.append(f"        {vec(r['xyz'])}, {vec(r['rpy'])},")
        out.append(f"        {vec(r['axis'])},")
        out.append(f"        {dnum(r['mass'])}, {vec(r['com'])}, {vec(r['I'])},")
        out.append("    },")
    out.append("};")
    out.append("")
    out.append("// 四连杆从动关节：q[mimic_index] = mimic_mult * q[mimic_joint] + mimic_offset")
    out.append(f"inline constexpr int    kMimicIndex  = {mimic_idx};   // 模型下标 {mimic_idx} = {rows[mimic_idx]['name']}")
    out.append(f"inline constexpr int    kMimicJoint  = {mimic_joint};   // {rows[mimic_joint]['name']}")
    out.append(f"inline constexpr double kMimicMult   = {dnum(mimic_mult)};")
    out.append(f"inline constexpr double kMimicOffset = {dnum(mimic_off)};")
    out.append("")
    out.append("// 电机侧 ↔ 模型侧，两组换算互不相干：")
    out.append("//   角度：q_joint   = kAngleScale * q_motor + kAngleOffset")
    out.append("//   力矩：tau_motor = tau_joint / kTorqueScale")
    out.append("// kAngleScale 只做符号（g_arm 存的是关节侧角度，回调里已减零点、已除 1.5）；")
    out.append("// kAngleOffset 是台大 DH 零位换算到 CAD 零位的固定偏置（q_motor = 0 时 q_urdf 的值）。")
    out.append("// kTorqueScale 是传动比：J3 = 1.5；J2/J4 = -1、J5 = -1 是轴反向。")
    out.append("// 取负位置决定同号与否：main.cpp 取负（J2/J4）→ angle/torque 异号；scale 表取负（J5）→ 同号。")
    motor_joint = ", ".join(str(i) for i in actuated)
    out.append(f"inline constexpr int    kMotorJoint[kMotor] = {{{motor_joint}}};")
    out.append("")
    out.append(f"inline constexpr double kAngleScale[kMotor]  = {{{', '.join(f'{v:g}' for v in ANGLE_SCALE)}}};")
    out.append(f"inline constexpr double kAngleOffset[kMotor] = {{{', '.join(f'{v:g}' for v in ANGLE_OFFSET)}}};")
    out.append("")
    out.append(f"inline constexpr double kTorqueScale[kMotor] = {{{', '.join(f'{v:g}' for v in TORQUE_SCALE)}}};")
    out.append(f"inline constexpr double kTorqueLimit[kMotor] = {{{', '.join(f'{v:.1f}' for v in TORQUE_LIMIT)}}};")
    out.append("")
    out.append("// 世界重力（z 向下）")
    out.append("inline constexpr double kGravity[3] = {0.0, 0.0, -9.81};")
    out.append("")
    out.append(f"// 受控链总质量（不含 base_link）：{mass_total:.3f} kg")
    out.append(f"inline constexpr double kMassTotal = {dnum(mass_total)};")
    out.append("")
    out.append("} // namespace arm_params")
    out.append("")
    out.append("#endif // ARM_PARAMS_HPP")
    out.append("")

    OUT.write_text("\n".join(out), encoding="utf-8")
    print(f"写入 {OUT}")
    print(f"  关节 {n_joint} 个（受控 {len(actuated)} + 从动 1），总质量 {mass_total:.3f} kg")
    for r in rows:
        print(f"    {r['name']:<12} parent={r['parent']:>2}  type={r['type']:<9} m={r['mass']:.3f}")


if __name__ == "__main__":
    main()
