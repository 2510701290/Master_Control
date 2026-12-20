#!/usr/bin/env python3
"""DynamicsComp（RNEA）与 Pinocchio rnea 逐位对拍。

    source /opt/ros/humble/setup.bash
    python3 tools/test_dynamics.py

做的事：
  1. 从 inc/ArmParams.hpp 读出质量/质心/惯性张量 + 换算表（测真正编进去的数）
  2. 用 Pinocchio 建同一个 URDF，把 ArmParams 里的惯性写回模型（覆盖 MASS_SCALE 修正）
  3. 随机构型 (q, q̇, q̈) 算 rnea
  4. 四连杆投影 + 带传动换算到电机侧
  5. 编译 tools/test_dynamics.cpp 对拍

判据：< 1e-2 N·m
"""

import re
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # DM_ARM/
URDF = ROOT.parent / "A_Model" / "robot_with_inertial.urdf"
HDR = ROOT / "inc" / "ArmParams.hpp"

N_CASE = 300
TOL = 1e-2


def parse_header():
    txt = HDR.read_text(encoding="utf-8")

    # 关节顺序（注释里的 /* Joint_x */）
    order = [m.group(1) for m in re.finditer(r"/\* (Joint_\S+)\s*\*/ \"Joint", txt)]

    def arr(name):
        m = re.search(rf"{name}\[kMotor\]\s*=\s*\{{([^}}]*)\}}", txt)
        if not m:
            sys.exit(f"ArmParams.hpp 里没找到 {name}")
        return [float(x.strip().rstrip("f")) for x in m.group(1).split(",")]

    def scalar(name):
        m = re.search(rf"{name}\s*=\s*([-+0-9.eE]+)", txt)
        if not m:
            sys.exit(f"ArmParams.hpp 里没找到 {name}")
        return float(m.group(1))

    return dict(
        order=order,
        motor_joint=[int(x) for x in arr("kMotorJoint")],
        angle_scale=arr("kAngleScale"),
        angle_offset=arr("kAngleOffset"),
        torque_scale=arr("kTorqueScale"),
        mimic_index=int(scalar("kMimicIndex")),
        mimic_joint=int(scalar("kMimicJoint")),
        mimic_mult=scalar("kMimicMult"),
    )


def load_mass_com_inertia(order):
    """从 URDF + MASS_SCALE 计算 mass/com/I（与 gen_arm_params.py 一致）。"""
    import importlib.util
    import xml.etree.ElementTree as ET

    spec = importlib.util.spec_from_file_location("gen", ROOT / "tools" / "gen_arm_params.py")
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    scale_map = gen.MASS_SCALE

    tree = ET.parse(URDF)
    links = {l.get("name"): l for l in tree.getroot().findall("link")}
    joints = {j.get("name"): j for j in tree.getroot().findall("joint")}

    mass, com, inert = [], [], []
    for jn in order:
        child = joints[jn].find("child").get("link")
        inertial = links[child].find("inertial")
        s = scale_map.get(jn, 1.0)
        m = float(inertial.find("mass").get("value")) * s
        o = inertial.find("origin")
        c = [float(v) for v in o.get("xyz", "0 0 0").split()]
        in_el = inertial.find("inertia")
        I = [float(in_el.get(k, "0")) * s for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")]
        mass.append(m); com.append(c); inert.append(I)
    return mass, com, inert


def main():
    p = parse_header()
    p["mass"], p["com"], p["inert"] = load_mass_com_inertia(p["order"])

    import pinocchio as pin

    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()

    # URDF 的惯性张量在 link frame（随关节角 q 旋转）；Pinocchio 的 inertia 存的是
    # joint frame 常量（buildModelFromUrdf 直接照抄 URDF，忽略了 q 的旋转）。
    # 对拍时每个样本按 q 把 inertia/lever 转到 joint frame，与 DynamicsComp 约定对齐。
    com_np = {jn: np.array(c) for jn, c in zip(p["order"], p["com"])}
    inert_np = {jn: np.array([[I[0], I[1], I[2]], [I[1], I[3], I[4]], [I[2], I[4], I[5]]])
                for jn, I in zip(p["order"], p["inert"])}
    mass_np = {jn: m for jn, m in zip(p["order"], p["mass"])}

    # 把 MASS_SCALE 修正后的惯性写回 Pinocchio 模型（raw，不旋转；
    # Pinocchio 运行时绕 q 旋转，与 DynamicsComp 的 link-frame 语义一致）
    for jn in p["order"]:
        jid = model.getJointId(jn)
        model.inertias[jid] = pin.Inertia(mass_np[jn], com_np[jn], inert_np[jn])

    print(f"模型：nq={model.nq} nv={model.nv}")
    print(f"关节顺序：{p['order']}")
    print(f"kMotorJoint={p['motor_joint']}")

    mine = {nm: i for i, nm in enumerate(p['order'])}
    q_index, v_index = {}, {}
    for jn in range(1, model.njoints):
        name = model.names[jn]
        if name not in mine:
            sys.exit(f"URDF 里的关节 {name} 不在 ArmParams 顺序表里")
        q_index[name] = (model.joints[jn].idx_q, mine[name])
        v_index[name] = (model.joints[jn].idx_v, mine[name])

    rng = np.random.default_rng(20261213)

    samples = []
    tries = 0
    while len(samples) < N_CASE and tries < N_CASE * 40:
        tries += 1
        q_motor = rng.uniform(-1.5, 1.5, size=6)
        qd_motor = rng.uniform(-3.0, 3.0, size=6)
        qdd_motor = rng.uniform(-8.0, 8.0, size=6)
        q_motor[2] = rng.uniform(-3.0, 3.0)

        q_joint = np.zeros(len(p['order']))
        qd_joint = np.zeros(len(p['order']))
        qdd_joint = np.zeros(len(p['order']))
        for m in range(6):
            j = p['motor_joint'][m]
            q_joint[j]   = p['angle_scale'][m] * q_motor[m] + p['angle_offset'][m]
            qd_joint[j]  = p['angle_scale'][m] * qd_motor[m]
            qdd_joint[j] = p['angle_scale'][m] * qdd_motor[m]
        mi = p['mimic_index']; mj = p['mimic_joint']
        q_joint[mi]   = p['mimic_mult'] * q_joint[mj]
        qd_joint[mi]  = p['mimic_mult'] * qd_joint[mj]
        qdd_joint[mi] = p['mimic_mult'] * qdd_joint[mj]

        q = np.zeros(model.nq); v = np.zeros(model.nv); a = np.zeros(model.nv)
        for name, (iq, im) in q_index.items():
            q[iq] = q_joint[im]
        for name, (iv, im) in v_index.items():
            v[iv] = qd_joint[im]
            a[iv] = qdd_joint[im]

        # DynamicsComp 现在只算动态项 M q̈ + C q̇（不含重力），
        # Pinocchio 参考 = rnea(q,v,a) − gravity(q)
        tau_full = pin.rnea(model, data, q, v, a) - pin.computeGeneralizedGravity(model, data, q)

        # 关节侧力矩（按我的顺序）
        tau_joint = np.array([tau_full[model.joints[model.getJointId(nm)].idx_v] for nm in p['order']])
        # 四连杆投影
        tau_dep = tau_full[model.joints[model.getJointId(p['order'][p['mimic_index']])].idx_v]
        tau_joint[p['mimic_joint']] += p['mimic_mult'] * tau_dep
        # 电机侧
        tau = np.array([tau_joint[p['motor_joint'][m]] / p['torque_scale'][m] for m in range(6)])

        if np.any(np.abs(tau) > 200.0):
            continue
        samples.append((q_motor, qd_motor, qdd_motor, tau))

    if len(samples) < N_CASE:
        sys.exit(f"有效样本只有 {len(samples)} 个")

    lines = [str(len(samples))]
    for q, qd, qdd, tau in samples:
        lines.append(" ".join(f"{v:.9g}" for v in q) + " " +
                     " ".join(f"{v:.9g}" for v in qd) + " " +
                     " ".join(f"{v:.9g}" for v in qdd) + " " +
                     " ".join(f"{v:.12g}" for v in tau))
    payload = "\n".join(lines) + "\n"

    exe = "/tmp/test_dynamics"
    eigen_cflags = subprocess.check_output(["pkg-config", "--cflags", "eigen3"],
                                           text=True).split()
    subprocess.run(["g++", "-O2", "-std=c++17", *eigen_cflags,
                    "-I", str(ROOT / "inc"),
                    str(ROOT / "src" / "DynamicsComp.cpp"),
                    str(ROOT / "src" / "GravityComp.cpp"),
                    str(ROOT / "tools" / "test_dynamics.cpp"),
                    "-o", exe], check=True)

    out = subprocess.run([exe, "cmp"], input=payload, text=True, capture_output=True)
    print(out.stdout.strip())
    if out.returncode != 0:
        sys.exit(f"✗ 对拍失败（返回码 {out.returncode}）")
    print("✓ DynamicsComp 与 Pinocchio rnea 一致")


if __name__ == "__main__":
    main()
