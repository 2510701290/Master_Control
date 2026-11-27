#!/usr/bin/env python3
"""GravityComp 的独立验证：与 Pinocchio 4.0 的 rnea 重力项逐位对拍。

    source /opt/ros/humble/setup.bash
    python3 tools/test_gravity.py

做的事：
  1. 从 inc/ArmParams.hpp 读出生成器写进去的顺序/换算表（保证测的是真正编进去的数）
  2. 用 Pinocchio 建同一个 URDF 的模型，随机构型算 g(q)
  3. 按四连杆约束投影、按带传动换算到电机侧
  4. 编译 tools/test_gravity.cpp，把样本喂进去，比最大误差

判据：< 1e-3 N·m（输出是 float，量级 10~40 Nm 时 float 的分辨率约 1e-5）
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

N_CASE = 200
TOL = 1e-3


def parse_header():
    txt = HDR.read_text(encoding="utf-8")

    order = [m.group(1) for m in re.finditer(r"/\* (Joint_\S+)\s*\*/ \"Joint", txt)]

    def arr(name):
        # 只认 “NAME[kMotor] = {...}” 这种定义行，避免匹配到上面注释里的变量名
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
        limit=arr("kTorqueLimit"),
    )


def main():
    p = parse_header()
    import pinocchio as pin

    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()

    print(f"模型：nq={model.nq} nv={model.nv} 总质量 {pin.computeTotalMass(model):.4f} kg")
    print(f"关节顺序：{p['order']}")
    print(f"kMotorJoint={p['motor_joint']}")
    print(f"kAngleScale={p['angle_scale']}  kAngleOffset={p['angle_offset']}")
    print(f"kTorqueScale={p['torque_scale']}")

    # pin 的 joint 名 → 我的下标
    mine = {nm: i for i, nm in enumerate(p['order'])}
    q_index = {}
    for jn in range(1, model.njoints):
        name = model.names[jn]
        if name not in mine:
            sys.exit(f"URDF 里的关节 {name} 不在 ArmParams 的顺序表里")
        q_index[name] = (model.joints[jn].idx_q, mine[name])

    rng = np.random.default_rng(20261124)

    samples = []
    tries = 0
    while len(samples) < N_CASE and tries < N_CASE * 20:
        tries += 1
        q_motor = rng.uniform(-2.0, 2.0, size=6)
        q_motor[2] = rng.uniform(-3.0, 3.0)          # J3 经 1.5:1，电机侧转得更开

        q_joint = np.zeros(len(p['order']))
        for m in range(6):
            q_joint[p['motor_joint'][m]] = (p['angle_scale'][m] * q_motor[m]
                                            + p['angle_offset'][m])
        q_joint[p['mimic_index']] = p['mimic_mult'] * q_joint[p['mimic_joint']]

        q = np.zeros(model.nq)
        for name, (i_q, i_mine) in q_index.items():
            q[i_q] = q_joint[i_mine]

        g_full = pin.computeGeneralizedGravity(model, data, q)

        # 约束投影：τ_drv += c · τ_dep
        g_dep = g_full[model.joints[model.getJointId(p['order'][p['mimic_index']])].idx_v]
        g_joint = np.array([g_full[model.joints[model.getJointId(nm)].idx_v] for nm in p['order']])
        g_joint[p['mimic_joint']] += p['mimic_mult'] * g_dep

        tau = np.array([g_joint[p['motor_joint'][m]] / p['torque_scale'][m] for m in range(6)])

        if np.any(np.abs(tau) > 0.9 * np.array(p['limit'])):
            continue                                  # 会被限幅，跳过

        samples.append((q_motor, tau))

    if len(samples) < N_CASE:
        sys.exit(f"有效样本只有 {len(samples)} 个")

    lines = [str(len(samples))]
    for q_motor, tau in samples:
        lines.append(" ".join(f"{v:.9g}" for v in q_motor) + " " +
                     " ".join(f"{v:.12g}" for v in tau))
    payload = "\n".join(lines) + "\n"

    exe = "/tmp/test_gravity"
    subprocess.run(["g++", "-O2", "-std=c++17", "-Wall", "-Wextra",
                    "-I", str(ROOT / "inc"),
                    str(ROOT / "src" / "GravityComp.cpp"),
                    str(ROOT / "tools" / "test_gravity.cpp"),
                    "-o", exe], check=True)

    out = subprocess.run([exe], input=payload, text=True, capture_output=True)
    print(out.stdout.strip())
    if out.returncode != 0:
        sys.exit(f"✗ 对拍失败（返回码 {out.returncode}）")
    print("✓ GravityComp 与 Pinocchio 的重力项一致")


if __name__ == "__main__":
    main()
