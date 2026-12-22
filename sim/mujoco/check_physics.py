#!/usr/bin/env python3
"""Automated MuJoCo physics verification suite for the AMR v3.1 Exo-Cage."""

from __future__ import annotations

import math
import pathlib
import sys

import mujoco
import numpy as np

from ackermann import MAX_WHEEL_STEER, twist_to_ackermann

HERE = pathlib.Path(__file__).resolve().parent
EMPTY_SCENE = HERE / "scene_empty.xml"
INDOOR_SCENE = HERE / "scene_indoor_room.xml"
WHEEL_RADIUS = 0.0325


def _quat_to_euler_xyz(quat: np.ndarray) -> tuple[float, float, float]:
    """Convert MuJoCo [w, x, y, z] quaternion to (roll, pitch, yaw) radians."""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _set_cmd(data: mujoco.MjData, v_x: float, omega_z: float) -> tuple[float, float, float, float]:
    w_l, w_r, d_l, d_r = twist_to_ackermann(v_x, omega_z)
    data.actuator("rear_left_vel").ctrl[0] = w_l
    data.actuator("rear_right_vel").ctrl[0] = w_r
    data.actuator("front_left_steer").ctrl[0] = d_l
    data.actuator("front_right_steer").ctrl[0] = d_r
    return w_l, w_r, d_l, d_r


def _step_seconds(model: mujoco.MjModel, data: mujoco.MjData, seconds: float) -> None:
    steps = max(1, int(round(seconds / model.opt.timestep)))
    for _ in range(steps):
        mujoco.mj_step(model, data)


def _load(scene_path: pathlib.Path) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def check_settle() -> tuple[bool, str]:
    model, data = _load(EMPTY_SCENE)
    _set_cmd(data, 0.0, 0.0)
    _step_seconds(model, data, 2.0)

    pos = data.body("amr_base").xpos.copy()
    roll, pitch, _ = _quat_to_euler_xyz(data.body("amr_base").xquat)
    dz = abs(float(pos[2]) - WHEEL_RADIUS)
    roll_deg = abs(math.degrees(roll))
    pitch_deg = abs(math.degrees(pitch))
    ok = dz < 0.003 and roll_deg < 2.0 and pitch_deg < 2.0 and bool(np.all(np.isfinite(pos)))
    return ok, f"z={pos[2]:.4f}m (|dz|={dz:.4f}m), roll={roll_deg:.2f}°, pitch={pitch_deg:.2f}°"


def check_straight_drive() -> tuple[bool, str]:
    model, data = _load(EMPTY_SCENE)
    _set_cmd(data, 0.0, 0.0)
    _step_seconds(model, data, 0.5)
    start = data.body("amr_base").xpos.copy()

    _set_cmd(data, 0.5, 0.0)
    _step_seconds(model, data, 3.0)
    end = data.body("amr_base").xpos.copy()
    _, _, yaw = _quat_to_euler_xyz(data.body("amr_base").xquat)

    dx = float(end[0] - start[0])
    dy = abs(float(end[1] - start[1]))
    yaw_deg = abs(math.degrees(yaw))
    ok = 1.3 <= dx <= 1.6 and dy < 0.05 and yaw_deg < 5.0
    return ok, f"dx={dx:.3f}m, |dy|={dy:.4f}m, |yaw|={yaw_deg:.2f}°"


def check_min_radius_turn() -> tuple[bool, str]:
    results = []
    all_ok = True
    for sign, label in ((1.0, "left"), (-1.0, "right")):
        model, data = _load(EMPTY_SCENE)
        _set_cmd(data, 0.0, 0.0)
        _step_seconds(model, data, 0.5)

        v_x = 0.35
        omega_z = sign * 1.0  # nominal R = 0.35 m
        _, _, d_l_cmd, d_r_cmd = _set_cmd(data, v_x, omega_z)

        points = []
        max_roll_deg = 0.0
        steps = int(round(2.0 / model.opt.timestep))
        for i in range(steps):
            mujoco.mj_step(model, data)
            if i >= int(round(0.4 / model.opt.timestep)) and i % 10 == 0:
                points.append(data.body("amr_base").xpos[:2].copy())
                roll, _, _ = _quat_to_euler_xyz(data.body("amr_base").xquat)
                max_roll_deg = max(max_roll_deg, abs(math.degrees(roll)))

        d_l_act = float(data.sensor("front_left_steer_pos").data[0])
        d_r_act = float(data.sensor("front_right_steer_pos").data[0])
        pts = np.asarray(points)
        # Algebraic circle fit (Kåsa method) for turning radius
        a = np.column_stack([2.0 * pts[:, 0], 2.0 * pts[:, 1], np.ones(len(pts))])
        b = pts[:, 0] ** 2 + pts[:, 1] ** 2
        sol, _, _, _ = np.linalg.lstsq(a, b, rcond=None)
        radius = math.sqrt(max(0.0, sol[0] ** 2 + sol[1] ** 2 + sol[2]))

        steer_ok = (
            abs(d_l_act - d_l_cmd) < 0.05
            and abs(d_r_act - d_r_cmd) < 0.05
            and abs(d_l_act) <= MAX_WHEEL_STEER + 0.02
            and abs(d_r_act) <= MAX_WHEEL_STEER + 0.02
        )
        radius_ok = 0.35 * 0.75 <= radius <= 0.35 * 1.25
        roll_ok = max_roll_deg < 10.0
        ok = steer_ok and radius_ok and roll_ok
        all_ok = all_ok and ok
        results.append(
            f"{label}: R={radius:.3f}m (target 0.35m), steer=({d_l_act:+.3f},{d_r_act:+.3f}) vs "
            f"({d_l_cmd:+.3f},{d_r_cmd:+.3f}), max|roll|={max_roll_deg:.2f}°"
        )
    return all_ok, "; ".join(results)


def check_braking_stop() -> tuple[bool, str]:
    model, data = _load(EMPTY_SCENE)
    _set_cmd(data, 0.0, 0.0)
    _step_seconds(model, data, 0.3)

    _set_cmd(data, 0.8, 0.0)
    _step_seconds(model, data, 2.0)
    brake_start = data.body("amr_base").xpos.copy()

    _set_cmd(data, 0.0, 0.0)
    max_pitch_deg = 0.0
    steps = int(round(1.5 / model.opt.timestep))
    for _ in range(steps):
        mujoco.mj_step(model, data)
        _, pitch, _ = _quat_to_euler_xyz(data.body("amr_base").xquat)
        max_pitch_deg = max(max_pitch_deg, abs(math.degrees(pitch)))

    brake_end = data.body("amr_base").xpos.copy()
    stop_dist = float(brake_end[0] - brake_start[0])
    ok = 0.0 <= stop_dist < 0.45 and max_pitch_deg < 10.0
    return ok, f"stop_dist={stop_dist:.3f}m, max|pitch|={max_pitch_deg:.2f}°"


def check_indoor_room_and_bump() -> tuple[bool, str]:
    model, data = _load(INDOOR_SCENE)
    _set_cmd(data, 0.0, 0.0)
    _step_seconds(model, data, 0.5)

    # Confirm initial resting contacts are only wheels with ground
    wheel_geoms = {"col_rl_wheel", "col_rr_wheel", "col_fl_wheel", "col_fr_wheel"}
    bad_initial = []
    for i in range(data.ncon):
        c = data.contact[i]
        g1 = model.geom(c.geom1).name
        g2 = model.geom(c.geom2).name
        pair = {g1, g2}
        if "ground" in pair and (pair - {"ground"}) <= wheel_geoms:
            continue
        bad_initial.append((g1, g2))

    # Drive straight into the east wall through the X=0.8 doorway to test bump stability
    _set_cmd(data, 0.6, 0.0)
    contacted_wall = False
    steps = int(round(5.0 / model.opt.timestep))
    for _ in range(steps):
        mujoco.mj_step(model, data)
        for i in range(data.ncon):
            c = data.contact[i]
            g1 = model.geom(c.geom1).name
            g2 = model.geom(c.geom2).name
            if "wall_east" in (g1, g2) or "obstacle" in g1 or "obstacle" in g2:
                contacted_wall = True
        if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
            return False, "NaN/Inf detected during indoor obstacle bump"

    pos = data.body("amr_base").xpos.copy()
    ok = len(bad_initial) == 0 and contacted_wall and bool(np.all(np.isfinite(pos)))
    return (
        ok,
        f"bad_initial={bad_initial}, contacted_wall={contacted_wall}, final_pos=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.3f})",
    )


def main() -> int:
    checks = [
        ("settle_stability", check_settle),
        ("straight_drive", check_straight_drive),
        ("min_radius_turn", check_min_radius_turn),
        ("braking_stop", check_braking_stop),
        ("indoor_room_bump", check_indoor_room_and_bump),
    ]
    failed = 0
    for name, fn in checks:
        ok, detail = fn()
        status = "PASS" if ok else "FAIL"
        print(f"[{status}] {name}: {detail}")
        if not ok:
            failed += 1
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
