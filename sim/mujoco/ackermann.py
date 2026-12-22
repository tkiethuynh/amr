"""Exact Ackermann steering kinematics matching urdf/amr_base.urdf.xacro."""

from __future__ import annotations

import math

WHEELBASE = 0.1370           # m, rear axle to front kingpins
KINGPIN_TRACK = 0.1160       # m, front steering kingpin spacing (Y = +/-0.058 m)
REAR_TRACK = 0.15485         # m, rear wheel centerline track
WHEEL_RADIUS = 0.0325        # m, Ø65 mm tires
MAX_CENTER_STEER = 0.373     # rad, centerline stop for R_min = 0.35 m
MAX_WHEEL_STEER = 0.440      # rad, inner-wheel mechanical limit (~25.2 deg)
MAX_WHEEL_OMEGA = 49.2       # rad/s (1.6 m/s spec / 0.0325 m)


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def twist_to_ackermann(v_x: float, omega_z: float) -> tuple[float, float, float, float]:
    """Convert body-frame (v_x [m/s], omega_z [rad/s]) to wheel commands.

    Returns:
        (omega_left [rad/s], omega_right [rad/s], delta_left [rad], delta_right [rad])
    """
    if abs(omega_z) < 1e-6 or abs(v_x) < 1e-6:
        omega = _clamp(v_x / WHEEL_RADIUS, -MAX_WHEEL_OMEGA, MAX_WHEEL_OMEGA)
        return omega, omega, 0.0, 0.0

    radius = v_x / omega_z
    # Enforce minimum centerline turning radius (R_min = wheelbase / tan(0.373) ≈ 0.350 m)
    min_radius = WHEELBASE / math.tan(MAX_CENTER_STEER)
    if abs(radius) < min_radius:
        radius = math.copysign(min_radius, radius)
        omega_z = v_x / radius

    half_k = KINGPIN_TRACK / 2.0
    half_r = REAR_TRACK / 2.0

    denom_left = radius - half_k
    denom_right = radius + half_k
    delta_left = math.atan(WHEELBASE / denom_left)
    delta_right = math.atan(WHEELBASE / denom_right)

    delta_left = _clamp(delta_left, -MAX_WHEEL_STEER, MAX_WHEEL_STEER)
    delta_right = _clamp(delta_right, -MAX_WHEEL_STEER, MAX_WHEEL_STEER)

    # Differential rear wheel speeds along the shared turning circle
    omega_left = (v_x - omega_z * half_r) / WHEEL_RADIUS
    omega_right = (v_x + omega_z * half_r) / WHEEL_RADIUS
    omega_left = _clamp(omega_left, -MAX_WHEEL_OMEGA, MAX_WHEEL_OMEGA)
    omega_right = _clamp(omega_right, -MAX_WHEEL_OMEGA, MAX_WHEEL_OMEGA)

    return omega_left, omega_right, delta_left, delta_right
